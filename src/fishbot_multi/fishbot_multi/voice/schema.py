"""语音智能体的意图协议：白名单动作 + 参数校验。

大模型（豆包 / 任意 OpenAI 兼容接口）只负责把一句自然语言翻译成
下面这份 JSON，真正执行前必须过 ``parse_intent`` 的校验：

    {"action": "drive_lane",
     "args": {"lane": "outer", "direction": "ccw", "laps": 1},
     "say": "好的，外道逆时针跑一圈"}

校验不通过就拒绝执行（宁可回"没听懂"，也不让模型瞎编动作）。
"""

import math

__all__ = [
    'IntentError', 'Intent', 'SPECS', 'parse_intent', 'describe_actions',
    'allowed_actions', 'MAX_PLAN_STEPS',
]

MAX_PLAN_STEPS = 8


class IntentError(ValueError):
    """模型输出不是合法意图。"""


def _num(minimum, maximum, default, required=False, integer=False):
    return {'kind': 'number', 'min': minimum, 'max': maximum,
            'default': default, 'required': required, 'integer': integer}


def _choice(choices, default, required=True):
    return {'kind': 'choice', 'choices': tuple(choices),
            'default': default, 'required': required}


def _text(default=None, required=False, max_len=200):
    return {'kind': 'text', 'default': default, 'required': required,
            'max_len': max_len}


# 动作表：新增动作时只改这里 + executor 里加一个 handler
SPECS = {
    'stop': {},
    'forward': {
        'distance_m': _num(0.05, 20.0, 0.5),
        'speed': _num(0.05, 0.35, 0.15),
    },
    'turn': {
        'angle_deg': _num(-360.0, 360.0, None, required=True),
        'angular_speed': _num(0.10, 1.50, 0.60),
    },
    'drive_lane': {
        'lane': _choice(('outer', 'inner'), None),
        'direction': _choice(('ccw', 'cw'), None),
        'laps': _num(1, 20, 1, integer=True),
        'speed': _num(0.05, 0.35, 0.15),
    },
    'u_turn': {
        'mode': _choice(('arc', 'differential'), 'arc'),
        'radius_m': _num(0.15, 1.0, 0.20),
    },
    'navigate': {
        'x': _num(-50.0, 50.0, None, required=True),
        'y': _num(-50.0, 50.0, None, required=True),
        'yaw_deg': _num(-360.0, 360.0, None),
    },
    'overtake': {
        'target_id': _text('', max_len=64),
    },
    'wait_green': {
        'timeout_s': _num(1.0, 300.0, 60.0),
    },
    'describe_scene': {
        'question': _text('描述一下你前方看到的场景', max_len=200),
    },
    'report': {},
    'chat': {
        'text': _text(None, required=True, max_len=500),
    },
    'plan': {
        'steps': {'kind': 'plan', 'required': True, 'default': None},
    },
}


class Intent:
    """一条通过校验的意图。"""

    def __init__(self, action, args=None, say=''):
        self.action = action
        self.args = dict(args or {})
        self.say = str(say or '')

    def __repr__(self):
        return f'Intent({self.action!r}, {self.args!r}, say={self.say!r})'

    def to_dict(self):
        return {'action': self.action, 'args': dict(self.args), 'say': self.say}


def allowed_actions():
    return tuple(SPECS.keys())


def _coerce_number(name, value, spec):
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise IntentError(f'参数 {name} 需要数字，收到 {value!r}')
    value = float(value)
    if not math.isfinite(value):
        raise IntentError(f'参数 {name} 不是有限数字')
    if spec['integer']:
        value = int(round(value))
    low, high = spec['min'], spec['max']
    if low is not None and value < low - 1e-9:
        raise IntentError(f'参数 {name}={value} 小于下限 {low}')
    if high is not None and value > high + 1e-9:
        raise IntentError(f'参数 {name}={value} 大于上限 {high}')
    return value


def _validate_args(action, args, depth=0):
    if args is None:
        args = {}
    if not isinstance(args, dict):
        raise IntentError(f'{action}: args 必须是对象')

    spec = SPECS[action]
    unknown = set(args) - set(spec)
    if unknown:
        raise IntentError(f'{action}: 不认识的参数 {sorted(unknown)}')

    clean = {}
    for name, rule in spec.items():
        name_required = rule.get('required', False)
        if name not in args:
            if name_required:
                raise IntentError(f'{action}: 缺少必填参数 {name}')
            clean[name] = rule.get('default')
            continue

        value = args[name]
        kind = rule['kind']
        if kind == 'number':
            clean[name] = _coerce_number(name, value, rule)
        elif kind == 'choice':
            value = str(value)
            if value not in rule['choices']:
                raise IntentError(
                    f'{action}: 参数 {name}={value!r} 不在 {rule["choices"]}')
            clean[name] = value
        elif kind == 'text':
            if not isinstance(value, str):
                raise IntentError(f'{action}: 参数 {name} 需要字符串')
            value = value.strip()
            if len(value) > rule['max_len']:
                raise IntentError(f'{action}: 参数 {name} 太长')
            clean[name] = value
        elif kind == 'plan':
            if not isinstance(value, list) or not value:
                raise IntentError('plan: steps 必须是非空列表')
            if len(value) > MAX_PLAN_STEPS:
                raise IntentError(f'plan: 最多 {MAX_PLAN_STEPS} 步')
            steps = []
            for i, step in enumerate(value):
                if not isinstance(step, dict) or 'action' not in step:
                    raise IntentError(f'plan: 第 {i + 1} 步缺少 action')
                if step['action'] == 'plan':
                    raise IntentError('plan: 不能嵌套 plan')
                steps.append(parse_intent(step, depth=depth + 1).to_dict())
            clean[name] = steps
    return clean


def parse_intent(payload, depth=0):
    """把模型输出的 dict 变成校验过的 ``Intent``。"""
    if isinstance(payload, str):
        raise IntentError('需要 JSON 对象，不是字符串')
    if not isinstance(payload, dict):
        raise IntentError('模型输出必须是 JSON 对象')

    action = payload.get('action')
    if not isinstance(action, str) or not action:
        raise IntentError('缺少 action 字段')
    action = action.strip()
    if action not in SPECS:
        raise IntentError(f'不支持的动作 {action!r}，可选：{sorted(SPECS)}')

    say = payload.get('say', '')
    if say is not None and not isinstance(say, str):
        raise IntentError('say 需要字符串')

    args = _validate_args(action, payload.get('args'), depth=depth)
    return Intent(action, args, say or '')


def _fmt_rule(name, rule):
    kind = rule['kind']
    if kind == 'number' and rule.get('min') is not None:
        unit = ' 次' if rule.get('integer') else ''
        return f'{name}: {rule["min"]}~{rule["max"]}{unit}'
    if kind == 'choice':
        return f'{name}: {"|".join(rule["choices"])}'
    if kind == 'plan':
        return 'steps: 动作列表（最多 8 步）'
    return name


def describe_actions():
    """给提示词用的动作表（markdown 文本）。"""
    lines = []
    for action, spec in SPECS.items():
        parts = [_fmt_rule(n, r) for n, r in spec.items()]
        detail = '，'.join(parts) if parts else '无参数'
        lines.append(f'- `{action}`：{detail}')
    return '\n'.join(lines)