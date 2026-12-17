"""模型接入层：LLM / TTS / ASR / 视觉，全部可替换。

- ``MockLLM``：不联网，按关键词模拟豆包输出，用来现在就把整条链路跑通。
- ``OpenAICompatLLM``：任何 OpenAI 兼容的 /chat/completions 都能用，
  豆包（火山方舟）、DeepSeek、vLLM、Ollama 都是这个协议。
- TTS / ASR 先给接口和 HTTP 实现，接哪家改配置即可。
"""

import base64
import json
import os
import re
import urllib.error
import urllib.request

__all__ = [
    'ProviderError', 'MockLLM', 'OpenAICompatLLM', 'build_llm',
    'NullTts', 'HttpTts', 'build_tts',
    'NullAsr', 'HttpAsr', 'build_asr',
    'describe_image',
]


class ProviderError(RuntimeError):
    """模型/网络调用失败。"""


def _post_json(url, payload, headers, timeout):
    data = json.dumps(payload).encode('utf-8')
    req = urllib.request.Request(url, data=data, headers=headers, method='POST')
    try:
        with urllib.request.urlopen(req, timeout=timeout) as resp:
            body = resp.read().decode('utf-8', errors='replace')
    except urllib.error.HTTPError as exc:
        detail = exc.read().decode('utf-8', errors='replace')[:400]
        raise ProviderError(f'HTTP {exc.code}: {detail}') from exc
    except Exception as exc:  # 连接失败 / 超时
        raise ProviderError(f'请求失败：{exc}') from exc
    try:
        return json.loads(body)
    except json.JSONDecodeError as exc:
        raise ProviderError(f'返回不是 JSON：{body[:200]}') from exc


def _strip_code_fence(text):
    """模型偶尔会包 ```json ... ```，这里剥掉。"""
    text = text.strip()
    m = re.match(r'^```(?:json)?\s*(.*?)\s*```$', text, re.S)
    return m.group(1) if m else text


class MockLLM:
    """离线规则模型：让"没接豆包"的今天也能演示完整流程。"""

    name = 'mock'

    _STOP = ('停', '别动', '停车', '刹车')
    _TURN = ('掉头', '调头', '转向')
    _GREEN = ('绿灯',)

    def chat(self, messages):
        text = ''
        for msg in reversed(messages):
            if msg.get('role') == 'user':
                content = msg['content']
                if isinstance(content, list):
                    text = ' '.join(
                        part.get('text', '') for part in content
                        if isinstance(part, dict))
                else:
                    text = str(content)
                break
        return json.dumps(self._intent(text), ensure_ascii=False)

    # -- 规则 ------------------------------------------------------------
    def _intent(self, text):
        text = text.strip()
        if not text:
            return {'action': 'chat', 'args': {'text': ''}, 'say': '没听清，再说一遍'}

        if any(k in text for k in self._STOP):
            return {'action': 'stop', 'args': {}, 'say': '已停车'}

        if any(k in text for k in self._TURN):
            mode = 'differential' if ('差速' in text or '原地' in text) else 'arc'
            return {'action': 'u_turn', 'args': {'mode': mode},
                    'say': '开始掉头'}

        if any(k in text for k in self._GREEN):
            return {'action': 'wait_green', 'args': {'timeout_s': 60.0},
                    'say': '等绿灯后通行'}

        if '圈' in text or '车道' in text or '道' in text:
            lane = 'outer' if ('外道' in text or '外侧' in text) else (
                'inner' if ('内道' in text or '内侧' in text) else 'outer')
            if '顺时针' in text:
                direction = 'cw'
            elif '逆时针' in text:
                direction = 'ccw'
            else:
                direction = 'cw' if lane == 'inner' else 'ccw'
            laps = 1
            m = re.search(r'([一二两三四五六七八九十\d]+)\s*圈', text)
            if m:
                laps = _cn_number(m.group(1))
            return {'action': 'drive_lane',
                    'args': {'lane': lane, 'direction': direction, 'laps': laps},
                    'say': f'{"外" if lane == "outer" else "内"}道{"逆" if direction == "ccw" else "顺"}时针{laps}圈'}

        if any(k in text for k in ('报告', '汇报', '总结', '跑了多少')):
            return {'action': 'report', 'args': {}, 'say': '好的，汇报一下'}

        if ('超车' in text or '超过' in text
                or ('超' in text and ('车' in text or '辆' in text))):
            return {'action': 'overtake', 'args': {'target_id': ''},
                    'say': '请求超车，交给协调器协商'}
        if any(k in text for k in ('看到', '前面', '什么情况', '描述')):
            return {'action': 'describe_scene', 'args': {'question': text},
                    'say': '我看看'}

        if any(k in text for k in ('前进', '往前', '向前', '开')):
            dist = 0.5
            m = re.search(r'([\d.]+)\s*(米|m|厘米|cm)', text)
            if m:
                dist = float(m.group(1))
                if m.group(2) in ('厘米', 'cm'):
                    dist /= 100.0
            return {'action': 'forward', 'args': {'distance_m': dist},
                    'say': f'前进 {dist:g} 米'}

        if '左转' in text or '右转' in text:
            angle = 90.0 if '左转' in text else -90.0
            m = re.search(r'([\d.]+)\s*度', text)
            if m:
                angle = float(m.group(1)) * (1 if angle > 0 else -1)
            return {'action': 'turn', 'args': {'angle_deg': angle},
                    'say': '转向'}

        return {'action': 'chat', 'args': {'text': text},
                'say': '收到，我在听'}


_CN_DIGITS = {'一': 1, '二': 2, '两': 2, '三': 3, '四': 4,
              '五': 5, '六': 6, '七': 7, '八': 8, '九': 9, '十': 10}


def _cn_number(token):
    token = str(token).strip()
    if token.isdigit():
        return int(token)
    if token in _CN_DIGITS:
        return _CN_DIGITS[token]
    return 1


class OpenAICompatLLM:
    """OpenAI 兼容 /chat/completions；豆包方舟、DeepSeek、Ollama 通用。"""

    name = 'openai'

    def __init__(self, base_url, model, api_key='', timeout=20.0,
                 temperature=0.2, extra_headers=None):
        if not base_url:
            raise ProviderError('缺少 base_url（例如 https://ark.cn-beijing.volces.com/api/v3）')
        if not model:
            raise ProviderError('缺少 model 名（豆包填推理接入点 ID，如 ep-xxxx）')
        self.base_url = base_url.rstrip('/')
        self.model = model
        self.api_key = api_key or os.environ.get('FISHBOT_LLM_KEY', '')
        self.timeout = float(timeout)
        self.temperature = float(temperature)
        self.extra_headers = dict(extra_headers or {})

    def chat(self, messages):
        headers = {
            'Content-Type': 'application/json',
            'Authorization': f'Bearer {self.api_key}',
        }
        headers.update(self.extra_headers)
        payload = {
            'model': self.model,
            'messages': messages,
            'temperature': self.temperature,
        }
        data = _post_json(f'{self.base_url}/chat/completions',
                          payload, headers, self.timeout)
        try:
            content = data['choices'][0]['message']['content']
        except (KeyError, IndexError, TypeError) as exc:
            raise ProviderError(f'返回结构不对：{str(data)[:300]}') from exc
        if isinstance(content, list):  # 多模态返回
            content = ' '.join(
                part.get('text', '') for part in content if isinstance(part, dict))
        return _strip_code_fence(str(content))


def build_llm(provider='mock', base_url='', model='', api_key='', timeout=20.0):
    provider = (provider or 'mock').strip().lower()
    if provider in ('mock', 'offline', 'none'):
        return MockLLM()
    if provider in ('openai', 'doubao', 'ark', 'openai-compat', 'compat'):
        return OpenAICompatLLM(base_url, model, api_key, timeout=timeout)
    raise ProviderError(f'不认识的 provider={provider!r}（mock / openai）')


# ---------------------------------------------------------------- 语音合成
class NullTts:
    """不发声，只打日志；界面/终端能看到要播的内容。"""

    name = 'none'

    def speak(self, text, logger=None):
        if logger is not None:
            logger.info(f'[TTS] {text}')
        return text


class HttpTts:
    """通用 HTTP TTS：POST {"text": ...} 到 url，返回二进制音频。"""

    name = 'http'

    def __init__(self, url, api_key='', timeout=10.0, save_dir='/tmp/fishbot_tts'):
        self.url = url
        self.api_key = api_key
        self.timeout = float(timeout)
        self.save_dir = save_dir

    def speak(self, text, logger=None):
        headers = {'Content-Type': 'application/json'}
        if self.api_key:
            headers['Authorization'] = f'Bearer {self.api_key}'
        data = json.dumps({'text': text}).encode('utf-8')
        req = urllib.request.Request(self.url, data=data, headers=headers,
                                     method='POST')
        try:
            with urllib.request.urlopen(req, timeout=self.timeout) as resp:
                audio = resp.read()
                ctype = resp.headers.get('Content-Type', 'audio/mpeg')
        except Exception as exc:
            raise ProviderError(f'TTS 请求失败：{exc}') from exc
        ext = '.wav' if 'wav' in ctype else '.mp3'
        os.makedirs(self.save_dir, exist_ok=True)
        path = os.path.join(self.save_dir, f'tts_{abs(hash(text)) % 10 ** 8}{ext}')
        with open(path, 'wb') as fh:
            fh.write(audio)
        if logger is not None:
            logger.info(f'[TTS] {text} -> {path}')
        return path


def build_tts(url='', api_key='', save_dir='/tmp/fishbot_tts'):
    if not url:
        return NullTts()
    return HttpTts(url, api_key, save_dir=save_dir)


# ---------------------------------------------------------------- 语音识别
class NullAsr:
    """还没有麦克风/ASR 时用：直接走文本输入（终端或 /voice_command）。"""

    name = 'none'

    def transcribe(self, audio_bytes, fmt='wav'):
        raise ProviderError('ASR 未配置：先用文本输入或 /voice_command')


class HttpAsr:
    """通用 HTTP ASR：POST base64 音频，返回 {"text": ...}。"""

    name = 'http'

    def __init__(self, url, api_key='', timeout=20.0):
        self.url = url
        self.api_key = api_key
        self.timeout = float(timeout)

    def transcribe(self, audio_bytes, fmt='wav'):
        headers = {'Content-Type': 'application/json'}
        if self.api_key:
            headers['Authorization'] = f'Bearer {self.api_key}'
        payload = {
            'audio': base64.b64encode(audio_bytes).decode('ascii'),
            'format': fmt,
        }
        data = _post_json(self.url, payload, headers, self.timeout)
        text = data.get('text') if isinstance(data, dict) else None
        if not text:
            raise ProviderError(f'ASR 返回没有 text：{str(data)[:200]}')
        return str(text)


def build_asr(url='', api_key=''):
    return NullAsr() if not url else HttpAsr(url, api_key)


# ---------------------------------------------------------------- 视觉问答
def describe_image(llm, image_bytes, question, mime='image/jpeg'):
    """把一帧相机图发给多模态模型做场景描述。"""
    b64 = base64.b64encode(image_bytes).decode('ascii')
    messages = [{
        'role': 'user',
        'content': [
            {'type': 'text',
             'text': '你是一台场地里的小车，用简洁中文回答。问题：' + question},
            {'type': 'image_url',
             'image_url': {'url': f'data:{mime};base64,{b64}'}},
        ],
    }]
    # MockLLM 不认图片，给个固定答复，方便先跑通链路
    if isinstance(llm, MockLLM):
        return '（离线模式）我看到前方是场地道路，没有明显障碍。'
    return llm.chat(messages)