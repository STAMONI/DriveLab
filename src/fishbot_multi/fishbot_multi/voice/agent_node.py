"""语音智能体节点：一句话进 -> 意图 -> 动作 + 播报。

接入模型只要改参数（provider:=openai + base_url + model + api_key），
剩下的链路——校验、执行、安全兜底、播报——都已经就位。

用法举例：
    ros2 run fishbot_multi voice_agent --ros-args -p interactive:=true
    ros2 topic pub --once /voice_command std_msgs/String "{data: '往前走半米'}"
    # 接豆包方舟
    ros2 run fishbot_multi voice_agent --ros-args \
        -p provider:=openai \
        -p base_url:=https://ark.cn-beijing.volces.com/api/v3 \
        -p model:=ep-2024xxxx \
        -p api_key:=${FISHBOT_LLM_KEY}
"""

import json
import math
import queue
import re
import threading
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image, LaserScan  # noqa: F401  (LaserScan 仅保证依赖可用)
from nav_msgs.msg import Odometry
from std_msgs.msg import String
from geometry_msgs.msg import Twist

from .executor import ActionError, Executor
from .prompt import build_messages
from .providers import ProviderError, build_asr, build_llm, build_tts, describe_image
from .rag import KnowledgeBase
from .schema import IntentError, parse_intent

__all__ = ['AgentNode', 'main']

CHAT_SYSTEM = """你是场地里一台 FishBot 小车的车载助手，用简洁口语中文回答，
控制在 60 字以内。不要编造场地里没有的东西；不确定就说"这个我不清楚"。
"""


class RobotState:
    """执行器读的机器人状态，回调里更新。"""

    def __init__(self):
        self.pose = (0.0, 0.0, 0.0)
        self.traveled = 0.0
        self.light = 'UNKNOWN'
        self.safety_state = 'CLEAR'
        self.safety_stops = 0
        self.started_at = time.time()
        self.last_image = None
        self.last_image_ns = 0
        self._prev_pose = None
        self._prev_safety = 'CLEAR'

    def update_odom(self, msg):
        p = msg.pose.pose
        q = p.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                         1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        x, y = p.position.x, p.position.y
        if self._prev_pose is not None:
            dx = x - self._prev_pose[0]
            dy = y - self._prev_pose[1]
            self.traveled += math.hypot(dx, dy)
        self._prev_pose = (x, y)
        self.pose = (x, y, yaw)

    def update_safety(self, msg):
        state = str(msg.data).strip().upper()
        if state != self._prev_safety:
            if state != 'CLEAR':
                self.safety_stops += 1
            self._prev_safety = state
        self.safety_state = state


class AgentNode(Node):
    def __init__(self):
        super().__init__('voice_agent')

        # ---- 模型 ----
        self.declare_parameter('provider', 'mock')
        self.declare_parameter('base_url', '')
        self.declare_parameter('model', '')
        self.declare_parameter('api_key', '')
        self.declare_parameter('llm_timeout', 20.0)
        self.declare_parameter('asr_url', '')
        self.declare_parameter('tts_url', '')
        self.declare_parameter('tts_enabled', True)

        # ---- 话题 ----
        self.declare_parameter('voice_command_topic', '/voice_command')
        self.declare_parameter('reply_topic', '/agent_reply')
        self.declare_parameter('status_topic', '/agent_status')
        self.declare_parameter('tts_topic', '/tts_text')
        self.declare_parameter('cmd_topic', '/cmd_vel')
        self.declare_parameter('odom_topic', '/odom')
        self.declare_parameter('light_topic', '/traffic_light')
        self.declare_parameter('safety_topic', '/safety_state')
        self.declare_parameter('image_topic', '/image')

        # ---- 行为 ----
        self.declare_parameter('route_file', '')
        self.declare_parameter('overtake_cmd_topic', '/overtake_command')
        self.declare_parameter('knowledge_dir', '')
        self.declare_parameter('frame_id', 'map')
        self.declare_parameter('max_speed', 0.35)
        self.declare_parameter('interactive', False)
        self.declare_parameter('history_turns', 6)
        self.declare_parameter('interactive_prefix', '')

        self.state = RobotState()
        self._history = []
        self._pending = queue.Queue()
        self._stop_worker = threading.Event()

        try:
            self.llm = build_llm(
                self.get_parameter('provider').value,
                self.get_parameter('base_url').value,
                self.get_parameter('model').value,
                self.get_parameter('api_key').value,
                timeout=float(self.get_parameter('llm_timeout').value))
        except ProviderError as exc:
            self.get_logger().error(f'模型初始化失败：{exc}；退回 mock')
            from .providers import MockLLM
            self.llm = MockLLM()

        self.tts = build_tts(
            self.get_parameter('tts_url').value) \
            if bool(self.get_parameter('tts_enabled').value) else None
        self.asr = build_asr(self.get_parameter('asr_url').value)

        self.knowledge = KnowledgeBase(self.get_parameter('knowledge_dir').value)
        if self.knowledge.chunks:
            self.get_logger().info(
                f'知识库：{len(self.knowledge.chunks)} 段 '
                f'（{self.get_parameter("knowledge_dir").value}）')

        # 注意：rclpy.Node 有只读的 executor 属性，这里必须换个名字
        self.action_executor = Executor(
            self, self.state,
            cmd_topic=self.get_parameter('cmd_topic').value,
            route_file=self.get_parameter('route_file').value,
            max_speed=float(self.get_parameter('max_speed').value),
            frame_id=self.get_parameter('frame_id').value,
            overtake_cmd_topic=self.get_parameter('overtake_cmd_topic').value)

        # ---- IO ----
        self._reply_pub = self.create_publisher(
            String, self.get_parameter('reply_topic').value, 10)
        self._status_pub = self.create_publisher(
            String, self.get_parameter('status_topic').value, 10)
        self._tts_pub = self.create_publisher(
            String, self.get_parameter('tts_topic').value, 10)

        self.create_subscription(
            String, self.get_parameter('voice_command_topic').value,
            self._on_command, 10)
        self.create_subscription(
            Odometry, self.get_parameter('odom_topic').value,
            lambda m: self.state.update_odom(m), 10)
        self.create_subscription(
            String, self.get_parameter('light_topic').value,
            self._on_light, 10)
        self.create_subscription(
            String, self.get_parameter('safety_topic').value,
            lambda m: self.state.update_safety(m), 10)
        self.create_subscription(
            Image, self.get_parameter('image_topic').value,
            self._on_image, qos_profile_sensor_data)

        self._worker = threading.Thread(target=self._worker_loop, daemon=True)
        self._worker.start()

        if bool(self.get_parameter('interactive').value):
            threading.Thread(target=self._stdin_loop, daemon=True).start()

        self.get_logger().info(
            f'voice_agent 就绪：provider={getattr(self.llm, "name", "?")}，'
            f'命令话题={self.get_parameter("voice_command_topic").value}，'
            f'交互模式={bool(self.get_parameter("interactive").value)}')

    # ------------------------------------------------------------- 回调
    def _on_command(self, msg):
        text = str(msg.data).strip()
        if text:
            self.submit(text)

    def _on_light(self, msg):
        self.state.light = str(msg.data).strip().upper()

    def _on_image(self, msg):
        try:
            import numpy as np
            height, width, encoding, step = msg.height, msg.width, msg.encoding, msg.step
            rows = np.frombuffer(msg.data, dtype=np.uint8, count=height * step)
            if encoding.lower() in ('bgr8', 'rgb8'):
                img = rows.reshape(height, step)[:, :width * 3].reshape(
                    height, width, 3)
                if encoding.lower() == 'rgb8':
                    img = img[:, :, ::-1]
            elif encoding.lower() == 'mono8':
                img = rows.reshape(height, step)[:, :width].reshape(
                    height, width)
            else:
                return
            import cv2
            ok, buf = cv2.imencode('.jpg', img, [int(cv2.IMWRITE_JPEG_QUALITY), 80])
            if not ok:
                return
            self.state.last_image = buf.tobytes()
            self.state.last_image_ns = self.get_clock().now().nanoseconds
        except Exception as exc:  # 图像解码失败不该拖垮节点
            self.get_logger().debug(f'图像解码失败：{exc}')

    def _stdin_loop(self):
        prefix = str(self.get_parameter('interactive_prefix').value or '你> ')
        while rclpy.ok() and not self._stop_worker.is_set():
            try:
                line = input(prefix)
            except (EOFError, KeyboardInterrupt):
                break
            line = line.strip()
            if line:
                self.submit(line)

    # ------------------------------------------------------------- 入口
    def submit(self, text):
        """外部/终端/ASR 都走这里，丢进队列串行处理。"""
        self._pending.put(text)

    def _worker_loop(self):
        while not self._stop_worker.is_set():
            try:
                text = self._pending.get(timeout=0.2)
            except queue.Empty:
                continue
            try:
                self.handle_text(text)
            except Exception as exc:  # 单条指令失败不影响后续
                self.get_logger().error(f'处理失败：{exc}')
                self._reply('出了点问题，再说一遍', status=f'ERROR {exc}')

    def handle_text(self, text):
        self.get_logger().info(f'收到：{text}')
        self._status(f'THINKING {text[:30]}')

        knowledge = self.knowledge.search(text) if self.knowledge.chunks else ''
        messages = build_messages(text, knowledge, self._history[-2 * self._turns():])
        try:
            raw = self.llm.chat(messages)
        except ProviderError as exc:
            self.get_logger().error(f'模型调用失败：{exc}')
            self._reply('模型暂时连不上', status=f'LLM_ERROR {exc}')
            return

        payload = _extract_json(raw)
        if payload is None:
            self.get_logger().warn(f'模型输出不是 JSON：{raw[:200]}')
            self._reply('没听懂，再说一遍', status='PARSE_ERROR')
            return

        try:
            intent = parse_intent(payload)
        except IntentError as exc:
            self.get_logger().warn(f'意图非法：{exc} / {payload}')
            self._reply('这个动作我做不了', status=f'INTENT_ERROR {exc}')
            return

        self._remember('user', text)
        self._status(f'INTENT {intent.action}')
        try:
            say = self._dispatch(intent)
        except (ActionError, ProviderError) as exc:
            self.get_logger().error(f'{intent.action} 失败：{exc}')
            self._reply(f'没做成：{exc}', status=f'FAILED {exc}')
            return
        except Exception as exc:
            self.get_logger().error(f'{intent.action} 异常：{exc}')
            self._reply('执行出错', status=f'ERROR {exc}')
            return

        final = say or intent.say or '完成'
        self._remember('assistant', final)
        self._reply(final, status=f'DONE {intent.action}')

    def _turns(self):
        return max(1, int(self.get_parameter('history_turns').value))

    def _remember(self, role, text):
        self._history.append((role, text))
        keep = 2 * self._turns()
        if len(self._history) > keep:
            del self._history[:len(self._history) - keep]

    # ------------------------------------------------------------- 分发
    def _dispatch(self, intent):
        if intent.action == 'chat':
            return self._answer_chat(intent.args.get('text', ''))
        if intent.action == 'describe_scene':
            return self._describe_scene(intent.args.get('question', ''))
        if intent.action == 'report':
            return self._report()
        if intent.action == 'plan':
            return self._run_plan(intent)
        if intent.action == 'stop':
            self.action_executor.cancel()
            self.action_executor.run(intent)
            return intent.say or '已停车'

        if self.action_executor.busy:
            return '正在执行上一个任务，先停一下再下新指令'
        self._status(f'RUNNING {intent.action}')
        self.action_executor.run(intent)
        return intent.say

    def _run_plan(self, intent):
        steps = intent.args.get('steps') or []
        said = []
        for i, step in enumerate(steps):
            self._status(f'PLAN {i + 1}/{len(steps)} {step["action"]}')
            sub = parse_intent(step)
            result = self._dispatch(sub)
            if result:
                said.append(result)
        return intent.say or '；'.join(said)

    def _answer_chat(self, text):
        knowledge = self.knowledge.search(text) if self.knowledge.chunks else ''
        messages = [{'role': 'system',
                     'content': CHAT_SYSTEM + (f'\n\n参考资料：\n{knowledge}'
                                               if knowledge else '')}]
        messages += [{'role': r, 'content': t} for r, t in self._history[-2 * self._turns():]]
        messages.append({'role': 'user', 'content': text})
        try:
            answer = self.llm.chat(messages)
        except ProviderError as exc:
            return f'模型连不上：{exc}'
        if answer.strip().startswith('{'):
            # 模型误输出 JSON 时兜底
            payload = _extract_json(answer)
            if isinstance(payload, dict) and payload.get('say'):
                return str(payload['say'])
        return answer.strip()[:200]

    def _describe_scene(self, question):
        jpeg = self.state.last_image
        if not jpeg:
            return '相机还没出图'
        age = (self.get_clock().now().nanoseconds - self.state.last_image_ns) * 1e-9
        if age > 2.0:
            return '相机画面太旧了'
        return describe_image(self.llm, jpeg, question or '描述前方场景')

    def _report(self):
        s = self.state
        uptime = time.time() - s.started_at
        x, y, yaw = s.pose
        return (f'已运行 {uptime / 60:.0f} 分钟，走了 {s.traveled:.1f} 米，'
                f'跑完 {self.action_executor.total_laps} 圈，'
                f'被安全闸拦了 {s.safety_stops} 次；'
                f'当前位置 ({x:.2f}, {y:.2f})，'
                f'红绿灯 {s.light}')

    # ------------------------------------------------------------- 输出
    def _reply(self, text, status=''):
        self._reply_pub.publish(String(data=text))
        self._tts_pub.publish(String(data=text))
        if status:
            self._status(status)
        self.get_logger().info(f'回复：{text}')
        if self.tts is not None:
            try:
                self.tts.speak(text, self.get_logger())
            except ProviderError as exc:
                self.get_logger().warn(f'TTS 失败：{exc}')

    def _status(self, text):
        self._status_pub.publish(String(data=text))

    def destroy_node(self):
        self._stop_worker.set()
        try:
            self.action_executor.cancel()
        except Exception:
            pass
        super().destroy_node()


def _extract_json(text):
    """从模型输出里抠出第一个 JSON 对象。"""
    text = (text or '').strip()
    m = re.match(r'^```(?:json)?\s*(.*?)\s*```$', text, re.S)
    if m:
        text = m.group(1).strip()
    try:
        return json.loads(text)
    except json.JSONDecodeError:
        pass
    start = text.find('{')
    if start < 0:
        return None
    depth = 0
    for i in range(start, len(text)):
        if text[i] == '{':
            depth += 1
        elif text[i] == '}':
            depth -= 1
            if depth == 0:
                try:
                    return json.loads(text[start:i + 1])
                except json.JSONDecodeError:
                    return None
    return None


def main(args=None):
    rclpy.init(args=args)
    node = AgentNode()
    from rclpy.executors import MultiThreadedExecutor
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        try:
            rclpy.shutdown()
        except Exception:
            pass


if __name__ == '__main__':
    main()