#!/usr/bin/env python3
"""豆包 Seeduplex 3.0 实时全双工语音桥接（ROS 2 Node）。

把 fishbot_driver/audio_driver.py 的 ROS 2 音频话题与豆包 Seeduplex
端到端实时语音 WebSocket 服务连起来：

    audio/mic (AudioFrame) ──▶ 重采样 16 kHz ──▶ input_audio_buffer.append ──▶ 豆包
    audio/spk (AudioFrame) ◀── 重采样 16 kHz + 1024 字节分片 ◀── response.*audio.delta

用法：
    ros2 launch fishbot_driver base_laser.launch.py     # 先起音频驱动
    python3 demo_teach/doubao_voice_bridge.py
    python3 demo_teach/doubao_voice_bridge.py --text "你好"     # 无麦测试：发一条文本问候
    python3 demo_teach/doubao_voice_bridge.py --mute-mic        # 只测播报/文本，不上行麦克风

依赖：
    rclpy、fishbot_msgs、websockets（缺了会提示 pip3 install websockets）。
    重采样用标准库 audioop.ratecv（支持 24 kHz -> 16 kHz）；Python 3.13+ 标准库已移除
    audioop，会自动退回内置的等价纯 Python 实现（逐样本线性插值，行为一致）。

配置（命令行参数 > 环境变量 > 默认值）：
    DOUBAO_VOICE_URL       默认 wss://openspeech.bytedance.com/api/v3/duplex/realtime/dialogue
    DOUBAO_VOICE_API_KEY   默认 
                           注意：只读 DOUBAO_VOICE_API_KEY，绝不回退 OPENAI_API_KEY / ARK_API_KEY，
                           防止豆包语音 Key 和火山方舟视觉 Key 混用。
    DOUBAO_VOICE_SPEAKER   默认 zh_female_vv_jupiter_bigtts
    DOUBAO_VOICE_PROTO_VER 默认 1.2.6.1
"""

import argparse
import asyncio
import base64
import inspect
import json
import math
import os
import sys
import time
import uuid

try:
    import audioop as _audioop
except ImportError:  # pragma: no cover - 仅 Python 3.13+ 走到
    _audioop = None


# ------------------------------------------------------------------ 依赖检查
def _try_import(name, attr=None):
    """延迟导入并返回 (对象, 异常)；顶层不硬导入，保证缺依赖时也能打印中文提示。"""
    try:
        mod = __import__(name, fromlist=['*'])
        if attr:
            mod = getattr(mod, attr)
        return mod, None
    except ImportError as exc:
        return None, exc


rclpy, _RCLPY_IMPORT_ERROR = _try_import('rclpy')
Node, _NODE_IMPORT_ERROR = _try_import('rclpy.node', 'Node')
AudioFrame, _MSG_IMPORT_ERROR = _try_import('fishbot_msgs.msg', 'AudioFrame')
websockets, _WEBSOCKETS_IMPORT_ERROR = _try_import('websockets')
if rclpy is None and _RCLPY_IMPORT_ERROR is None:
    _RCLPY_IMPORT_ERROR = _NODE_IMPORT_ERROR
if Node is None:  # 没 ROS 时允许 import 本模块做自测；真正建节点前 check_dependencies 会拦下
    class Node:  # type: ignore[no-redef]
        def __init__(self, *args, **kwargs):
            pass

# ------------------------------------------------------------------ 配置
DEFAULT_VOICE_URL = 'wss://openspeech.bytedance.com/api/v3/duplex/realtime/dialogue'
DEFAULT_VOICE_API_KEY = ''
DEFAULT_VOICE_SPEAKER = 'zh_female_vv_jupiter_bigtts'
DEFAULT_VOICE_PROTO_VER = '1.2.6.1'

DEFAULT_MIC_TOPIC = 'audio/mic'
DEFAULT_SPK_TOPIC = 'audio/spk'

AUDIO_RATE = 16000               # ROS 2 音频话题统一采样率（audio_driver.py 的 ros_audio_rate）
SERVICE_INPUT_RATE = 16000       # 上行：16 kHz 单声道 16bit PCM
SERVICE_OUTPUT_RATE = 24000      # 下行：24 kHz 单声道 16bit PCM
AUDIO_CHANNELS = 1
AUDIO_ENCODING = 'S16_LE'
SAMPLE_WIDTH = 2                 # S16_LE = 2 字节
CHUNK_BYTES = 1024               # audio/spk 分片大小（16 kHz 单声道 ≈ 32 ms，与 audio_driver 一致）
MIC_FRAME_BYTES = 640            # 上行一帧：16 kHz 单声道 16bit 20 ms = 640 字节
UPLINK_QUEUE_MAX_FRAMES = 25     # 上行队列上限（约 0.5 s），积压时丢最旧帧保实时
LOOPBACK_VAD_RMS = 600           # --loopback-guard：播报中只有 RMS 超过该值的麦克风帧才放行
MAX_RECONNECT_DELAY = 10.0

DEFAULT_INSTRUCTIONS = (
    '你是 FishBot 智能小车的语音助手「小豆」。请用简洁、友好、口语化的中文回应，'
    '每次回复控制在 1~3 句话，适合直接语音播报。'
    '被问到小车怎么走、怎么遥控、怎么识别红绿灯时，用通俗的话说明；'
    '不确定的事情就直说不知道，不要编造。'
)


def load_settings(mic_topic=DEFAULT_MIC_TOPIC, spk_topic=DEFAULT_SPK_TOPIC,
                  mute_mic=False, loopback_guard=False):
    """读环境变量并返回配置 dict（命令行参数由调用方覆盖）。"""
    return {
        'url': (os.environ.get('DOUBAO_VOICE_URL') or DEFAULT_VOICE_URL).strip(),
        # 严禁回退 OPENAI_API_KEY / ARK_API_KEY：那是火山方舟视觉 Key。
        'api_key': (os.environ.get('DOUBAO_VOICE_API_KEY') or DEFAULT_VOICE_API_KEY).strip(),
        'speaker': (os.environ.get('DOUBAO_VOICE_SPEAKER') or DEFAULT_VOICE_SPEAKER).strip(),
        'proto_ver': (os.environ.get('DOUBAO_VOICE_PROTO_VER') or DEFAULT_VOICE_PROTO_VER).strip(),
        'instructions': (os.environ.get('DOUBAO_VOICE_INSTRUCTIONS') or DEFAULT_INSTRUCTIONS).strip(),
        'mic_topic': (mic_topic or DEFAULT_MIC_TOPIC).strip(),
        'spk_topic': (spk_topic or DEFAULT_SPK_TOPIC).strip(),
        'mute_mic': bool(mute_mic),
        'loopback_guard': bool(loopback_guard),
    }


# ------------------------------------------------------------------ 重采样
class Pcm16Resampler:
    """16bit 单声道 PCM 重采样（audioop.ratecv 优先，Python 3.13+ 退回纯 Python）。

    内部跨帧保存 ratecv 的 state，帧边界不会引入咔哒声。
    """

    def __init__(self, in_rate, out_rate):
        self.in_rate = int(in_rate)
        self.out_rate = int(out_rate)
        self._state = None
        self._pending = b''      # 仅纯 Python 回退路径使用
        self._phase = 0.0

    def process(self, data):
        if not data:
            return b''
        if self.in_rate == self.out_rate:
            return bytes(data)
        if _audioop is not None:
            out, self._state = _audioop.ratecv(
                bytes(data), SAMPLE_WIDTH, AUDIO_CHANNELS,
                self.in_rate, self.out_rate, self._state)
            return out
        return self._process_python(data)

    def _process_python(self, data):
        """逐样本线性插值的等价实现（仅 Python 3.13+ 缺 audioop 时用）。

        按源样本索引的线性插值，与 audioop.ratecv 的算法一致；每次回调的
        输入在通常使用场景下长度远大于一个输出样本，边界余量很小。
        """
        buf = self._pending + bytes(data)
        n = len(buf) // SAMPLE_WIDTH
        if n < 2:
            self._pending = buf
            return b''
        buf = buf[:n * SAMPLE_WIDTH]
        samples = memoryview(buf).cast('h')
        step = self.in_rate / float(self.out_rate)
        out = bytearray()
        phase = self._phase
        while phase <= n - 1:
            idx = int(phase)
            frac = phase - idx
            if frac == 0.0 or idx + 1 >= n:
                value = samples[idx]
            else:
                a = samples[idx]
                b = samples[idx + 1]
                value = int(a + (b - a) * frac)
                if value > 32767:
                    value = 32767
                elif value < -32768:
                    value = -32768
            out += int(value).to_bytes(2, 'little', signed=True)
            phase += step
        # 保留最后一个样本作为下一段的插值起点
        self._phase = phase - (n - 1)
        self._pending = buf[(n - 1) * SAMPLE_WIDTH:]
        return bytes(out)


def resample_pcm(data, in_rate, out_rate):
    """一次性重采样工具（自测/外部调用用）。"""
    return Pcm16Resampler(in_rate, out_rate).process(data)


# ------------------------------------------------------------------ WebSocket 兼容
def _websocket_connect_args(api_key):
    """兼容 websockets >=14（additional_headers）和旧版（extra_headers）。

    返回 (connect_callable, kwargs)；URL 由调用方传入。
    """
    headers = {'X-Api-Key': api_key}
    try:
        from websockets.asyncio.client import connect  # websockets >= 13/14 新 API
        return connect, {'additional_headers': headers}
    except ImportError:
        pass
    from websockets import connect  # 旧 API（11/12/13）
    try:
        if 'additional_headers' in inspect.signature(connect).parameters:
            return connect, {'additional_headers': headers}
    except (TypeError, ValueError):  # pragma: no cover - 拿不到签名按旧版
        pass
    return connect, {'extra_headers': headers}


def make_event(event_type, **fields):
    payload = {'type': event_type, 'event_id': uuid.uuid4().hex}
    payload.update(fields)
    return payload


def build_session_create(settings):
    return make_event(
        'session.create',
        session={
            'model': settings['proto_ver'],
            'voice': settings['speaker'],
            'input_audio_format': 'pcm16',
            'output_audio_format': 'pcm16',
            'input_audio_sample_rate': SERVICE_INPUT_RATE,
            'output_audio_sample_rate': SERVICE_OUTPUT_RATE,
            'instructions': settings['instructions'],
        },
    )


def build_text_turn(text):
    """一段文本问候：conversation.item.create（user 文本消息）+ response.create。"""
    return [
        make_event('conversation.item.create', item={
            'type': 'message',
            'role': 'user',
            'content': [{'type': 'input_text', 'text': text}],
        }),
        make_event('response.create'),
    ]


def build_audio_append(pcm16):
    return make_event(
        'input_audio_buffer.append',
        audio=base64.b64encode(pcm16).decode('ascii'),
    )


def _pcm16_rms(pcm16):
    """16bit 单声道 PCM 的 RMS 幅度（--loopback-guard 用），不依赖 audioop。"""
    import array
    n = len(pcm16) // 2
    if n < 1:
        return 0.0
    samples = array.array('h')
    samples.frombytes(pcm16[:n * 2])
    if sys.byteorder != 'little':
        samples.byteswap()
    total = 0
    for s in samples:
        total += s * s
    return math.sqrt(total / float(n))


# ------------------------------------------------------------------ 桥接节点
class DoubaoVoiceBridge(Node):
    def __init__(self, args):
        super().__init__('doubao_voice_bridge')
        self.args = args
        self.settings = load_settings(
            mic_topic=args.mic_topic,
            spk_topic=args.spk_topic,
            mute_mic=args.mute_mic,
            loopback_guard=args.loopback_guard,
        )
        if args.url:
            self.settings['url'] = args.url.strip()
        if args.api_key:
            self.settings['api_key'] = args.api_key.strip()
        if args.speaker:
            self.settings['speaker'] = args.speaker.strip()
        if args.proto_ver:
            self.settings['proto_ver'] = args.proto_ver.strip()
        if args.instructions:
            self.settings['instructions'] = args.instructions.strip()

        self.mic_topic = self.settings['mic_topic']
        self.spk_topic = self.settings['spk_topic']
        self.mute_mic = self.settings['mute_mic']

        self._mic_frames = 0
        self._spk_frames = 0
        self._connected_once = False
        self._sealed = False             # 关闭中：回调/协程直接丢帧

        # ROS 2 回调线程 → asyncio 事件循环（队列在 run_forever 里创建）
        self._loop = None
        self._mic_queue = None

        self._playback_active = False    # 服务端正在播报（--loopback-guard 用）
        self._last_gap_log = 0.0
        self._output_rate = SERVICE_OUTPUT_RATE
        self._spk_resampler = Pcm16Resampler(SERVICE_OUTPUT_RATE, AUDIO_RATE)
        self._spk_buffer = bytearray()
        self._mic_resamplers = {}        # 话题采样率 -> Pcm16Resampler
        self._mic_pending = bytearray()  # 上行分帧余量（对齐 640 字节）
        self._warned_channels = set()

        # 话题（对齐 fishbot_driver/audio_driver.py）
        self.create_subscription(AudioFrame, self.mic_topic, self._on_mic, 10)
        self.spk_pub = self.create_publisher(AudioFrame, self.spk_topic, 10)

        self.get_logger().info(
            f'Seeduplex 语音桥接已就绪：url={self.settings["url"]} '
            f'speaker={self.settings["speaker"]} proto_ver={self.settings["proto_ver"]} '
            f'mic={self.mic_topic} spk={self.spk_topic} mute_mic={self.mute_mic}')
        self.get_logger().info(
            '鉴权：DOUBAO_VOICE_API_KEY（X-Api-Key 头），不可与 OPENAI_API_KEY / '
            'ARK_API_KEY（方舟视觉）混用')

    # -------------------------------------------------------------- ROS 回调
    def _on_mic(self, msg):
        """audio/mic → 重采样到 16 kHz → 交给 asyncio 上行协程。"""
        if self._sealed or self.mute_mic or self._loop is None:
            return
        data = bytes(msg.data)
        if not data:
            return
        rate = int(getattr(msg, 'sample_rate', 0) or 0)
        channels = int(getattr(msg, 'channels', 1) or 1)
        if channels != 1:
            if channels not in self._warned_channels:
                self._warned_channels.add(channels)
                self.get_logger().warning(
                    f'麦克风帧 channels={channels}，本节点只支持单声道，已丢弃')
            return
        if rate <= 0:
            rate = AUDIO_RATE
        if rate != AUDIO_RATE:
            rs = self._mic_resamplers.get(rate)
            if rs is None:
                rs = Pcm16Resampler(rate, AUDIO_RATE)
                self._mic_resamplers[rate] = rs
            data = rs.process(data)
            if not data:
                return
        self._mic_frames += 1
        self._push_mic_data(data)

    def _push_mic_data(self, data):
        """把重采样后的 16 kHz PCM 按 20 ms 帧写入 asyncio 队列（线程安全）。"""
        self._mic_pending.extend(data)
        frames = []
        while len(self._mic_pending) >= MIC_FRAME_BYTES:
            frames.append(bytes(self._mic_pending[:MIC_FRAME_BYTES]))
            del self._mic_pending[:MIC_FRAME_BYTES]
        if not frames:
            return
        try:
            self._loop.call_soon_threadsafe(self._enqueue_mic_frames, frames)
        except RuntimeError:  # 事件循环已关闭
            return

    def _enqueue_mic_frames(self, frames):
        # 本函数由 call_soon_threadsafe 调度到 asyncio 事件循环线程执行，
        # 事件循环本身串行化回调，无需再加锁。
        if self._sealed:
            return
        for frame in frames:
            try:
                self._mic_queue.put_nowait(frame)
            except asyncio.QueueFull:
                # 上行积压：丢最旧一帧，保实时（语音宁可丢帧也不延迟）
                try:
                    self._mic_queue.get_nowait()
                except asyncio.QueueEmpty:
                    pass
                try:
                    self._mic_queue.put_nowait(frame)
                except asyncio.QueueFull:
                    pass

    def _on_service_audio(self, pcm16):
        """服务端 24 kHz PCM → 重采样 16 kHz → 1024 字节分片 → audio/spk。"""
        if not pcm16 or self._sealed:
            return
        out = self._spk_resampler.process(pcm16)
        if not out:
            return
        self._spk_buffer.extend(out)
        while len(self._spk_buffer) >= CHUNK_BYTES:
            chunk = bytes(self._spk_buffer[:CHUNK_BYTES])
            del self._spk_buffer[:CHUNK_BYTES]
            self._publish_spk_chunk(chunk)

    def _publish_spk_chunk(self, chunk):
        msg = AudioFrame()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'speech_tts'
        msg.sample_rate = AUDIO_RATE
        msg.channels = AUDIO_CHANNELS
        msg.encoding = AUDIO_ENCODING
        msg.is_microphone = False
        msg.data = list(chunk)
        self.spk_pub.publish(msg)
        self._spk_frames += 1

    def _flush_spk_tail(self):
        """一轮回复结束：把不足 1024 字节的尾巴补零成一片发出去。"""
        if not self._spk_buffer:
            return
        tail = bytes(self._spk_buffer)
        self._spk_buffer.clear()
        if len(tail) % SAMPLE_WIDTH:
            tail += b'\x00'
        tail += b'\x00' * (CHUNK_BYTES - len(tail))
        self._publish_spk_chunk(tail)

    def _clear_playback(self, reason='打断'):
        """打断/错误时清空待播缓冲（已发布到话题的分片无法回收）。"""
        dropped = len(self._spk_buffer)
        self._spk_buffer.clear()
        self._playback_active = False
        if dropped:
            self.get_logger().info(f'已清空待播语音缓冲（{reason}，{dropped} 字节）')

    # -------------------------------------------------------------- 事件循环
    def run_forever(self):
        """创建事件循环并跑断线自动重连主循环（阻塞，直到 Ctrl+C/shutdown）。"""
        self._loop = asyncio.new_event_loop()
        self._mic_queue = asyncio.Queue(maxsize=UPLINK_QUEUE_MAX_FRAMES)
        asyncio.set_event_loop(self._loop)
        try:
            self._loop.run_until_complete(self._main())
        except KeyboardInterrupt:
            pass
        finally:
            self.shutdown()

    async def _main(self):
        delay = 1.0
        while not self._sealed:
            try:
                await self._connect_once()
                delay = 1.0
            except asyncio.CancelledError:
                break
            except Exception as exc:  # noqa: BLE001 - 任何异常都走重连
                if self._sealed:
                    break
                self.get_logger().error(f'语音连接异常：{exc!r}')
            if self._sealed:
                break
            self.get_logger().info(f'{delay:.1f} s 后重连...')
            await asyncio.sleep(delay)
            delay = min(delay * 2.0, MAX_RECONNECT_DELAY)

    async def _connect_once(self):
        connect, kwargs = _websocket_connect_args(self.settings['api_key'])
        async with connect(
                self.settings['url'], ping_interval=20, ping_timeout=20,
                close_timeout=3, max_size=None, **kwargs) as ws:
            self.get_logger().info(f'已连接 {self.settings["url"]}')
            self._connected_once = True

            # 连接成功立即创建会话
            await self._send_json(ws, build_session_create(self.settings))

            # 重连后按服务端默认 24 kHz 重置重采样器（不丢队列里的麦克风帧）
            self._output_rate = SERVICE_OUTPUT_RATE
            self._spk_resampler = Pcm16Resampler(SERVICE_OUTPUT_RATE, AUDIO_RATE)
            self._spk_buffer.clear()

            tasks = [
                asyncio.create_task(self._recv_loop(ws)),
                asyncio.create_task(self._send_mic_loop(ws)),
            ]
            text_task = (
                asyncio.create_task(self._send_text_turn(ws))
                if self.args.text else None
            )
            try:
                done, pending = await asyncio.wait(
                    tasks, return_when=asyncio.FIRST_COMPLETED)
                if text_task is not None and not text_task.done():
                    text_task.cancel()
                for task in pending:
                    task.cancel()
                for task in pending:
                    try:
                        await task
                    except (asyncio.CancelledError, Exception):  # noqa: BLE001
                        pass
                for task in done:
                    exc = task.exception()
                    if exc is not None:
                        raise exc
            finally:
                if text_task is not None and not text_task.done():
                    text_task.cancel()
                self._playback_active = False
                self._spk_buffer.clear()

    async def _send_json(self, ws, payload):
        await ws.send(json.dumps(payload, ensure_ascii=False))

    async def _send_text_turn(self, ws):
        """启动后发一条文本问候：conversation.item.create + response.create。"""
        # 稍等 session.created，避免抢在服务端初始化前发文本
        await asyncio.sleep(0.3)
        for payload in build_text_turn(self.args.text):
            await self._send_json(ws, payload)
        self.get_logger().info(f'已发送文本问候：{self.args.text}')

    async def _send_mic_loop(self, ws):
        """从队列取 20 ms 帧上行；--mute-mic 时不发送任何音频。"""
        if self.mute_mic:
            self.get_logger().info('已开启 --mute-mic：不上行麦克风')
            while True:  # 挂在连接上，等 recv 协程结束/被取消
                await asyncio.sleep(3600)
        while True:
            frame = await self._mic_queue.get()
            if self.settings.get('loopback_guard') and self._playback_active:
                # 回声抑制：播报中只放行明显高于底噪的麦克风帧
                rms = _pcm16_rms(frame)
                if rms < LOOPBACK_VAD_RMS:
                    continue
                now = time.monotonic()
                if now - self._last_gap_log > 2.0:
                    self._last_gap_log = now
                    self.get_logger().info(
                        f'播报中检测到较大麦克风能量（rms={rms:.0f}），放行上行（可能打断）')
            await self._send_json(ws, build_audio_append(frame))

    async def _recv_loop(self, ws):
        while True:
            try:
                message = await ws.recv()
            except Exception as exc:  # noqa: BLE001 - 连接断开交给外层重连
                if not self._sealed:
                    self.get_logger().warning(f'语音连接中断：{exc!r}')
                return
            await self._handle_message(ws, message)

    # -------------------------------------------------------------- 下行处理
    async def _handle_message(self, ws, message):
        if isinstance(message, (bytes, bytearray)):
            self._on_service_audio(bytes(message))
            return
        try:
            event = json.loads(message)
        except (TypeError, ValueError):
            self.get_logger().info(f'收到非 JSON 文本帧：{str(message)[:200]}')
            return
        if not isinstance(event, dict):
            return
        await self._dispatch_event(ws, event)

    async def _dispatch_event(self, ws, event):
        etype = str(event.get('type') or '')
        if etype in ('response.audio.delta', 'response.output_audio.delta'):
            b64 = event.get('delta') or event.get('audio') or ''
            if not b64:
                return
            try:
                pcm = base64.b64decode(b64)
            except Exception as exc:  # noqa: BLE001
                self.get_logger().warning(f'音频 delta base64 解码失败：{exc}')
                return
            self._playback_active = True
            self._on_service_audio(pcm)
        elif etype in ('response.audio.started', 'response.output_audio.started'):
            self._playback_active = True
        elif etype in ('response.audio.done', 'response.output_audio.done'):
            self._playback_active = False
            self._flush_spk_tail()
        elif etype in ('response.done', 'response.completed'):
            self._playback_active = False
            self._flush_spk_tail()
        elif etype in ('response.audio_transcript.delta',
                       'response.output_audio_transcript.delta',
                       'response.text.delta', 'response.output_text.delta'):
            delta = event.get('delta') or ''
            if delta:
                self.get_logger().info(f'[AI] {delta}')
        elif etype in ('response.audio_transcript.done',
                       'response.output_audio_transcript.done',
                       'response.text.done', 'response.output_text.done'):
            text = event.get('transcript') or event.get('text') or ''
            if text:
                self.get_logger().info(f'[AI回复] {text}')
        elif etype == 'conversation.item.input_audio_transcription.delta':
            delta = event.get('delta') or ''
            if delta:
                self.get_logger().info(f'[你] {delta}')
        elif etype == 'conversation.item.input_audio_transcription.completed':
            text = event.get('transcript') or event.get('text') or ''
            if text:
                self.get_logger().info(f'[用户转写] {text}')
        elif etype == 'input_audio_buffer.speech_started':
            # 用户打断：清空待播队列，恢复正常上行
            self.get_logger().info('检测到用户说话（speech_started）：清空待播，允许打断')
            self._clear_playback('用户打断')
        elif etype == 'input_audio_buffer.speech_stopped':
            self.get_logger().info('用户说完（speech_stopped）')
        elif etype in ('response.canceled', 'response.cancelled'):
            self._clear_playback('服务端取消回复')
        elif etype == 'session.created':
            self.get_logger().info('会话已创建（session.created），可以开始对话')
            self._maybe_refresh_rate(event)
        elif etype == 'session.updated':
            self._maybe_refresh_rate(event)
        elif etype == 'error':
            detail = json.dumps(event, ensure_ascii=False)
            self.get_logger().error(f'服务端报错：{detail[:600]}')
            self._clear_playback('服务端报错')
        elif etype in ('session.closed', 'session.close'):
            self.get_logger().warning(
                f'服务端关闭会话：{json.dumps(event, ensure_ascii=False)[:300]}')
        elif self.args.verbose:
            # 其它事件只打印类型，方便排查协议改名
            self.get_logger().info(
                f'事件 {etype}: {json.dumps(event, ensure_ascii=False)[:300]}')

    def _maybe_refresh_rate(self, event):
        """服务端若在 session 里声明了别的输出采样率，就跟着换重采样器。"""
        session = event.get('session')
        if not isinstance(session, dict):
            return
        try:
            rate = int(session.get('output_audio_sample_rate'))
        except (TypeError, ValueError):
            return
        if rate > 0 and rate != self._output_rate:
            self.get_logger().warning(
                f'服务端输出采样率 {rate} 与预设 {SERVICE_OUTPUT_RATE} 不同，已切换重采样')
            self._output_rate = rate
            self._spk_resampler = Pcm16Resampler(rate, AUDIO_RATE)

    # -------------------------------------------------------------- 关闭
    def shutdown(self):
        self._sealed = True
        if self._loop is None:
            return
        if not self._loop.is_closed():
            try:
                for task in asyncio.all_tasks(self._loop):
                    task.cancel()
            except RuntimeError:
                pass
        try:
            if self._connected_once:
                self.get_logger().info(
                    f'语音桥接退出：上行 {self._mic_frames} 帧，播报 {self._spk_frames} 片')
            if not self._loop.is_closed():
                self._loop.close()
        except Exception:  # noqa: BLE001
            pass


# ------------------------------------------------------------------ 命令行
def parse_args(argv):
    ap = argparse.ArgumentParser(
        description='豆包 Seeduplex 3.0 实时全双工语音桥接（ROS 2 Node）')
    ap.add_argument('--mic-topic', default=DEFAULT_MIC_TOPIC,
                    help=f'麦克风话题，默认 {DEFAULT_MIC_TOPIC}')
    ap.add_argument('--spk-topic', default=DEFAULT_SPK_TOPIC,
                    help=f'扬声器话题，默认 {DEFAULT_SPK_TOPIC}')
    ap.add_argument('--mute-mic', action='store_true',
                    help='不上行麦克风，只测试播报/文本')
    ap.add_argument('--text', default='',
                    help='启动后发一条文本问候（conversation.item.create + response.create），无麦测试用')
    ap.add_argument('--url', default='', help='覆盖 DOUBAO_VOICE_URL')
    ap.add_argument('--api-key', default='',
                    help='覆盖 DOUBAO_VOICE_API_KEY（语音专用 Key，不要填方舟视觉 Key）')
    ap.add_argument('--speaker', default='', help='覆盖 DOUBAO_VOICE_SPEAKER')
    ap.add_argument('--proto-ver', default='', help='覆盖 DOUBAO_VOICE_PROTO_VER')
    ap.add_argument('--instructions', default='',
                    help='系统人设提示词（覆盖内置 DEFAULT_INSTRUCTIONS）')
    ap.add_argument('--loopback-guard', action='store_true',
                    help='播报中只放行能量较大的麦克风帧，降低自激串话（无 AEC 时推荐）')
    ap.add_argument('--verbose', action='store_true', help='打印所有服务端事件类型')
    return ap.parse_known_args(argv)


def check_dependencies():
    """启动前依赖检查；缺依赖给出清晰中文提示并返回 False。"""
    ok = True
    if _RCLPY_IMPORT_ERROR is not None or _NODE_IMPORT_ERROR is not None:
        print(f'[依赖缺失] 导入 rclpy 失败：{_RCLPY_IMPORT_ERROR or _NODE_IMPORT_ERROR}')
        print('  → 请先 source /opt/ros/humble/setup.bash')
        ok = False
    if _MSG_IMPORT_ERROR is not None:
        print(f'[依赖缺失] 导入 fishbot_msgs.msg.AudioFrame 失败：{_MSG_IMPORT_ERROR}')
        print('  → 请先 source 工作空间 install/setup.bash（或 colcon build 生成 fishbot_msgs）')
        ok = False
    if _WEBSOCKETS_IMPORT_ERROR is not None:
        print(f'[依赖缺失] 导入 websockets 失败：{_WEBSOCKETS_IMPORT_ERROR}')
        print('  → 请先执行：pip3 install websockets')
        ok = False
    return ok


def main(argv=None):
    argv = list(sys.argv[1:] if argv is None else argv)
    args, ros_args = parse_args(argv)

    if not check_dependencies():
        return 1

    rclpy.init(args=['--ros-args'] + ros_args if ros_args else None)
    node = None
    try:
        node = DoubaoVoiceBridge(args)
        node.run_forever()
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            try:
                node.destroy_node()
            except Exception:  # noqa: BLE001
                pass
        try:
            rclpy.shutdown()
        except Exception:  # noqa: BLE001
            pass
    return 0


# ------------------------------------------------------------------ 自测
def _self_test():
    """不依赖 ROS 的最小自检。"""
    pcm = bytearray()
    for i in range(4800):  # 24 kHz 0.2 s 正弦
        pcm += int(3000 * math.sin(2 * math.pi * 440 * i / 24000.0)).to_bytes(
            2, 'little', signed=True)
    out = resample_pcm(bytes(pcm), 24000, 16000)
    print('resample 24k->16k:', len(pcm), '->', len(out), 'bytes',
          '(expect ≈6400)')
    assert abs(len(out) - 6400) < 16
    print('session.create:', json.dumps(build_session_create(
        load_settings()), ensure_ascii=False)[:220])
    print('text turn:', [e['type'] for e in build_text_turn('你好')])


if __name__ == '__main__':
    sys.exit(main())
