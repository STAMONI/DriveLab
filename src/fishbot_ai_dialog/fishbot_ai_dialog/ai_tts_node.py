import os
import audioop
import queue
import threading
import time
import tempfile
import urllib.request
import wave
from pathlib import Path

import numpy as np
import rclpy
from fishbot_msgs.msg import AudioFrame
from rclpy.node import Node
from std_msgs.msg import String
from std_srvs.srv import SetBool

try:
    import dashscope
    from dashscope.audio.qwen_tts import SpeechSynthesizer
    DASHSCOPE_AVAILABLE = True
except ImportError:
    DASHSCOPE_AVAILABLE = False


INITIAL_BURST_CHUNKS = 3


def float32_to_pcm16_bytes(samples: np.ndarray) -> bytes:
    """将 float32 数组转换为 PCM16 字节"""
    samples = np.clip(samples, -1.0, 1.0)
    samples = (samples * 32767).astype(np.int16)
    return samples.tobytes()


def wav_to_pcm16(wav_file: str) -> tuple:
    """从 WAV 文件读取 PCM16 音频数据
    返回 (pcm_bytes, sample_rate)
    """
    with wave.open(wav_file, 'rb') as wav:
        params = wav.getparams()
        sample_rate = params.framerate
        n_frames = params.nframes
        audio_data = wav.readframes(n_frames)
        return audio_data, sample_rate


class AiTtsNode(Node):
    def __init__(self):
        super().__init__("ai_tts_node")

        # 参数声明
        self.declare_parameter("input_topic", "/speech/ai_tts/input")
        self.declare_parameter("output_topic", "/audio/spk")
        self.declare_parameter("asr_service_name", "/speech/asr/enable")
        self.declare_parameter("mute_asr_during_tts", True)
        
        # Qwen TTS 参数
        # qwen-tts 支持的音色: Cherry, Serena, Ethan, Chelsie
        self.declare_parameter("tts_voice", "Chelsie")
        self.declare_parameter("api_key", "")
        self.declare_parameter("output_sample_rate", 16000)
        
        # 音频处理参数（参考 sherpa_tts_node）
        self.declare_parameter("volume_gain", 1.0)
        self.declare_parameter("chunk_ms", 64)
        self.declare_parameter("pre_speech_silence_ms", 0)
        self.declare_parameter("post_speech_silence_ms", 150)

        # 获取参数
        self.input_topic = self.get_parameter("input_topic").value
        self.output_topic = self.get_parameter("output_topic").value
        self.asr_service_name = self.get_parameter("asr_service_name").value
        self.mute_asr_during_tts = bool(self.get_parameter("mute_asr_during_tts").value)
        self.tts_voice = self.get_parameter("tts_voice").value
        self.output_sample_rate = int(self.get_parameter("output_sample_rate").value)
        self.volume_gain = self.get_parameter("volume_gain").value
        self.chunk_ms = self.get_parameter("chunk_ms").value
        self.pre_speech_silence_ms = self.get_parameter("pre_speech_silence_ms").value
        self.post_speech_silence_ms = self.get_parameter("post_speech_silence_ms").value

        # 设置 API Key
        key_from_param = str(self.get_parameter("api_key").value).strip()
        key_from_env = os.getenv("DASHSCOPE_API_KEY", "").strip()
        api_key = key_from_param or key_from_env

        if not DASHSCOPE_AVAILABLE:
            self.get_logger().error(
                "DashScope SDK not installed. Install with: pip install dashscope"
            )
        else:
            dashscope.api_key = api_key

        self.api_key = api_key
        self.tts_queue = queue.Queue()
        self.worker_stop_event = threading.Event()
        self.worker_thread = threading.Thread(target=self._tts_worker_loop, daemon=True)

        # 创建临时目录
        self.temp_dir = Path(tempfile.gettempdir()) / "fishbot_tts"
        self.temp_dir.mkdir(exist_ok=True)

        # 创建发布者和订阅者
        self.output_pub = self.create_publisher(
            AudioFrame, self.output_topic, 20
        )
        self.asr_toggle_client = self.create_client(SetBool, self.asr_service_name)
        self._tts_state_lock = threading.Lock()
        self._tts_active_count = 0
        self.create_subscription(
            String, self.input_topic, self.text_callback, 20
        )

        self.get_logger().info(
            f"Qwen AI TTS node started (model: qwen-tts, voice: {self.tts_voice})"
        )
        self.get_logger().info(
            f"  Output: {self.output_topic}, Chunk: {self.chunk_ms}ms"
        )
        if not self.api_key:
            self.get_logger().warn("No API key found. Set DASHSCOPE_API_KEY env var.")
        self.worker_thread.start()

    def text_callback(self, msg: String):
        """处理输入文本"""
        if not msg.data.strip() or not DASHSCOPE_AVAILABLE:
            return
        if not self.api_key:
            self.get_logger().error("API key not configured")
            return

        self.tts_queue.put(msg.data.strip())

    def _tts_worker_loop(self):
        while not self.worker_stop_event.is_set():
            try:
                text = self.tts_queue.get(timeout=0.2)
            except queue.Empty:
                continue

            try:
                self._synthesize_and_publish(text)
            finally:
                self.tts_queue.task_done()

    def _synthesize_and_publish(self, text: str):
        """合成并发送音频"""
        try:
            self.get_logger().info(f"Synthesizing: {text}")

            # 调用 TTS API
            response = SpeechSynthesizer.call(
                model="qwen-tts",
                text=text,
                api_key=self.api_key,
                voice=self.tts_voice
            )

            # 检查响应
            if response.get('status_code') != 200:
                error_msg = response.get('message', 'Unknown error')
                self.get_logger().error(f"TTS API error: {error_msg}")
                return

            # 获取音频 URL
            audio_output = response.get('output')
            if not audio_output:
                self.get_logger().error("No audio output in response")
                return

            audio_url = audio_output.get('audio', {}).get('url')
            if not audio_url:
                self.get_logger().error("No audio URL in response")
                return

            # 下载音频文件
            audio_file = self._download_audio(audio_url)
            if not audio_file:
                return

            # 读取并发送音频
            self._begin_tts_playback()
            try:
                self._publish_audio_frames(audio_file, text)
            finally:
                self._end_tts_playback()

        except Exception as e:
            self.get_logger().error(f"TTS synthesis failed: {e}")
            import traceback
            traceback.print_exc()

    def _begin_tts_playback(self):
        if not self.mute_asr_during_tts:
            return
        with self._tts_state_lock:
            self._tts_active_count += 1
            if self._tts_active_count == 1:
                self._set_asr_enabled(False)

    def _end_tts_playback(self):
        if not self.mute_asr_during_tts:
            return
        with self._tts_state_lock:
            self._tts_active_count = max(0, self._tts_active_count - 1)
            if self._tts_active_count == 0:
                self._set_asr_enabled(True)

    def _set_asr_enabled(self, enabled: bool):
        if not self.asr_toggle_client.wait_for_service(timeout_sec=0.2):
            self.get_logger().warn(
                f"ASR toggle service unavailable: {self.asr_service_name}"
            )
            return

        request = SetBool.Request()
        request.data = enabled
        future = self.asr_toggle_client.call_async(request)

        def _done_callback(done_future):
            try:
                response = done_future.result()
                if response is None or not response.success:
                    self.get_logger().warn(
                        f"ASR toggle failed: enabled={enabled}, response={response}"
                    )
            except Exception as exc:
                self.get_logger().warn(f"ASR toggle call failed: {exc}")

        future.add_done_callback(_done_callback)

    def destroy_node(self):
        self.worker_stop_event.set()
        if hasattr(self, "worker_thread"):
            self.worker_thread.join(timeout=1.0)
        super().destroy_node()

    def _download_audio(self, url: str) -> Path:
        """从 URL 下载音频文件"""
        try:
            timestamp = int(time.time() * 1000)
            audio_file = self.temp_dir / f"tts_{timestamp}.wav"

            self.get_logger().debug(f"Downloading audio from: {url}")
            urllib.request.urlretrieve(url, audio_file)

            self.get_logger().debug(f"Audio saved to: {audio_file}")
            return audio_file
        except Exception as e:
            self.get_logger().error(f"Failed to download audio: {e}")
            return None

    def _publish_audio_frames(self, audio_file: Path, text: str):
        """读取 WAV 文件并分块发送 AudioFrame"""
        try:
            # 读取 WAV 文件
            pcm_bytes, sample_rate = wav_to_pcm16(str(audio_file))

            if sample_rate != self.output_sample_rate:
                pcm_bytes, _ = audioop.ratecv(
                    pcm_bytes,
                    2,
                    1,
                    sample_rate,
                    self.output_sample_rate,
                    None,
                )
                sample_rate = self.output_sample_rate

            # 转换为 numpy 数组
            samples = np.frombuffer(pcm_bytes, dtype=np.int16).astype(np.float32) / 32768.0

            # 应用音量增益
            if self.volume_gain != 1.0:
                if self.volume_gain > 2.0:
                    self.get_logger().warn(
                        f"volume_gain={self.volume_gain} is high and may cause clipping"
                    )
                samples = np.clip(samples * self.volume_gain, -1.0, 1.0)

            # 转换回 PCM16
            pcm_bytes = float32_to_pcm16_bytes(samples)

            # 计算分块大小
            chunk_size = max(1, sample_rate * 2 * self.chunk_ms // 1000)

            # 添加前置静音
            pre_roll_bytes = b""
            if self.pre_speech_silence_ms > 0:
                silence_samples = max(
                    1, sample_rate * self.pre_speech_silence_ms // 1000
                )
                pre_roll_bytes += b"\x00\x00" * silence_samples
                # 对齐到 chunk_size
                alignment_padding = (-len(pre_roll_bytes)) % chunk_size
                if alignment_padding > 0:
                    pre_roll_bytes = (b"\x00" * alignment_padding) + pre_roll_bytes

            # 添加后置静音
            post_roll_bytes = b""
            if self.post_speech_silence_ms > 0:
                silence_samples = max(
                    1, sample_rate * self.post_speech_silence_ms // 1000
                )
                post_roll_bytes += b"\x00\x00" * silence_samples

            # 合并所有音频数据
            full_pcm = pre_roll_bytes + pcm_bytes + post_roll_bytes

            # 分块发送
            for chunk_index, start in enumerate(
                range(0, len(full_pcm), chunk_size), start=1
            ):
                payload = full_pcm[start : start + chunk_size]
                
                frame = AudioFrame()
                frame.header.stamp = self.get_clock().now().to_msg()
                frame.header.frame_id = "speech_tts"
                frame.sample_rate = sample_rate
                frame.channels = 1
                frame.encoding = "S16_LE"
                frame.is_microphone = False
                frame.data = list(payload)
                
                self.output_pub.publish(frame)
                if chunk_index >= INITIAL_BURST_CHUNKS:
                    time.sleep(self.chunk_ms / 1000.0)

            self.get_logger().info(f"TTS published: {text}")

        except Exception as e:
            self.get_logger().error(f"Failed to publish audio frames: {e}")
            import traceback
            traceback.print_exc()


def main(args=None):
    rclpy.init(args=args)
    node = AiTtsNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
