from collections import deque
import audioop
import socket
import threading
import time
import wave
from importlib import import_module
from pathlib import Path
from typing import cast

import rclpy
from rclpy.node import Node

from .audio_utils import Pcm16Resampler

AudioFrame = import_module("fishbot_msgs.msg").AudioFrame


DEVICE_IP = "192.168.4.1"
MIC_PORT = 8886
SPK_PORT = 8885
LOCAL_MIC_PORT = 8886
DEVICE_AUDIO_RATE = 8000
ROS_AUDIO_RATE = 16000
AUDIO_CHANNELS = 1
AUDIO_FORMAT = "S16_LE"
CHUNK_SIZE = 1024
HEARTBEAT_INTERVAL = 1.0
SPK_FLUSH_INTERVAL = 0.02
SPK_INITIAL_BURST_CHUNKS = 3
SPK_QUEUE_MAX_CHUNKS = 3
SPEAKER_AUTO_GAIN_TARGET_PEAK = 32767
SPEAKER_AUTO_GAIN_ENABLED = False
DEBUG_SPK_DUMP_PATH = ""
DEBUG_TTS_CAPTURE_DIR = "/tmp/fishbot_tts_captures"
MIC_TOPIC = "audio/mic"
SPK_TOPIC = "audio/spk"


class FishBotAudioDriver(Node):
    def __init__(self):
        super().__init__("fishbot_audio_driver")

        self.declare_parameter("device_ip", DEVICE_IP)
        self.declare_parameter("mic_port", MIC_PORT)
        self.declare_parameter("spk_port", SPK_PORT)
        self.declare_parameter("local_mic_port", LOCAL_MIC_PORT)
        self.declare_parameter("device_audio_rate", DEVICE_AUDIO_RATE)
        self.declare_parameter("ros_audio_rate", ROS_AUDIO_RATE)
        self.declare_parameter("audio_channels", AUDIO_CHANNELS)
        self.declare_parameter("audio_format", AUDIO_FORMAT)
        self.declare_parameter("chunk_size", CHUNK_SIZE)
        self.declare_parameter("spk_flush_interval", SPK_FLUSH_INTERVAL)
        self.declare_parameter("debug_spk_dump_path", DEBUG_SPK_DUMP_PATH)
        self.declare_parameter("debug_tts_capture_dir", DEBUG_TTS_CAPTURE_DIR)
        self.declare_parameter("heartbeat_interval", HEARTBEAT_INTERVAL)
        self.declare_parameter("speaker_auto_gain", SPEAKER_AUTO_GAIN_ENABLED)
        self.declare_parameter(
            "speaker_auto_gain_target_peak", SPEAKER_AUTO_GAIN_TARGET_PEAK
        )
        self.declare_parameter("speaker_auto_gain_warmup_ms", 0)
        self.declare_parameter("speaker_utterance_gap_ms", 300)
        self.declare_parameter("mic_topic", MIC_TOPIC)
        self.declare_parameter("spk_topic", SPK_TOPIC)

        self.device_ip = self._string_param("device_ip")
        self.mic_port = self._int_param("mic_port")
        self.spk_port = self._int_param("spk_port")
        self.local_mic_port = self._int_param("local_mic_port")
        self.device_audio_rate = self._int_param("device_audio_rate")
        self.ros_audio_rate = self._int_param("ros_audio_rate")
        self.audio_channels = self._int_param("audio_channels")
        self.audio_format = self._string_param("audio_format")
        self.chunk_size = self._int_param("chunk_size")
        self.spk_flush_interval = float(
            cast(float, self.get_parameter("spk_flush_interval").value)
        )
        self.debug_spk_dump_path = self._string_param("debug_spk_dump_path")
        self.debug_tts_capture_dir = self._string_param("debug_tts_capture_dir").strip()
        self.heartbeat_interval = float(
            cast(float, self.get_parameter("heartbeat_interval").value)
        )
        self.speaker_auto_gain = bool(
            cast(bool, self.get_parameter("speaker_auto_gain").value)
        )
        self.speaker_auto_gain_target_peak = max(
            1,
            min(32767, self._int_param("speaker_auto_gain_target_peak")),
        )
        self.speaker_auto_gain_warmup_ms = int(
            cast(int, self.get_parameter("speaker_auto_gain_warmup_ms").value)
        )
        self.speaker_utterance_gap_ms = int(
            cast(int, self.get_parameter("speaker_utterance_gap_ms").value)
        )
        self.mic_topic = self._string_param("mic_topic")
        self.spk_topic = self._string_param("spk_topic")

        self.stop_event = threading.Event()
        self.mic_socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.mic_socket.bind(("0.0.0.0", self.local_mic_port))
        self.mic_socket.settimeout(0.5)
        self.spk_socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.mic_resampler = Pcm16Resampler(
            input_rate=self.device_audio_rate,
            output_rate=self.ros_audio_rate,
            channels=self.audio_channels,
        )
        self.spk_resampler = Pcm16Resampler(
            input_rate=self.ros_audio_rate,
            output_rate=self.device_audio_rate,
            channels=self.audio_channels,
        )
        self.spk_buffer = bytearray()
        self.spk_lock = threading.Lock()
        self.spk_queue = deque(maxlen=SPK_QUEUE_MAX_CHUNKS)
        self.spk_queue_lock = threading.Lock()
        self.last_spk_enqueue_time = 0.0
        self.last_spk_send_time = 0.0
        self.spk_burst_remaining = SPK_INITIAL_BURST_CHUNKS
        self.spk_auto_gain_enabled_after = 0.0
        self.spk_chunk_duration = self.chunk_size / (
            self.device_audio_rate * self.audio_channels * 2
        )
        self.spk_dump_lock = threading.Lock()
        self.spk_dump_writer = None
        self.tts_capture_dir = None
        self.tts_capture_index = 0
        self.tts_capture_raw_file = None
        self.tts_capture_wav_writer = None
        self.tts_capture_active = False
        if self.debug_spk_dump_path:
            self.spk_dump_writer = wave.open(self.debug_spk_dump_path, "wb")
            self.spk_dump_writer.setnchannels(self.audio_channels)
            self.spk_dump_writer.setsampwidth(2)
            self.spk_dump_writer.setframerate(self.device_audio_rate)
        if self.debug_tts_capture_dir:
            self.tts_capture_dir = Path(self.debug_tts_capture_dir).expanduser()
            self.tts_capture_dir.mkdir(parents=True, exist_ok=True)

        self.mic_pub = self.create_publisher(AudioFrame, self.mic_topic, 10)
        self.create_subscription(AudioFrame, self.spk_topic, self.spk_callback, 3)
        self.create_timer(self.spk_flush_interval / 2.0, self.flush_speaker_buffer)

        self.threads = [
            threading.Thread(target=self.mic_heartbeat_loop, daemon=True),
            threading.Thread(target=self.mic_receive_loop, daemon=True),
            threading.Thread(target=self.spk_send_loop, daemon=True),
        ]
        for thread in self.threads:
            thread.start()

        self.get_logger().info(
            f"audio node started, mic={self.device_ip}:{self.mic_port}, spk={self.device_ip}:{self.spk_port}, pub={self.mic_topic}, sub={self.spk_topic}, device_rate={self.device_audio_rate}, ros_rate={self.ros_audio_rate}"
        )
        self.get_logger().info(
            "speaker auto gain: "
            f"enabled={self.speaker_auto_gain}, "
            f"target_peak={self.speaker_auto_gain_target_peak}, "
            f"warmup_ms={self.speaker_auto_gain_warmup_ms}"
        )
        if self.spk_dump_writer is not None:
            self.get_logger().info(f"speaker dump enabled: {self.debug_spk_dump_path}")
        if self.tts_capture_dir is not None:
            self.get_logger().info(
                "tts speaker capture enabled: "
                f"{self.tts_capture_dir} "
                f"(pcm/wav, {self.device_audio_rate}Hz mono S16_LE)"
            )

    def _int_param(self, name: str) -> int:
        return int(cast(int, self.get_parameter(name).value))

    def _string_param(self, name: str) -> str:
        return str(cast(str, self.get_parameter(name).value))

    def mic_heartbeat_loop(self):
        while not self.stop_event.is_set():
            try:
                self.mic_socket.sendto(b"1", (self.device_ip, self.mic_port))
            except OSError:
                pass
            self.stop_event.wait(self.heartbeat_interval)

    def mic_receive_loop(self):
        while not self.stop_event.is_set():
            try:
                data, _ = self.mic_socket.recvfrom(2048)
            except socket.timeout:
                continue
            except OSError:
                break

            ros_data = self.mic_resampler.process(data)
            if not ros_data:
                continue

            msg = AudioFrame()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.header.frame_id = "audio_mic"
            msg.sample_rate = self.ros_audio_rate
            msg.channels = self.audio_channels
            msg.encoding = self.audio_format
            msg.is_microphone = True
            msg.data = list(ros_data)
            self.mic_pub.publish(msg)

    def spk_callback(self, msg):
        if not msg.data:
            return
        is_tts_frame = msg.header.frame_id == "speech_tts"
        payload = bytes(msg.data)
        if msg.sample_rate != self.ros_audio_rate:
            self.get_logger().warn(
                f"speaker frame sample rate {msg.sample_rate} does not match expected ROS rate {self.ros_audio_rate}; resampling anyway"
            )
        payload = self.spk_resampler.process(payload)
        if not payload:
            return
        now = time.monotonic()
        if (
            self.last_spk_enqueue_time <= 0.0
            or now - self.last_spk_enqueue_time
            >= self.speaker_utterance_gap_ms / 1000.0
        ):
            if is_tts_frame:
                self._start_tts_capture()
            elif self.tts_capture_active:
                self._close_tts_capture()
            self.spk_auto_gain_enabled_after = (
                now + self.speaker_auto_gain_warmup_ms / 1000.0
            )
        if self.speaker_auto_gain:
            payload = self._apply_speaker_auto_gain(payload, now)
            if not payload:
                return

        with self.spk_lock:
            self.spk_buffer.extend(payload)
            self.last_spk_enqueue_time = now

        self._drain_speaker_buffer(pad_final_chunk=False)

    def _send_speaker_chunk(self, payload: bytes):
        if self.spk_dump_writer is not None:
            with self.spk_dump_lock:
                self.spk_dump_writer.writeframes(payload)
        try:
            self.spk_socket.sendto(payload, (self.device_ip, self.spk_port))
            self.last_spk_send_time = time.monotonic()
        except OSError as exc:
            self.get_logger().error(f"speaker send failed: {exc}")

    def spk_send_loop(self):
        while not self.stop_event.is_set():
            payload = None
            with self.spk_queue_lock:
                if self.spk_queue:
                    payload = self.spk_queue.popleft()

            if payload is None:
                # The device starts playback after receiving three chunks.
                # Re-arm the burst whenever the stream goes idle so each new
                # utterance avoids two extra 64 ms pacing intervals.
                self.spk_burst_remaining = SPK_INITIAL_BURST_CHUNKS
                self.stop_event.wait(self.spk_chunk_duration / 4.0)
                continue

            if self.spk_burst_remaining > 0:
                self.spk_burst_remaining -= 1
            else:
                now = time.monotonic()
                delay = self.spk_chunk_duration - (now - self.last_spk_send_time)
                if self.last_spk_send_time > 0.0 and delay > 0.0:
                    self.stop_event.wait(delay)

            self._send_speaker_chunk(payload)

    def _drain_speaker_buffer(self, pad_final_chunk: bool):
        chunks = []
        with self.spk_lock:
            while len(self.spk_buffer) >= self.chunk_size:
                chunks.append(bytes(self.spk_buffer[: self.chunk_size]))
                del self.spk_buffer[: self.chunk_size]

            if pad_final_chunk and self.spk_buffer:
                padded = bytes(self.spk_buffer) + b"\x00" * (
                    self.chunk_size - len(self.spk_buffer)
                )
                chunks.append(padded)
                self.spk_buffer.clear()

        if not chunks:
            return

        if self.tts_capture_active:
            self._write_tts_capture_chunks(chunks)
            if pad_final_chunk:
                self._close_tts_capture()

        with self.spk_queue_lock:
            self.spk_queue.extend(chunks)

    def _start_tts_capture(self):
        if self.tts_capture_dir is None:
            return

        self._close_tts_capture()
        timestamp = time.strftime("%Y%m%d-%H%M%S")
        millis = int((time.time() % 1.0) * 1000.0)
        self.tts_capture_index += 1
        stem = f"tts_{timestamp}_{millis:03d}_{self.tts_capture_index:04d}"
        raw_path = self.tts_capture_dir / f"{stem}.pcm"
        wav_path = self.tts_capture_dir / f"{stem}.wav"

        self.tts_capture_raw_file = raw_path.open("wb")
        self.tts_capture_wav_writer = wave.open(str(wav_path), "wb")
        self.tts_capture_wav_writer.setnchannels(self.audio_channels)
        self.tts_capture_wav_writer.setsampwidth(2)
        self.tts_capture_wav_writer.setframerate(self.device_audio_rate)
        self.tts_capture_active = True
        self.get_logger().info(f"capturing tts speaker audio: {raw_path.name}")

    def _write_tts_capture_chunks(self, chunks):
        if (
            not self.tts_capture_active
            or self.tts_capture_raw_file is None
            or self.tts_capture_wav_writer is None
        ):
            return

        for chunk in chunks:
            self.tts_capture_raw_file.write(chunk)
            self.tts_capture_wav_writer.writeframes(chunk)

    def _close_tts_capture(self):
        if self.tts_capture_raw_file is not None:
            self.tts_capture_raw_file.close()
            self.tts_capture_raw_file = None
        if self.tts_capture_wav_writer is not None:
            self.tts_capture_wav_writer.close()
            self.tts_capture_wav_writer = None
        self.tts_capture_active = False

    def _apply_speaker_auto_gain(self, payload: bytes, now: float) -> bytes:
        if len(payload) < 2:
            return payload
        if now < self.spk_auto_gain_enabled_after:
            return payload

        peak = audioop.max(payload, 2)
        if peak <= 0:
            return payload

        gain = float(self.speaker_auto_gain_target_peak) / float(peak)
        if gain <= 1.0:
            return payload

        return audioop.mul(payload, 2, gain)

    def flush_speaker_buffer(self):
        with self.spk_lock:
            should_flush = bool(self.spk_buffer) and (
                time.monotonic() - self.last_spk_enqueue_time >= self.spk_flush_interval
            )

        if should_flush:
            self._drain_speaker_buffer(pad_final_chunk=True)

    def destroy_node(self):
        self.stop_event.set()
        self.mic_socket.close()
        self.spk_socket.close()

        for thread in self.threads:
            thread.join(timeout=1.0)
        if self.spk_dump_writer is not None:
            with self.spk_dump_lock:
                self.spk_dump_writer.close()
        self._close_tts_capture()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = FishBotAudioDriver()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()
