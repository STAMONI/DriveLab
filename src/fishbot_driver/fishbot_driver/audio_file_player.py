import shutil
import subprocess
import threading
import time
from importlib import import_module
from pathlib import Path
from typing import cast

import rclpy
from rclpy.node import Node


AudioFrame = import_module("fishbot_msgs.msg").AudioFrame


TOPIC_NAME = "audio/spk"
SAMPLE_RATE = 16000
CHANNELS = 1
ENCODING = "S16_LE"
CHUNK_MS = 64
INITIAL_BURST_CHUNKS = 3
AUDIO_FILE = ""
LOOP_PLAYBACK = False
FFMPEG_BIN = "ffmpeg"
FFMPEG_LOG_LEVEL = "error"


class FishBotAudioFilePlayer(Node):
    def __init__(self):
        super().__init__("fishbot_audio_file_player")

        self.declare_parameter("topic", TOPIC_NAME)
        self.declare_parameter("audio_file", AUDIO_FILE)
        self.declare_parameter("sample_rate", SAMPLE_RATE)
        self.declare_parameter("channels", CHANNELS)
        self.declare_parameter("encoding", ENCODING)
        self.declare_parameter("chunk_ms", CHUNK_MS)
        self.declare_parameter("loop_playback", LOOP_PLAYBACK)
        self.declare_parameter("ffmpeg_bin", FFMPEG_BIN)
        self.declare_parameter("ffmpeg_log_level", FFMPEG_LOG_LEVEL)

        self.topic = self._string_param("topic")
        self.audio_file = Path(self._string_param("audio_file")).expanduser()
        self.sample_rate = self._int_param("sample_rate")
        self.channels = self._int_param("channels")
        self.encoding = self._string_param("encoding")
        self.chunk_ms = self._int_param("chunk_ms")
        self.ffmpeg_bin = self._string_param("ffmpeg_bin")
        self.ffmpeg_log_level = self._string_param("ffmpeg_log_level")
        self.loop_playback = bool(
            cast(bool, self.get_parameter("loop_playback").value)
        )

        if not self.audio_file.is_file():
            raise FileNotFoundError(f"audio file not found: {self.audio_file}")
        if shutil.which(self.ffmpeg_bin) is None:
            raise FileNotFoundError(f"ffmpeg binary not found: {self.ffmpeg_bin}")

        self.chunk_size = max(
            1, self.sample_rate * self.channels * 2 * self.chunk_ms // 1000
        )
        self.chunk_period = self.chunk_ms / 1000.0

        self.pub = self.create_publisher(AudioFrame, self.topic, 20)
        self.stop_event = threading.Event()
        self.thread = threading.Thread(target=self.play_loop, daemon=True)
        self.decoder = None
        self.thread.start()

        self.get_logger().info(
            f"playing {self.audio_file} to {self.topic} with "
            f"{self.sample_rate}Hz/{self.channels}ch/{self.encoding}, "
            f"chunk_ms={self.chunk_ms}, loop={self.loop_playback}, decoder={self.ffmpeg_bin}"
        )

    def _int_param(self, name: str) -> int:
        return int(cast(int, self.get_parameter(name).value))

    def _string_param(self, name: str) -> str:
        return str(cast(str, self.get_parameter(name).value))

    def _start_decoder(self):
        self.decoder = subprocess.Popen(
            [
                self.ffmpeg_bin,
                "-nostdin",
                "-hide_banner",
                "-loglevel",
                self.ffmpeg_log_level,
                "-i",
                str(self.audio_file),
                "-vn",
                "-sn",
                "-dn",
                "-map",
                "0:a:0",
                "-f",
                "s16le",
                "-acodec",
                "pcm_s16le",
                "-ac",
                str(self.channels),
                "-ar",
                str(self.sample_rate),
                "-",
            ],
            stdout=subprocess.PIPE,
            stderr=subprocess.PIPE,
            bufsize=0,
        )

    def _publish_chunk(self, payload: bytes):
        frame = AudioFrame()
        frame.header.stamp = self.get_clock().now().to_msg()
        frame.header.frame_id = "audio_file"
        frame.sample_rate = self.sample_rate
        frame.channels = self.channels
        frame.encoding = self.encoding
        frame.is_microphone = False
        frame.data = list(payload)
        self.pub.publish(frame)

    def play_loop(self):
        while not self.stop_event.is_set():
            self._start_decoder()
            if self.decoder is None or self.decoder.stdout is None:
                return

            decoder_failed = False
            chunk_index = 0
            while not self.stop_event.is_set():
                payload = self.decoder.stdout.read(self.chunk_size)
                if not payload:
                    decoder_failed = self._decoder_failed()
                    break

                if len(payload) < self.chunk_size:
                    payload = payload + (b"\x00" * (self.chunk_size - len(payload)))

                self._publish_chunk(payload)
                chunk_index += 1
                if chunk_index >= INITIAL_BURST_CHUNKS:
                    self.stop_event.wait(self.chunk_period)

            if decoder_failed and not self.stop_event.is_set():
                error_message = self._read_decoder_error()
                self._stop_decoder()
                raise RuntimeError(
                    f"failed to decode audio file {self.audio_file}: {error_message}"
                )

            self._stop_decoder(terminate=not self.stop_event.is_set())
            if not self.loop_playback:
                break

        self.get_logger().info("audio file playback finished")

    def _decoder_failed(self) -> bool:
        if self.decoder is None:
            return False

        return self.decoder.poll() not in (None, 0)

    def _read_decoder_error(self) -> str:
        if self.decoder is None or self.decoder.stderr is None:
            return "unknown decoder error"

        try:
            stderr_output = self.decoder.stderr.read().decode("utf-8", errors="ignore")
        except OSError:
            stderr_output = ""

        stderr_output = stderr_output.strip()
        if stderr_output:
            return stderr_output

        return f"{self.ffmpeg_bin} exited with code {self.decoder.returncode}"

    def _stop_decoder(self, terminate: bool = False):
        if self.decoder is None:
            return

        if self.decoder.stdout is not None:
            try:
                self.decoder.stdout.close()
            except OSError:
                pass

        if self.decoder.stderr is not None:
            try:
                self.decoder.stderr.close()
            except OSError:
                pass

        if terminate:
            try:
                self.decoder.terminate()
            except OSError:
                pass

        try:
            self.decoder.wait(timeout=1.0)
        except subprocess.TimeoutExpired:
            self.decoder.kill()

        self.decoder = None

    def destroy_node(self):
        self.stop_event.set()
        self._stop_decoder(terminate=True)
        self.thread.join(timeout=1.0)
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = FishBotAudioFilePlayer()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()
