from pathlib import Path

import numpy as np
import rclpy
import sherpa_onnx
from fishbot_msgs.msg import AudioFrame
from rclpy.node import Node
from std_msgs.msg import Bool

from .common import (
    ToggleMixin,
    audio_frame_to_float32,
    ensure_file,
    float32_to_pcm16_bytes,
    float_param,
    string_param,
)


DEFAULT_VAD = Path("/home/fishros/sherpa-onnx/silero_vad.onnx")


class SherpaVadNode(Node, ToggleMixin):
    def __init__(self):
        Node.__init__(self, "sherpa_vad_node")
        ToggleMixin.__init__(self)

        self.declare_parameter("audio_topic", "/audio/mic")
        self.declare_parameter("speech_topic", "/speech/vad/is_speech")
        self.declare_parameter("segment_topic", "/speech/vad/segment")
        self.declare_parameter("service_name", "/speech/vad/enable")
        self.declare_parameter("model", str(DEFAULT_VAD))
        self.declare_parameter("threshold", 0.5)
        self.declare_parameter("min_silence_duration", 0.25)
        self.declare_parameter("min_speech_duration", 0.25)
        self.declare_parameter("max_speech_duration", 15.0)
        self.declare_parameter("buffer_size_in_seconds", 60.0)

        model = ensure_file(string_param(self, "model"))

        config = sherpa_onnx.VadModelConfig()
        config.silero_vad.model = model
        config.silero_vad.threshold = float_param(self, "threshold")
        config.silero_vad.min_silence_duration = float_param(
            self, "min_silence_duration"
        )
        config.silero_vad.min_speech_duration = float_param(self, "min_speech_duration")
        config.silero_vad.max_speech_duration = float_param(self, "max_speech_duration")
        config.sample_rate = 16000

        self.vad = sherpa_onnx.VoiceActivityDetector(
            config,
            buffer_size_in_seconds=float_param(self, "buffer_size_in_seconds"),
        )
        self.pending = np.array([], dtype=np.float32)
        self.last_state = False
        self.window_size = config.silero_vad.window_size

        self.speech_pub = self.create_publisher(
            Bool, string_param(self, "speech_topic"), 10
        )
        self.segment_pub = self.create_publisher(
            AudioFrame, string_param(self, "segment_topic"), 10
        )
        self.create_subscription(
            AudioFrame,
            string_param(self, "audio_topic"),
            self.audio_callback,
            20,
        )
        self.create_toggle_service(self, string_param(self, "service_name"))
        self.get_logger().info(f"VAD ready using {model}")

    def publish_state(self, value: bool):
        if value == self.last_state:
            return
        self.last_state = value
        msg = Bool()
        msg.data = value
        self.speech_pub.publish(msg)

    def audio_callback(self, msg: AudioFrame):
        if not self.is_enabled() or msg.sample_rate != 16000 or not msg.data:
            return

        samples = audio_frame_to_float32(msg)
        self.pending = np.concatenate((self.pending, samples))

        while len(self.pending) >= self.window_size:
            chunk = self.pending[: self.window_size]
            self.pending = self.pending[self.window_size :]
            self.vad.accept_waveform(chunk)
            self.publish_state(self.vad.is_speech_detected())

            while not self.vad.empty():
                segment = self.vad.front.samples
                pcm_bytes = float32_to_pcm16_bytes(segment)
                out = AudioFrame()
                out.header.stamp = self.get_clock().now().to_msg()
                out.header.frame_id = "speech_vad_segment"
                out.sample_rate = 16000
                out.channels = 1
                out.encoding = "S16_LE"
                out.is_microphone = True
                out.data = list(pcm_bytes)
                self.segment_pub.publish(out)
                self.vad.pop()
                self.publish_state(False)


def main(args=None):
    rclpy.init(args=args)
    node = SherpaVadNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()
