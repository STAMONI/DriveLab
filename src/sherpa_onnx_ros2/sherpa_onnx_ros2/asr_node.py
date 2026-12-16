from pathlib import Path

import rclpy
import sherpa_onnx
from fishbot_msgs.msg import AudioFrame
from rclpy.node import Node
from std_msgs.msg import String

from .common import (
    ToggleMixin,
    audio_frame_to_float32,
    bool_param,
    ensure_file,
    int_param,
    string_param,
)


DEFAULT_ASR_DIR = Path(
    "/home/fishros/sherpa-onnx/sherpa-onnx-sense-voice-zh-en-ja-ko-yue-int8-2024-07-17"
)


class SherpaAsrNode(Node, ToggleMixin):
    def __init__(self):
        Node.__init__(self, "sherpa_asr_node")
        ToggleMixin.__init__(self)

        self.declare_parameter("audio_topic", "/speech/vad/segment")
        self.declare_parameter("final_topic", "/speech/asr/final")
        self.declare_parameter("partial_topic", "/speech/asr/partial")
        self.declare_parameter("service_name", "/speech/asr/enable")
        self.declare_parameter("model", str(DEFAULT_ASR_DIR / "model.int8.onnx"))
        self.declare_parameter("tokens", str(DEFAULT_ASR_DIR / "tokens.txt"))
        self.declare_parameter("num_threads", 4)
        self.declare_parameter("use_itn", True)

        model = ensure_file(string_param(self, "model"))
        tokens = ensure_file(string_param(self, "tokens"))
        self.recognizer = sherpa_onnx.OfflineRecognizer.from_sense_voice(
            model=model,
            tokens=tokens,
            use_itn=bool_param(self, "use_itn"),
            num_threads=int_param(self, "num_threads"),
            debug=False,
        )

        self.final_pub = self.create_publisher(
            String, string_param(self, "final_topic"), 10
        )
        self.partial_pub = self.create_publisher(
            String, string_param(self, "partial_topic"), 10
        )
        self.create_subscription(
            AudioFrame,
            string_param(self, "audio_topic"),
            self.audio_callback,
            20,
        )
        self.create_toggle_service(self, string_param(self, "service_name"))
        self.get_logger().info(f"ASR ready using {model}")

    def audio_callback(self, msg: AudioFrame):
        if not self.is_enabled() or msg.sample_rate != 16000 or not msg.data:
            return

        samples = audio_frame_to_float32(msg)
        stream = self.recognizer.create_stream()
        stream.accept_waveform(16000, samples)
        self.recognizer.decode_stream(stream)
        text = stream.result.text.strip()
        if not text:
            return

        final_msg = String()
        final_msg.data = text
        self.final_pub.publish(final_msg)

        partial_msg = String()
        partial_msg.data = text
        self.partial_pub.publish(partial_msg)
        self.get_logger().info(f"ASR: {text}")


def main(args=None):
    rclpy.init(args=args)
    node = SherpaAsrNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()
