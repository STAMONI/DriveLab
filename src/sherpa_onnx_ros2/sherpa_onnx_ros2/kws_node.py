from pathlib import Path

import rclpy
import sherpa_onnx
from fishbot_msgs.msg import AudioFrame
from rclpy.node import Node
from std_msgs.msg import String

from .common import (
    ToggleMixin,
    audio_frame_to_float32,
    ensure_file,
    float_param,
    int_param,
    string_param,
)


DEFAULT_KWS_DIR = Path(
    "/home/fishros/sherpa-onnx/sherpa-onnx-kws-zipformer-wenetspeech-3.3M-2024-01-01"
)
DEFAULT_WAKE_WORDS = Path("/home/fishros/sherpa-onnx/wake_words.txt")


class SherpaKwsNode(Node, ToggleMixin):
    def __init__(self):
        Node.__init__(self, "sherpa_kws_node")
        ToggleMixin.__init__(self)

        self.declare_parameter("audio_topic", "/audio/mic")
        self.declare_parameter("detected_topic", "/speech/kws/detected")
        self.declare_parameter("service_name", "/speech/kws/enable")
        self.declare_parameter("tokens", str(DEFAULT_KWS_DIR / "tokens.txt"))
        self.declare_parameter(
            "encoder",
            str(DEFAULT_KWS_DIR / "encoder-epoch-12-avg-2-chunk-16-left-64.int8.onnx"),
        )
        self.declare_parameter(
            "decoder",
            str(DEFAULT_KWS_DIR / "decoder-epoch-12-avg-2-chunk-16-left-64.int8.onnx"),
        )
        self.declare_parameter(
            "joiner",
            str(DEFAULT_KWS_DIR / "joiner-epoch-12-avg-2-chunk-16-left-64.int8.onnx"),
        )
        self.declare_parameter("keywords_file", str(DEFAULT_WAKE_WORDS))
        self.declare_parameter("num_threads", 2)
        self.declare_parameter("keywords_score", 1.5)
        self.declare_parameter("keywords_threshold", 0.35)
        self.declare_parameter("num_trailing_blanks", 1)

        tokens = ensure_file(string_param(self, "tokens"))
        encoder = ensure_file(string_param(self, "encoder"))
        decoder = ensure_file(string_param(self, "decoder"))
        joiner = ensure_file(string_param(self, "joiner"))
        keywords_file = ensure_file(string_param(self, "keywords_file"))

        self.keyword_spotter = sherpa_onnx.KeywordSpotter(
            tokens=tokens,
            encoder=encoder,
            decoder=decoder,
            joiner=joiner,
            num_threads=int_param(self, "num_threads"),
            max_active_paths=4,
            keywords_file=keywords_file,
            keywords_score=float_param(self, "keywords_score"),
            keywords_threshold=float_param(self, "keywords_threshold"),
            num_trailing_blanks=int_param(self, "num_trailing_blanks"),
            provider="cpu",
        )
        self.stream = self.keyword_spotter.create_stream()
        detected_topic = string_param(self, "detected_topic")
        self.pub = self.create_publisher(String, detected_topic, 10)
        self.create_subscription(
            AudioFrame,
            string_param(self, "audio_topic"),
            self.audio_callback,
            20,
        )
        self.create_toggle_service(self, string_param(self, "service_name"))
        self.get_logger().info(f"KWS ready, wake words from {keywords_file}")

    def audio_callback(self, msg: AudioFrame):
        if not self.is_enabled() or msg.sample_rate != 16000 or not msg.data:
            return

        samples = audio_frame_to_float32(msg)
        self.stream.accept_waveform(16000, samples)
        while self.keyword_spotter.is_ready(self.stream):
            self.keyword_spotter.decode_stream(self.stream)
            result = self.keyword_spotter.get_result(self.stream)
            if result:
                self.keyword_spotter.reset_stream(self.stream)
                out = String()
                out.data = result
                self.pub.publish(out)
                self.get_logger().info(f"Wake word detected: {result}")


def main(args=None):
    rclpy.init(args=args)
    node = SherpaKwsNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()
