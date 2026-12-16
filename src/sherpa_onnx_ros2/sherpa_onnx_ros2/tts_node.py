import threading
import time
from pathlib import Path

import numpy as np
import rclpy
import sherpa_onnx
from fishbot_msgs.msg import AudioFrame
from rclpy.node import Node
from std_msgs.msg import String

from .common import (
    ToggleMixin,
    ensure_file,
    float32_to_pcm16_bytes,
    float_param,
    int_param,
    string_param,
)


DEFAULT_TTS_DIR = Path("/home/fishros/sherpa-onnx/sherpa-onnx-vits-zh-ll")
PRE_ROLL_TONE_FREQ_HZ = 880.0
INITIAL_BURST_CHUNKS = 3


class SherpaTtsNode(Node, ToggleMixin):
    def __init__(self):
        Node.__init__(self, "sherpa_tts_node")
        ToggleMixin.__init__(self)

        self.declare_parameter("input_topic", "/speech/tts/input")
        self.declare_parameter("output_topic", "/audio/spk")
        self.declare_parameter("service_name", "/speech/tts/enable")
        self.declare_parameter("model", str(DEFAULT_TTS_DIR / "model.onnx"))
        self.declare_parameter("lexicon", str(DEFAULT_TTS_DIR / "lexicon.txt"))
        self.declare_parameter("tokens", str(DEFAULT_TTS_DIR / "tokens.txt"))
        self.declare_parameter(
            "rule_fsts",
            ",".join(
                [
                    str(DEFAULT_TTS_DIR / "phone.fst"),
                    str(DEFAULT_TTS_DIR / "date.fst"),
                    str(DEFAULT_TTS_DIR / "number.fst"),
                ]
            ),
        )
        self.declare_parameter("sid", 2)
        self.declare_parameter("speed", 1.0)
        self.declare_parameter("volume_gain", 1.0)
        self.declare_parameter("num_threads", 4)
        self.declare_parameter("chunk_ms", 64)
        self.declare_parameter("pre_speech_silence_ms", 0)
        self.declare_parameter("post_speech_silence_ms", 300)
        self.declare_parameter("pre_speech_tone_ms", 0)
        self.declare_parameter("pre_speech_tone_level", 0.0)
        self.declare_parameter("pre_speech_lead_ms", 0)
        self.declare_parameter("pre_speech_lead_level", 0.0)
        self.declare_parameter("short_text_max_chars", 2)
        self.declare_parameter("short_text_max_speech_ms", 400)
        self.declare_parameter("short_text_lead_ms", 0)
        self.declare_parameter("short_text_lead_level", 0.0)

        model = ensure_file(string_param(self, "model"))
        lexicon = ensure_file(string_param(self, "lexicon"))
        tokens = ensure_file(string_param(self, "tokens"))
        rule_fsts = string_param(self, "rule_fsts")
        for item in rule_fsts.split(","):
            ensure_file(item)

        config = sherpa_onnx.OfflineTtsConfig(
            model=sherpa_onnx.OfflineTtsModelConfig(
                vits=sherpa_onnx.OfflineTtsVitsModelConfig(
                    model=model,
                    lexicon=lexicon,
                    tokens=tokens,
                ),
                provider="cpu",
                num_threads=int_param(self, "num_threads"),
                debug=False,
            ),
            rule_fsts=rule_fsts,
            max_num_sentences=1,
        )
        if not config.validate():
            raise ValueError("Invalid TTS config")

        self.tts = sherpa_onnx.OfflineTts(config)
        self.output_pub = self.create_publisher(
            AudioFrame, string_param(self, "output_topic"), 20
        )
        self.create_subscription(
            String,
            string_param(self, "input_topic"),
            self.text_callback,
            20,
        )
        self.create_toggle_service(self, string_param(self, "service_name"))
        self.get_logger().info(f"TTS ready using {model}")

    def text_callback(self, msg: String):
        if not self.is_enabled() or not msg.data.strip():
            return
        thread = threading.Thread(target=self._speak, args=(msg.data,), daemon=True)
        thread.start()

    def _speak(self, text: str):
        gen_config = sherpa_onnx.GenerationConfig()
        gen_config.sid = int_param(self, "sid")
        gen_config.speed = float_param(self, "speed")
        gen_config.silence_scale = 0.2
        audio = self.tts.generate(text, gen_config)
        if len(audio.samples) == 0:
            self.get_logger().error("TTS generation failed")
            return

        volume_gain = float_param(self, "volume_gain")
        if volume_gain > 2.0:
            self.get_logger().warn(
                f"volume_gain={volume_gain} is high and may cause clipping"
            )
        samples = np.asarray(audio.samples, dtype=np.float32)
        samples = np.clip(samples * volume_gain, -1.0, 1.0)

        pcm_bytes = float32_to_pcm16_bytes(samples)
        chunk_ms = int_param(self, "chunk_ms")
        chunk_size = max(1, audio.sample_rate * 2 * chunk_ms // 1000)
        pre_speech_silence_ms = int_param(self, "pre_speech_silence_ms")
        post_speech_silence_ms = int_param(self, "post_speech_silence_ms")
        pre_speech_tone_ms = int_param(self, "pre_speech_tone_ms")
        pre_speech_tone_level = float_param(self, "pre_speech_tone_level")
        pre_speech_lead_ms = int_param(self, "pre_speech_lead_ms")
        pre_speech_lead_level = float_param(self, "pre_speech_lead_level")
        short_text_max_chars = int_param(self, "short_text_max_chars")
        short_text_max_speech_ms = int_param(self, "short_text_max_speech_ms")
        short_text_lead_ms = int_param(self, "short_text_lead_ms")
        short_text_lead_level = float_param(self, "short_text_lead_level")
        speech_duration_ms = int(len(samples) * 1000 / audio.sample_rate)

        pre_roll_bytes = b""
        if pre_speech_silence_ms > 0:
            silence_samples = max(1, audio.sample_rate * pre_speech_silence_ms // 1000)
            pre_roll_bytes += b"\x00\x00" * silence_samples

        if pre_speech_tone_ms > 0 and pre_speech_tone_level > 0.0:
            tone_samples = max(1, audio.sample_rate * pre_speech_tone_ms // 1000)
            pre_roll_bytes += self._build_pre_roll_tone(
                tone_samples,
                audio.sample_rate,
                pre_speech_tone_level,
            )

        if pre_roll_bytes or pre_speech_lead_ms > 0:
            # Keep speech onset on a frame boundary so the first phoneme
            # does not land in the tail of a mixed silence/speech packet.
            alignment_padding = (-len(pre_roll_bytes)) % chunk_size
            if alignment_padding > 0:
                pre_roll_bytes = (b"\x00" * alignment_padding) + pre_roll_bytes

            effective_lead_ms = pre_speech_lead_ms
            effective_lead_level = pre_speech_lead_level
            if (
                len(text.strip()) <= short_text_max_chars
                or speech_duration_ms <= short_text_max_speech_ms
            ):
                effective_lead_ms = max(effective_lead_ms, short_text_lead_ms, chunk_ms)
                effective_lead_level = max(
                    effective_lead_level,
                    short_text_lead_level,
                )

            pcm_bytes = pre_roll_bytes + self._build_pre_speech_lead(
                samples,
                audio.sample_rate,
                effective_lead_ms,
                effective_lead_level,
                chunk_size,
            ) + pcm_bytes

        if post_speech_silence_ms > 0:
            silence_samples = max(1, audio.sample_rate * post_speech_silence_ms // 1000)
            pcm_bytes = pcm_bytes + (b"\x00\x00" * silence_samples)

        for chunk_index, start in enumerate(
            range(0, len(pcm_bytes), chunk_size), start=1
        ):
            payload = pcm_bytes[start : start + chunk_size]
            frame = AudioFrame()
            frame.header.stamp = self.get_clock().now().to_msg()
            frame.header.frame_id = "speech_tts"
            frame.sample_rate = audio.sample_rate
            frame.channels = 1
            frame.encoding = "S16_LE"
            frame.is_microphone = False
            frame.data = list(payload)
            self.output_pub.publish(frame)
            if chunk_index >= INITIAL_BURST_CHUNKS:
                time.sleep(chunk_ms / 1000.0)

        self.get_logger().info(f"TTS spoke: {text}")

    def _build_pre_roll_tone(
        self,
        sample_count: int,
        sample_rate: int,
        level: float,
    ) -> bytes:
        amplitude = max(0.0, min(level, 0.2))
        if sample_count <= 0 or amplitude <= 0.0:
            return b""

        t = np.arange(sample_count, dtype=np.float32) / float(sample_rate)
        envelope = np.linspace(0.0, 1.0, sample_count, dtype=np.float32)
        tone = np.sin(2.0 * np.pi * PRE_ROLL_TONE_FREQ_HZ * t) * amplitude * envelope
        return float32_to_pcm16_bytes(tone.astype(np.float32))

    def _build_pre_speech_lead(
        self,
        samples: np.ndarray,
        sample_rate: int,
        lead_ms: int,
        lead_level: float,
        chunk_size: int,
    ) -> bytes:
        amplitude = max(0.0, min(lead_level, 1.0))
        if len(samples) == 0 or lead_ms <= 0 or amplitude <= 0.0:
            return b""

        min_lead_samples = max(1, chunk_size // 2)
        requested_lead_samples = max(1, sample_rate * lead_ms // 1000)
        lead_samples = min(len(samples), max(requested_lead_samples, min_lead_samples))
        lead = np.copy(samples[:lead_samples])
        lead *= amplitude

        if lead_samples > 1:
            lead *= np.linspace(0.35, 1.0, lead_samples, dtype=np.float32)

        lead = np.clip(lead, -1.0, 1.0)
        lead_bytes = float32_to_pcm16_bytes(lead.astype(np.float32))
        alignment_padding = (-len(lead_bytes)) % chunk_size
        if alignment_padding > 0:
            lead_bytes = lead_bytes + (b"\x00" * alignment_padding)
        return lead_bytes


def main(args=None):
    rclpy.init(args=args)
    node = SherpaTtsNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()
