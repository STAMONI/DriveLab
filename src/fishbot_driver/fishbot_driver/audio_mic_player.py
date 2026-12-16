import subprocess
from importlib import import_module
from typing import cast

import rclpy
from rclpy.node import Node


AudioFrame = import_module("fishbot_msgs.msg").AudioFrame


TOPIC_NAME = "audio/mic"
SAMPLE_RATE = 16000
CHANNELS = 1
ENCODING = "S16_LE"


class FishBotAudioMicPlayer(Node):
    def __init__(self):
        super().__init__("fishbot_audio_mic_player")

        self.declare_parameter("topic", TOPIC_NAME)
        self.declare_parameter("sample_rate", SAMPLE_RATE)
        self.declare_parameter("channels", CHANNELS)
        self.declare_parameter("encoding", ENCODING)

        self.topic = self._string_param("topic")
        self.sample_rate = self._int_param("sample_rate")
        self.channels = self._int_param("channels")
        self.encoding = self._string_param("encoding")
        self.format_warning_logged = False

        self.player = subprocess.Popen(
            [
                "aplay",
                "-q",
                "-c",
                str(self.channels),
                "-r",
                str(self.sample_rate),
                "-f",
                self.encoding,
            ],
            stdin=subprocess.PIPE,
            bufsize=0,
        )

        self.create_subscription(AudioFrame, self.topic, self.audio_callback, 20)
        self.get_logger().info(
            f"playing topic {self.topic} with {self.sample_rate}Hz/{self.channels}ch/{self.encoding}"
        )

    def _int_param(self, name: str) -> int:
        return int(cast(int, self.get_parameter(name).value))

    def _string_param(self, name: str) -> str:
        return str(cast(str, self.get_parameter(name).value))

    def audio_callback(self, msg):
        if not msg.data or self.player.stdin is None:
            return

        if (
            msg.sample_rate != self.sample_rate
            or msg.channels != self.channels
            or msg.encoding != self.encoding
        ):
            if not self.format_warning_logged:
                self.get_logger().warn(
                    "received audio format does not match player config; playback may be distorted"
                )
                self.format_warning_logged = True

        try:
            self.player.stdin.write(bytes(msg.data))
        except BrokenPipeError:
            self.get_logger().error("aplay pipe closed")

    def destroy_node(self):
        if self.player.stdin is not None:
            try:
                self.player.stdin.close()
            except OSError:
                pass

        try:
            self.player.terminate()
        except OSError:
            pass

        try:
            self.player.wait(timeout=1.0)
        except subprocess.TimeoutExpired:
            self.player.kill()

        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = FishBotAudioMicPlayer()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()
