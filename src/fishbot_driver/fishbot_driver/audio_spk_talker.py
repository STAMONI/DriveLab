import subprocess
import threading
from importlib import import_module
from typing import cast

import rclpy
from rclpy.node import Node


AudioFrame = import_module("fishbot_msgs.msg").AudioFrame


TOPIC_NAME = "audio/spk"
SAMPLE_RATE = 16000
CHANNELS = 1
ENCODING = "S16_LE"
CHUNK_SIZE = 1024


class FishBotAudioSpkTalker(Node):
    def __init__(self):
        super().__init__("fishbot_audio_spk_talker")

        self.declare_parameter("topic", TOPIC_NAME)
        self.declare_parameter("sample_rate", SAMPLE_RATE)
        self.declare_parameter("channels", CHANNELS)
        self.declare_parameter("encoding", ENCODING)
        self.declare_parameter("chunk_size", CHUNK_SIZE)

        self.topic = self._string_param("topic")
        self.sample_rate = self._int_param("sample_rate")
        self.channels = self._int_param("channels")
        self.encoding = self._string_param("encoding")
        self.chunk_size = self._int_param("chunk_size")

        self.pub = self.create_publisher(AudioFrame, self.topic, 20)
        self.stop_event = threading.Event()
        self.thread = threading.Thread(target=self.record_loop, daemon=True)

        self.recorder = subprocess.Popen(
            [
                "arecord",
                "-q",
                "-c",
                str(self.channels),
                "-r",
                str(self.sample_rate),
                "-f",
                self.encoding,
                "-t",
                "raw",
            ],
            stdout=subprocess.PIPE,
            bufsize=0,
        )

        self.thread.start()
        self.get_logger().info(
            f"publishing microphone to {self.topic} with {self.sample_rate}Hz/{self.channels}ch/{self.encoding}"
        )

    def _int_param(self, name: str) -> int:
        return int(cast(int, self.get_parameter(name).value))

    def _string_param(self, name: str) -> str:
        return str(cast(str, self.get_parameter(name).value))

    def record_loop(self):
        if self.recorder.stdout is None:
            return

        while not self.stop_event.is_set():
            data = self.recorder.stdout.read(self.chunk_size)
            if not data:
                break

            msg = AudioFrame()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.header.frame_id = "audio_spk"
            msg.sample_rate = self.sample_rate
            msg.channels = self.channels
            msg.encoding = self.encoding
            msg.is_microphone = False
            msg.data = list(data)
            self.pub.publish(msg)

    def destroy_node(self):
        self.stop_event.set()

        if self.recorder.stdout is not None:
            try:
                self.recorder.stdout.close()
            except OSError:
                pass

        try:
            self.recorder.terminate()
        except OSError:
            pass

        try:
            self.recorder.wait(timeout=1.0)
        except subprocess.TimeoutExpired:
            self.recorder.kill()

        self.thread.join(timeout=1.0)
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = FishBotAudioSpkTalker()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()
