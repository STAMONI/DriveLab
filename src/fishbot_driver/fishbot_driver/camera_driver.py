import threading
import time

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from sensor_msgs.msg import Image

import socket


PEER_IP = "192.168.4.1"
PEER_PORT = 8887
BUFFER_SIZE = 10 * 1024 * 1024
CHUNK_MAGIC = b"FBCH"
CHUNK_HEADER_SIZE = 16
CHUNK_TIMEOUT_SEC = 1.0
CHUNK_RECV_SIZE = 2048


class FishBotCameraDriver(Node):
    def __init__(self):
        super().__init__("fishbot_camera_driver")

        self.declare_parameter("peer_ip", PEER_IP)
        self.declare_parameter("peer_port", PEER_PORT)
        self.declare_parameter("buffer_size", BUFFER_SIZE)
        self.declare_parameter("frame_id", "camera_link")
        self.declare_parameter("image_topic", "image")

        self.peer_ip = str(self.get_parameter("peer_ip").value)
        self.peer_port = int(self.get_parameter("peer_port").value)
        self.buffer_size = int(self.get_parameter("buffer_size").value)
        self.frame_id = str(self.get_parameter("frame_id").value)
        image_topic = str(self.get_parameter("image_topic").value)

        self.cv_bridge = CvBridge()
        self.image_pub = self.create_publisher(Image, image_topic, 1)
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, self.buffer_size)
        self.sock.settimeout(0.5)
        self.running = True
        self.client_address = None
        self.publish_count = 0
        self.frames = {}

        self.create_timer(1.0, self.heart_beat)
        self.receive_thread = threading.Thread(target=self.receive_loop, daemon=True)
        self.receive_thread.start()

        self.get_logger().info(f"camera target: {self.peer_ip}:{self.peer_port}")

    def heart_beat(self):
        try:
            self.sock.sendto(b"camera heart beat", (self.peer_ip, self.peer_port))
        except OSError as exc:
            self.get_logger().info(f"camera heartbeat failed: {exc}")

    def receive_loop(self):
        while self.running:
            try:
                data, addr = self.sock.recvfrom(CHUNK_RECV_SIZE)
            except socket.timeout:
                continue
            except OSError:
                break

            if self.client_address != addr:
                self.client_address = addr
                self.get_logger().info(f"camera stream source: {self.client_address}")

            frame_bytes = self.parse_chunk(data)
            if frame_bytes is None:
                frame_bytes = self.parse_legacy_frame(data)
            if frame_bytes is None:
                continue

            self.publish_frame(frame_bytes)

    def parse_chunk(self, data):
        if len(data) < CHUNK_HEADER_SIZE or data[:4] != CHUNK_MAGIC:
            return None

        frame_id = int.from_bytes(data[4:6], "big")
        chunk_index = int.from_bytes(data[6:8], "big")
        chunk_count = int.from_bytes(data[8:10], "big")
        frame_size = int.from_bytes(data[10:14], "big")
        payload_size = int.from_bytes(data[14:16], "big")
        payload = data[CHUNK_HEADER_SIZE:]

        if chunk_count == 0 or chunk_index >= chunk_count:
            return None
        if payload_size != len(payload) or frame_size <= 0 or frame_size > self.buffer_size:
            return None

        now = time.monotonic()
        frame = self.frames.get(frame_id)
        if frame is None or frame["chunk_count"] != chunk_count or frame["frame_size"] != frame_size:
            frame = {
                "chunk_count": chunk_count,
                "frame_size": frame_size,
                "chunks": {},
                "updated_at": now,
            }
            self.frames[frame_id] = frame

        frame["chunks"][chunk_index] = payload
        frame["updated_at"] = now
        self.cleanup_chunks(now)

        if len(frame["chunks"]) != chunk_count:
            return None

        frame_bytes = b"".join(frame["chunks"][index] for index in range(chunk_count))
        del self.frames[frame_id]
        if len(frame_bytes) != frame_size:
            return None

        return frame_bytes

    def cleanup_chunks(self, now):
        expired_frame_ids = [
            frame_id
            for frame_id, frame in self.frames.items()
            if now - frame["updated_at"] > CHUNK_TIMEOUT_SEC
        ]
        for frame_id in expired_frame_ids:
            del self.frames[frame_id]

    def parse_legacy_frame(self, data):
        if data[:4] == CHUNK_MAGIC:
            return None

        start_index = data.find(b"\xff\xd8")
        end_index = data.find(b"\xff\xd9")
        if start_index == -1 or end_index == -1 or end_index <= start_index:
            return None

        frame_bytes = data[start_index : end_index + 2]
        if len(frame_bytes) < 5000:
            return None

        return frame_bytes

    def publish_frame(self, frame_bytes):
        start_index = frame_bytes.find(b"\xff\xd8")
        end_index = frame_bytes.find(b"\xff\xd9")
        if start_index == -1 or end_index == -1 or end_index <= start_index:
            return

        frame_bytes = frame_bytes[start_index : end_index + 2]
        if len(frame_bytes) < 5000:
            return

        np_arr = np.frombuffer(frame_bytes, np.uint8)
        frame = cv2.imdecode(np_arr, cv2.IMREAD_COLOR)
        if frame is None:
            return

        msg = self.cv_bridge.cv2_to_imgmsg(frame, "bgr8")
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.frame_id
        self.image_pub.publish(msg)
        self.publish_count += 1
        if self.publish_count >= 20:
            self.get_logger().info("camera frames publishing")
            self.publish_count = 0

    def destroy_node(self):
        self.running = False
        if hasattr(self, "sock"):
            self.sock.close()
        if hasattr(self, "receive_thread"):
            self.receive_thread.join(timeout=1.0)
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = FishBotCameraDriver()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()
