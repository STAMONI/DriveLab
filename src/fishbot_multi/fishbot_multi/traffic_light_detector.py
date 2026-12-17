"""红绿灯识别：/image -> /traffic_light（RED / GREEN / YELLOW / UNKNOWN）。

只用颜色 + 面积，不做模型：现场灯够大、颜色够正时延迟 < 0.3 s。
配合 safety_guard 使用：safety_guard 订阅 /traffic_light，RED 时强制零速。

判据：
  - 红色在 HSV 里跨 0°，要拼两段 [0,10] + [170,180]
  - 绿色取 [40,85]，黄色取 [15,35]（国标黄灯）
  - 取最大色块轮廓，面积 >= min_area_px 才算看见
  - 连续 stable_frames 帧一致才切换状态，避免闪烁
"""

import collections

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_msgs.msg import String

RED_LO1 = np.array([0, 120, 90], np.uint8)
RED_HI1 = np.array([10, 255, 255], np.uint8)
RED_LO2 = np.array([170, 120, 90], np.uint8)
RED_HI2 = np.array([180, 255, 255], np.uint8)
GREEN_LO = np.array([40, 100, 80], np.uint8)
GREEN_HI = np.array([85, 255, 255], np.uint8)
YELLOW_LO = np.array([15, 120, 120], np.uint8)
YELLOW_HI = np.array([35, 255, 255], np.uint8)


class TrafficLightDetector(Node):
    def __init__(self):
        super().__init__('traffic_light_detector')

        self.declare_parameter('image_topic', '/image')
        self.declare_parameter('light_topic', '/traffic_light')
        self.declare_parameter('min_area_px', 250)
        self.declare_parameter('stable_frames', 4)
        self.declare_parameter('publish_rate', 10.0)
        self.declare_parameter('debug_image', False)

        self.image_topic = str(self.get_parameter('image_topic').value)
        self.light_topic = str(self.get_parameter('light_topic').value)
        self.min_area = int(self.get_parameter('min_area_px').value)
        self.stable = int(self.get_parameter('stable_frames').value)
        self.rate = float(self.get_parameter('publish_rate').value)
        self.debug_image = bool(self.get_parameter('debug_image').value)

        if self.stable <= 0 or self.rate <= 0.0:
            raise ValueError('stable_frames / publish_rate 必须大于 0')

        self._history = collections.deque(maxlen=self.stable)
        self._state = 'UNKNOWN'

        self._pub = self.create_publisher(String, self.light_topic, 10)
        self._dbg_pub = None
        if self.debug_image:
            self._dbg_pub = self.create_publisher(Image, '/traffic_light_debug', 1)

        self.create_subscription(
            Image, self.image_topic, self._on_image, qos_profile_sensor_data)
        self.create_timer(1.0 / self.rate, self._publish_state)

        self.get_logger().info(
            f'traffic_light_detector: {self.image_topic} -> {self.light_topic}, '
            f'min_area={self.min_area}px, stable={self.stable}')

    # ------------------------------------------------------------------ 图像
    @staticmethod
    def _to_bgr(msg: Image):
        buf = np.frombuffer(msg.data, np.uint8)
        if msg.encoding in ('bgr8', 'rgb8'):
            img = buf.reshape((msg.height, msg.step))[:, :msg.width * 3]
            img = img.reshape((msg.height, msg.width, 3))
            if msg.encoding == 'rgb8':
                img = cv2.cvtColor(img, cv2.COLOR_RGB2BGR)
            return img
        if msg.encoding in ('mono8', '8UC1'):
            img = buf.reshape((msg.height, msg.step))[:, :msg.width]
            return cv2.cvtColor(img, cv2.COLOR_GRAY2BGR)
        return None

    def _on_image(self, msg: Image):
        img = self._to_bgr(msg)
        if img is None:
            return
        hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)

        red = cv2.bitwise_or(
            cv2.inRange(hsv, RED_LO1, RED_HI1),
            cv2.inRange(hsv, RED_LO2, RED_HI2))
        green = cv2.inRange(hsv, GREEN_LO, GREEN_HI)
        yellow = cv2.inRange(hsv, YELLOW_LO, YELLOW_HI)

        raw = 'UNKNOWN'
        best_area = 0
        for name, mask in (('RED', red), ('GREEN', green), ('YELLOW', yellow)):
            cnts, _ = cv2.findContours(
                mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
            if not cnts:
                continue
            area = max(cv2.contourArea(c) for c in cnts)
            if area >= self.min_area and area > best_area:
                best_area = area
                raw = name

        self._history.append(raw)
        if len(self._history) == self._history.maxlen:
            most, count = collections.Counter(self._history).most_common(1)[0]
            if count >= self.stable:
                new_state = most
                if new_state != self._state:
                    self.get_logger().info(
                        f'traffic light: {self._state} -> {new_state} '
                        f'(area={best_area:.0f})')
                    self._state = new_state

        if self._dbg_pub is not None:
            dbg = img.copy()
            mask = cv2.bitwise_or(cv2.bitwise_or(red, green), yellow)
            dbg[mask > 0] = (0, 0, 255)
            out = Image()
            out.header = msg.header
            out.height, out.width = dbg.shape[:2]
            out.encoding = 'bgr8'
            out.step = dbg.shape[1] * 3
            out.data = dbg.tobytes()
            self._dbg_pub.publish(out)

    def _publish_state(self):
        self._pub.publish(String(data=self._state))


def main(args=None):
    rclpy.init(args=args)
    node = TrafficLightDetector()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()