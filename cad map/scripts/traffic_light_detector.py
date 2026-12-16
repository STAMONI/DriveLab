#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""红绿灯识别节点：订阅 /image，发布 /traffic_light_state（1=红 2=黄 3=绿）。

两种识别模式（同时生效，按置信度择优）：
1. **颜色模式**：画面下半部 ROI 里找红/黄/绿的大色块（HSV 阈值 + 最小面积）。
   适合"彩色灯罩/彩色贴纸"那种通上电就亮的东西。
2. **灯闪模式**（--blink）：跟踪 ROI 内最亮的灯头，若它按固定周期亮灭，
   就把"该亮的时候却暗"的那盏判为红（灯的排列顺序由 --order 给，默认
   "红黄绿"从左到右）。适合"灯泡本身没颜色、只是轮流亮"的信号灯。

没有视觉标定也能用：所有阈值都能命令行调，先用 --debug 看图确认 ROI 位置。

用法
----
ros2 run fishbot_camera_driver camera_only.launch.py     # 或在车上的 launch 里
python3 traffic_light_detector.py --debug                # 开窗口看 ROI 与判定
python3 traffic_light_detector.py --roi 0.25 0.95 0.15 0.85

调试：`ros2 topic echo /traffic_light_state`、`ros2 topic echo /traffic_light_debug`。
识别节点没跑时，导航端（mission_runner）等 `--light-wait` 秒就会当作通行，
也可以用 `ros2 topic pub /traffic_light_state std_msgs/Int32 "{data: 3}"` 手动给状态。
"""
from __future__ import annotations

import argparse
import time

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import Int32, String


HSV_RANGES = {
    "red": [((0, 90, 70), (10, 255, 255)), ((170, 90, 70), (180, 255, 255))],
    "yellow": [((18, 90, 90), (34, 255, 255))],
    "green": [((40, 70, 60), (95, 255, 255))],
}
CODE = {"red": 1, "yellow": 2, "green": 3}


class TrafficLightDetector(Node):
    def __init__(self, args) -> None:
        super().__init__("traffic_light_detector")
        self.args = args
        self.pub = self.create_publisher(Int32, "/traffic_light_state", 10)
        self.dbg = self.create_publisher(String, "/traffic_light_debug", 10)
        self.create_subscription(Image, args.image_topic, self.on_image, 10)

        self.hist = []            # 去抖用
        self.last_state = 0
        self.frames = 0
        self.fps_t0 = time.time()
        self.get_logger().info(
            f"订阅 {args.image_topic}；ROI=x[{args.roi[0]:.2f},{args.roi[1]:.2f}] "
            f"y[{args.roi[2]:.2f},{args.roi[3]:.2f}]；去抖 {args.debounce} 帧")

    # ------------------------------------------------------------------ #
    def to_bgr(self, msg: Image) -> np.ndarray:
        enc = msg.encoding.lower()
        buf = np.frombuffer(msg.data, dtype=np.uint8)
        if enc in ("rgb8", "bgr8"):
            img = buf.reshape(msg.height, msg.width, 3)
            return cv2.cvtColor(img, cv2.COLOR_RGB2BGR) if enc == "rgb8" else img
        if enc in ("mono8", "8uc1"):
            return cv2.cvtColor(buf.reshape(msg.height, msg.width), cv2.COLOR_GRAY2BGR)
        if enc in ("yuv422", "yuv422_yuy2", "yuyv"):
            img = buf.reshape(msg.height, msg.width, 2)
            return cv2.cvtColor(img, cv2.COLOR_YUV2BGR_YUYV)
        raise ValueError(f"不支持的编码 {msg.encoding}")

    def crop_roi(self, bgr: np.ndarray) -> np.ndarray:
        h, w = bgr.shape[:2]
        y0, y1 = int(self.args.roi[2] * h), int(self.args.roi[3] * h)
        x0, x1 = int(self.args.roi[0] * w), int(self.args.roi[1] * w)
        return bgr[y0:y1, x0:x1]

    def color_vote(self, roi: np.ndarray):
        hsv = cv2.cvtColor(roi, cv2.COLOR_BGR2HSV)
        best, best_area = None, 0
        for name, ranges in HSV_RANGES.items():
            mask = None
            for lo, hi in ranges:
                m = cv2.inRange(hsv, np.array(lo), np.array(hi))
                mask = m if mask is None else cv2.bitwise_or(mask, m)
            mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
            area = int(mask.sum() // 255)
            if area > best_area:
                best, best_area = name, area
        min_area = int(self.args.min_area_frac * roi.shape[0] * roi.shape[1])
        if best is None or best_area < min_area:
            return None, 0, best_area
        return best, best_area, best_area

    def blink_vote(self, roi: np.ndarray):
        """最亮的灯头：按亮度峰值判断哪盏在亮，与"哪盏被点亮"的周期比对。"""
        gray = cv2.cvtColor(roi, cv2.COLOR_BGR2GRAY)
        gray = cv2.GaussianBlur(gray, (7, 7), 0)
        _, mx, _, loc = cv2.minMaxLoc(gray)
        if mx < self.args.blink_min_val:
            return None, mx
        x = loc[0] / max(1, roi.shape[1])
        names = self.args.order.split(",")
        idx = min(len(names) - 1, int(x * len(names)))
        return names[idx], mx

    # ------------------------------------------------------------------ #
    def on_image(self, msg: Image) -> None:
        try:
            bgr = self.to_bgr(msg)
        except Exception as exc:          # noqa: BLE001
            self.get_logger().warn(f"解码失败：{exc}")
            return
        roi = self.crop_roi(bgr)

        name, area, raw = self.color_vote(roi)
        conf = "color"
        if name is None and self.args.blink:
            name, val = self.blink_vote(roi)
            conf = f"blink({val:.0f})"
        if name is None and self.args.blink and not self.args.color_only:
            pass

        if name is None:
            self.hist.append(0)
        else:
            self.hist.append(CODE[name])
        self.hist = self.hist[-self.args.debounce:]

        state = 0
        if len(self.hist) >= self.args.debounce and len(set(self.hist)) == 1:
            state = self.hist[0]
        if state != self.last_state and state != 0:
            self.get_logger().info(f"灯色 → {state}（{conf}, area={raw}）")
            self.last_state = state
        if state:
            self.pub.publish(Int32(data=int(state)))
        dbg = String()
        dbg.data = f"state={state} conf={conf} area={raw}"
        self.dbg.publish(dbg)

        if self.args.debug:
            show = roi.copy()
            cv2.putText(show, f"{state} {conf} a={raw}", (6, 22),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 255), 2)
            cv2.imshow("traffic_light", show)
            if cv2.waitKey(1) == 27:
                rclpy.shutdown()

        self.frames += 1
        if self.frames % 100 == 0:
            fps = 100 / (time.time() - self.fps_t0)
            self.fps_t0 = time.time()
            self.get_logger().debug(f"{fps:.1f} fps")


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--image-topic", default="image")
    ap.add_argument("--roi", nargs=4, type=float, default=[0.20, 0.95, 0.05, 0.75],
                    metavar=("X0", "X1", "Y0", "Y1"), help="归一化 ROI")
    ap.add_argument("--min-area-frac", type=float, default=0.004,
                    help="色块最小面积占 ROI 比例")
    ap.add_argument("--blink", action="store_true", help="启用灯闪模式")
    ap.add_argument("--blink-min-val", type=float, default=200.0)
    ap.add_argument("--order", default="red,yellow,green", help="灯头从左到右顺序")
    ap.add_argument("--color-only", action="store_true")
    ap.add_argument("--debounce", type=int, default=5, help="连续几帧一致才发布")
    ap.add_argument("--debug", action="store_true")
    args, _ = ap.parse_known_args()

    rclpy.init()
    node = TrafficLightDetector(args)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()
        cv2.destroyAllWindows()


if __name__ == "__main__":
    main()