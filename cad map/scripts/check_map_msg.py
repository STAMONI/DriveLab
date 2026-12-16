#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""订阅一次 /map（OccupancyGrid），打印宽高、分辨率、原点、frame_id 与占比统计。

用于核对 nav2_map_server 是否把 PGM+YAML 正确加载成 ROS 栅格地图。

用法：
  source /opt/ros/humble/setup.bash
  /usr/bin/python3 scripts/check_map_msg.py   # 默认话题 /map，超时 15 s
  /usr/bin/python3 scripts/check_map_msg.py --topic /map --timeout 20
退出码 0 表示收到地图，1 表示超时/未收到。

说明：若 PATH 里的 python3 不是装 ROS 的那个（例如 miniconda），本脚本会自动
切到 /usr/bin/python3 重新执行（仅当那里有 rclpy 时才切）。
"""
from __future__ import annotations

import argparse
import os
import sys

try:
    import rclpy
except ImportError:  # 非 ROS 解释器（如 miniconda）：自动切到系统 python3
    _alt = "/usr/bin/python3"
    if os.path.exists(_alt) and os.path.realpath(sys.executable) != os.path.realpath(_alt):
        os.execv(_alt, [_alt, os.path.abspath(__file__)] + sys.argv[1:])
    sys.exit("缺少 rclpy：请先 source /opt/ros/humble/setup.bash，并用 /usr/bin/python3 运行")

from collections import Counter

from nav_msgs.msg import OccupancyGrid
from rclpy.node import Node
from rclpy.qos import (DurabilityPolicy, HistoryPolicy, QoSProfile,
                       ReliabilityPolicy)


class MapCheck(Node):
    def __init__(self, topic: str) -> None:
        super().__init__("lane_map_check")
        qos = QoSProfile(
            depth=1,
            history=HistoryPolicy.KEEP_LAST,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,  # map_server 为 latched
        )
        self.msg: OccupancyGrid | None = None
        self.create_subscription(OccupancyGrid, topic, self._cb, qos)

    def _cb(self, msg: OccupancyGrid) -> None:
        self.msg = msg


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--topic", default="/map")
    ap.add_argument("--timeout", type=float, default=15.0)
    args = ap.parse_args()

    rclpy.init()
    node = MapCheck(args.topic)
    try:
        deadline = node.get_clock().now().nanoseconds / 1e9 + args.timeout
        while rclpy.ok() and node.msg is None:
            rclpy.spin_once(node, timeout_sec=0.2)
            now = node.get_clock().now().nanoseconds / 1e9
            if now > deadline:
                break
        msg = node.msg
        if msg is None:
            print(f"[FAIL] {args.timeout:.0f}s 内未在 {args.topic} 收到地图消息")
            return 1
        info = msg.info
        data = list(msg.data)
        hist = Counter(data)
        total = len(data)
        print(f"[OK] frame_id={msg.header.frame_id!r}  "
              f"size={info.width} x {info.height} px  "
              f"resolution={info.resolution:.4f} m/px")
        print(f"     origin=({info.origin.position.x:.4f}, "
              f"{info.origin.position.y:.4f})  "
              f"yaw={info.origin.orientation.z:.4f}")
        print(f"     extent={info.width * info.resolution:.2f} m x "
              f"{info.height * info.resolution:.2f} m")
        for value in (-1, 0, 100):
            n = hist.get(value, 0)
            print(f"     {'unknown' if value == -1 else ('free' if value == 0 else 'occupied')}"
                  f"({value:>3}) = {n:>7d} px ({100.0 * n / total:5.2f}%)")
        extra = {k: v for k, v in hist.items() if k not in (-1, 0, 100)}
        if extra:
            print(f"     other values: {dict(sorted(extra.items()))}")
        return 0
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    sys.exit(main())