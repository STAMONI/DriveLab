#!/usr/bin/env python3
"""Live 5Hz Traffic Light Controller for Yifu Hall 15x Arena inside apollo-local.

Publishes standard Apollo TrafficLightDetection on /apollo/perception/traffic_light
AND writes /opt/carla_bridge/logs/traffic_lights.state.json so:
  1. DriveCore Planning genuinely obeys RED (stops before stop_line) & GREEN (goes)!
  2. The 2D web dashboard renders live pulsing Red/Yellow/Green traffic light bulbs!

Cycle (20s period):
  - Pair A (signal_11_1003, signal_51_1004):  GREEN 10s -> YELLOW 2s -> RED 8s
  - Pair B (signal_201_1001, signal_203_1002): RED 10s  -> GREEN 8s  -> YELLOW 2s
"""

import json
import os
import time
from cyber.python.cyber_py3 import cyber
from modules.common_msgs.perception_msgs import traffic_light_detection_pb2 as tl_pb2

TL_STATE_FILE = "/opt/carla_bridge/logs/traffic_lights.state.json"
SIGNALS = [
    {"id": "signal_71_1003",  "x": 6.00,  "y": 47.25, "group": "A"},  # 中间行第1路口（西外侧 T）
    {"id": "signal_201_1001", "x": 33.25, "y": 37.95, "group": "B"},  # 中间行第2路口（拱桥西侧十字）
    {"id": "signal_202_1004", "x": 64.75, "y": 37.95, "group": "A"},  # 中间行第3路口（拱桥东侧十字）
    {"id": "signal_203_1002", "x": 100.0, "y": 37.95, "group": "B"},  # 中间行第4路口（东外侧 T）
]


def phase_color(t, group):
    p = t % 20.0
    if group == "A":
        if p < 10.0:
            return tl_pb2.TrafficLight.GREEN, "GREEN"
        if p < 12.0:
            return tl_pb2.TrafficLight.YELLOW, "YELLOW"
        return tl_pb2.TrafficLight.RED, "RED"
    else:
        if p < 10.0:
            return tl_pb2.TrafficLight.RED, "RED"
        if p < 18.0:
            return tl_pb2.TrafficLight.GREEN, "GREEN"
        return tl_pb2.TrafficLight.YELLOW, "YELLOW"


def main():
    cyber.init("yifu_traffic_lights")
    node = cyber.Node("yifu_traffic_lights")
    writer = node.create_writer("/apollo/perception/traffic_light", tl_pb2.TrafficLightDetection, 10)
    seq = 0
    while not cyber.is_shutdown():
        now = time.time()
        msg = tl_pb2.TrafficLightDetection()
        msg.header.timestamp_sec = now
        msg.header.module_name = "yifu_traffic_lights"
        msg.header.sequence_num = seq
        seq += 1

        state_signals = []
        counts = {"red": 0, "green": 0, "yellow": 0, "black": 0, "lights": len(SIGNALS)}
        for s in SIGNALS:
            enum_c, str_c = phase_color(now, s["group"])
            tl = msg.traffic_light.add()
            tl.id = s["id"]
            tl.color = enum_c
            tl.confidence = 1.0
            counts[str_c.lower()] += 1
            state_signals.append({
                "id": s["id"],
                "color": str_c,
                "x": s["x"],
                "y": s["y"],
            })

        writer.write(msg)
        if seq % 5 == 1:
            payload = {
                "ts": now,
                "topic": "/apollo/perception/traffic_light",
                "counts": counts,
                "signals": state_signals,
            }
            tmp = TL_STATE_FILE + ".tmp"
            try:
                with open(tmp, "w", encoding="utf-8") as f:
                    json.dump(payload, f)
                os.replace(tmp, TL_STATE_FILE)
            except Exception:
                pass
        time.sleep(0.2)


if __name__ == "__main__":
    main()
