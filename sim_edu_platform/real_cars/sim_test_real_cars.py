#!/usr/bin/env python3
"""
实车位姿联调测试脚本（无需真实小车开机，模拟 ROS 车 & RC 车在逸夫楼 1× 场地巡航）

用法：
  python3 sim_test_real_cars.py                     # 默认运行 30 秒，按 Ctrl+C 随时停止
  python3 sim_test_real_cars.py --duration 0        # 持续运行直到 Ctrl+C
  python3 sim_test_real_cars.py --clear-on-exit     # 退出时清除测试车辆
"""

import argparse
import json
import math
import time
import urllib.request


# 逸夫楼 1x 场地坐标参考（7.0m x 4.0m）：
#   - RC 车外圈巡航（沿外环主干道）
RC_WAYPOINTS = [
    (0.55, 0.45),
    (6.45, 0.45),
    (6.45, 3.55),
    (0.55, 3.55),
]

#   - ROS 车中环巡航（经过中段路口与拱桥段）
ROS_WAYPOINTS = [
    (1.85, 0.95),
    (5.35, 0.95),
    (5.35, 2.35),
    (1.85, 2.35),
]


def sample_loop(waypoints, dist: float):
    segs = []
    total = 0.0
    n = len(waypoints)
    for i in range(n):
        x0, y0 = waypoints[i]
        x1, y1 = waypoints[(i + 1) % n]
        L = math.hypot(x1 - x0, y1 - y0)
        segs.append((x0, y0, x1, y1, L))
        total += L
    d = dist % total
    for x0, y0, x1, y1, L in segs:
        if d <= L:
            t = d / max(L, 1e-6)
            return x0 + (x1 - x0) * t, y0 + (y1 - y0) * t, math.atan2(y1 - y0, x1 - x0)
        d -= L
    x0, y0 = waypoints[0]
    return x0, y0, 0.0


def post_json(url: str, payload: dict):
    data = json.dumps(payload).encode("utf-8")
    req = urllib.request.Request(
        url, data=data, headers={"Content-Type": "application/json"}, method="POST"
    )
    with urllib.request.urlopen(req, timeout=0.6) as resp:
        return resp.read()


def main():
    parser = argparse.ArgumentParser(description="模拟 ROS车 & RC车 上报位姿到 DriveCore :8099")
    parser.add_argument("--server", default="http://127.0.0.1:8099", help="DriveCore 服务地址")
    parser.add_argument("--duration", type=float, default=30.0, help="持续秒数（0 表示无限）")
    parser.add_argument("--rate", type=float, default=10.0, help="上报频率 Hz")
    parser.add_argument("--clear-on-exit", action="store_true", help="退出时清空实车显示")
    args = parser.parse_args()

    pose_url = args.server.rstrip("/") + "/api/real_cars/pose"
    clear_url = args.server.rstrip("/") + "/api/real_cars/clear"

    t0 = time.time()
    dt = 1.0 / max(1.0, args.rate)
    v_ros = 0.42  # m/s (1x real speed)
    v_rc = 0.75   # m/s (1x real speed)

    print(f"[sim_test_real_cars] Sending ROS & RC poses at {args.rate:.0f} Hz -> {pose_url}")
    try:
        while True:
            elapsed = time.time() - t0
            if args.duration > 0 and elapsed >= args.duration:
                break

            rx, ry, ryaw = sample_loop(ROS_WAYPOINTS, elapsed * v_ros)
            cx, cy, cyaw = sample_loop(RC_WAYPOINTS, elapsed * v_rc)

            post_json(pose_url, {
                "id": "ros_car",
                "type": "ros",
                "name": "ROS车 (FishBot)",
                "x": round(rx, 3),
                "y": round(ry, 3),
                "yaw": round(ryaw, 4),
                "v": v_ros,
                "battery": 88.0,
                "frame": "arena_1x",
            })
            post_json(pose_url, {
                "id": "rc_car",
                "type": "rc",
                "name": "RC车 (C63A)",
                "x": round(cx, 3),
                "y": round(cy, 3),
                "yaw": round(cyaw, 4),
                "v": v_rc,
                "battery": 94.0,
                "frame": "arena_1x",
            })
            time.sleep(dt)
    except KeyboardInterrupt:
        pass
    finally:
        if args.clear_on_exit:
            try:
                post_json(clear_url, {})
                print("[sim_test_real_cars] Cleared test cars.")
            except Exception:
                pass
    print("[sim_test_real_cars] Done.")


if __name__ == "__main__":
    main()
