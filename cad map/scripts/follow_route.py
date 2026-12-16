#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""按 lane_route.json 沿车道跑航点（Nav2）。

两种模式
--------
through : 一次性发 NavigateThroughPoses，规划器串成一条路径连续跑（默认，平滑）
each    : 用 FollowWaypoints 逐个点跑，每个点会停一下（稳，但一顿一顿）

用法
----
python3 follow_route.py                          # 跑一圈
python3 follow_route.py --loop 3                  # 跑 3 圈
python3 follow_route.py --start 12                # 从第 12 个点开始
python3 follow_route.py --mode each               # 逐点模式
python3 follow_route.py --dry-run                 # 只打印，不发目标
"""
from __future__ import annotations

import argparse
import json
import math
import sys
import time
from pathlib import Path

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from nav2_msgs.action import NavigateThroughPoses, FollowWaypoints
from geometry_msgs.msg import PoseStamped


def yaw_to_quat(yaw: float) -> tuple[float, float]:
    return math.sin(yaw / 2.0), math.cos(yaw / 2.0)


class Router(Node):
    def __init__(self) -> None:
        super().__init__("lane_route_runner")
        self.through = ActionClient(self, NavigateThroughPoses, "navigate_through_poses")
        self.each = ActionClient(self, FollowWaypoints, "follow_waypoints")

    def pose(self, wp: dict) -> PoseStamped:
        p = PoseStamped()
        p.header.frame_id = "map"
        p.header.stamp = self.get_clock().now().to_msg()
        p.pose.position.x = float(wp["x"])
        p.pose.position.y = float(wp["y"])
        qz, qw = yaw_to_quat(float(wp["yaw"]))
        p.pose.orientation.z = qz
        p.pose.orientation.w = qw
        return p

    def run_through(self, wps: list[dict], timeout_s: float = 30.0) -> bool:
        if not self.through.wait_for_server(timeout_sec=timeout_s):
            self.get_logger().error("没有 /navigate_through_poses 服务（nav2 起了吗？）")
            return False
        goal = NavigateThroughPoses.Goal()
        goal.poses = [self.pose(w) for w in wps]
        self.get_logger().info(f"发送 NavigateThroughPoses: {len(goal.poses)} 个航点")
        fut = self.through.send_goal_async(goal, feedback_callback=self._fb)
        rclpy.spin_until_future_complete(self, fut)
        gh = fut.result()
        if gh is None or not gh.accepted:
            self.get_logger().error("目标被拒绝")
            return False
        res_fut = gh.get_result_async()
        rclpy.spin_until_future_complete(self, res_fut)
        status = res_fut.result().status
        self.get_logger().info(f"结果 status={status} (4=SUCCEEDED)")
        return status == 4

    def _fb(self, msg) -> None:
        fb = msg.feedback
        try:
            print(f"\r  剩余 {fb.distance_remaining:.2f} m  已走 {fb.number_of_poses_remaining} 点",
                  end="", flush=True)
        except Exception:
            pass

    def run_each(self, wps: list[dict], timeout_s: float = 30.0) -> bool:
        if not self.each.wait_for_server(timeout_sec=timeout_s):
            self.get_logger().error("没有 /follow_waypoints 服务")
            return False
        goal = FollowWaypoints.Goal()
        goal.poses = [self.pose(w) for w in wps]
        self.get_logger().info(f"发送 FollowWaypoints: {len(goal.poses)} 个航点")
        fut = self.each.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, fut)
        gh = fut.result()
        if gh is None or not gh.accepted:
            self.get_logger().error("目标被拒绝")
            return False
        res_fut = gh.get_result_async()
        rclpy.spin_until_future_complete(self, res_fut)
        res = res_fut.result().result
        missed = list(res.missed_waypoints)
        status = res_fut.result().status
        self.get_logger().info(f"结果 status={status}, 未到达点 {missed}")
        return status == 4 and not missed


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--json", default=str(Path(__file__).resolve().parent.parent /
                                          "routes" / "lane_route.json"))
    ap.add_argument("--loop", type=int, default=1)
    ap.add_argument("--start", type=int, default=0)
    ap.add_argument("--mode", choices=["through", "each"], default="through")
    ap.add_argument("--dry-run", action="store_true")
    args = ap.parse_args()

    data = json.loads(Path(args.json).read_text(encoding="utf-8"))
    wps = data["waypoints"][:-1] if data["waypoints"] else []
    if not wps:
        sys.exit("空路线")
    wps = wps[args.start:] + wps[: args.start]
    print(f"路线 {len(wps)} 点, 圈长 {data.get('lap_length_m')} m, 模式 {args.mode}, {args.loop} 圈")
    if args.dry_run:
        for i, w in enumerate(wps[:5]):
            print(f"  [{i}] x={w['x']:.3f} y={w['y']:.3f} yaw={math.degrees(w['yaw']):.1f}")
        print("  ...")
        return

    rclpy.init()
    node = Router()
    ok = True
    try:
        for k in range(args.loop):
            if not ok:
                break
            print(f"\n=== 第 {k+1}/{args.loop} 圈 ===")
            ok = node.run_through(wps) if args.mode == "through" else node.run_each(wps)
    finally:
        node.destroy_node()
        rclpy.shutdown()
    print("\n全部完成" if ok else "\n有航点失败")


if __name__ == "__main__":
    main()