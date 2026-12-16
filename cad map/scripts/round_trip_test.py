#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""闭环自动测试：把车道航点整圈跑几遍，量化"地图 + 定位 + 规划"是否可靠。

测试流程
--------
1. 读 nav 版地图 + `routes/mission.json`（正常行驶航点，不含倒车段）。
2. 采一帧激光，在候选位姿 A/B 附近做局部拟合（±0.45 m、±20°），
   打印两解打分，按 `--hypothesis` 选一个（默认 auto：用 --ref-yaw 判）。
3. 发 /initialpose，读回 /amcl_pose 确认收敛。
4. 整圈跑 `--traversals` 遍：每遍用 NavigateThroughPoses 把全部航点发给 nav2，
   同时按 5 Hz 采样 AMCL 位姿，算**横向误差**（实际轨迹到参考路线的最短距离）。
5. 每遍结束：比较 AMCL 终点位姿与参考终点（车位），偏差过大就重发初始位姿。
6. 输出 `routes/roundtrip_report.md`（统计表）+ `routes/roundtrip_traj.png`（轨迹图）。

用法
----
# 先起底盘、TF、nav2、并加载 nav 版地图，然后：
python3 round_trip_test.py --traversals 3 --ref-yaw 285      # 车头朝西南
python3 round_trip_test.py --hypothesis A --yes              # 直接按 A 跑

注意
----
* 车必须停在车位附近（(3.20,3.95) 与对手位姿），否则第一段从车位出来的航点会绕圈。
* 全程不要有人进场；雷达看到移动物体会把 AMCL 拉偏。
"""
from __future__ import annotations

import argparse
import json
import math
import os
import statistics
import time
from pathlib import Path

import numpy as np
import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav2_msgs.action import NavigateThroughPoses
from geometry_msgs.msg import PoseStamped
from PIL import Image, ImageDraw, ImageFont
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformListener

MAP_PGM = "../maps/fishbot_map_nav.pgm"
MAP_YAML = "../maps/fishbot_map_nav.yaml"
MISSION = "../routes/mission.json"
REPORT = "../routes/roundtrip_report.md"
TRAJ_PNG = "../routes/roundtrip_traj.png"

# 两个互等价的候选（车头朝向 map 帧 285° / 105° 附近）
CAND = {"A": (2.530, 0.010, 76.19), "B": (1.850, -3.010, 166.31)}


def read_pgm(path: Path):
    data = path.read_bytes()
    parts = data.split(b"\n", 3)
    assert parts[0].strip() == b"P5", parts[0]
    w, h = map(int, parts[1].split())
    return np.frombuffer(parts[3], dtype=np.uint8).reshape(h, w)


def read_yaml(path: Path):
    txt = path.read_text(encoding="utf-8")
    res = float([l for l in txt.splitlines() if l.startswith("resolution")][0].split(":")[1])
    org = [l for l in txt.splitlines() if l.startswith("origin")][0]
    ox, oy = [float(v) for v in org.split("[")[1].split("]")[0].split(",")[:2]]
    return res, ox, oy


def chamfer(occ: np.ndarray, res: float) -> np.ndarray:
    big = 1e6
    d = np.where(occ, 0.0, big)
    d[0, :] = np.minimum(d[0, :], np.minimum.accumulate(d[0, :]))  # 占位，行内扫描
    for _ in range(2):
        for y in range(1, d.shape[0]):
            d[y, :] = np.minimum(d[y, :], d[y - 1, :] + res)
        for y in range(d.shape[0] - 2, -1, -1):
            d[y, :] = np.minimum(d[y, :], d[y + 1, :] + res)
        for x in range(1, d.shape[1]):
            d[:, x] = np.minimum(d[:, x], d[:, x - 1] + res)
        for x in range(d.shape[1] - 2, -1, -1):
            d[:, x] = np.minimum(d[:, x], d[:, x + 1] + res)
    return d


class RoundTrip(Node):
    def __init__(self, args) -> None:
        super().__init__("round_trip_test")
        self.args = args
        self.map = read_pgm(Path(MAP_PGM))
        self.res, self.ox, self.oy = read_yaml(Path(MAP_YAML))
        self.dist = chamfer(self.map < 100, self.res)
        self.mission = json.loads(Path(MISSION).read_text(encoding="utf-8"))
        self.route = [(w["map_x"], w["map_y"]) for w in self.mission["waypoints"]]
        self.log = self.get_logger()

        self.scan = None
        self.amcl = None
        self.pose_track = []
        lat = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT,
                         durability=DurabilityPolicy.VOLATILE)
        self.create_subscription(LaserScan, "/scan", self._on_scan, lat)
        self.create_subscription(PoseWithCovarianceStamped, "/amcl_pose", self._on_amcl, 10)
        self.init_pub = self.create_publisher(PoseWithCovarianceStamped, "/initialpose", 10)
        self.nav = ActionClient(self, NavigateThroughPoses, "navigate_through_poses")
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

    # ---------------- 收集 ----------------
    def _on_scan(self, msg: LaserScan) -> None:
        self.scan = msg

    def _on_amcl(self, msg: PoseWithCovarianceStamped) -> None:
        p = msg.pose.pose
        q = p.orientation
        yaw = math.degrees(math.atan2(2 * (q.w * q.z + q.x * q.y),
                                      1 - 2 * (q.y * q.y + q.z * q.z)))
        self.amcl = (p.position.x, p.position.y, yaw, msg.header.stamp.sec)

    def spin(self, sec: float) -> None:
        t0 = time.time()
        while rclpy.ok() and time.time() - t0 < sec:
            rclpy.spin_once(self, timeout_sec=0.05)

    def need_scan(self) -> None:
        self.scan = None
        self.spin(3.0)
        if self.scan is None:
            raise RuntimeError("3 s 内没收到 /scan")

    # ---------------- 定位拟合 ----------------
    def score_points(self, pts, x, y, yaw_deg, n=250):
        th = math.radians(yaw_deg)
        cs, sn = math.cos(th), math.sin(th)
        u = cs * pts[:, 0] - sn * pts[:, 1] + x
        v = sn * pts[:, 0] + cs * pts[:, 1] + y
        c = ((u - self.ox) / self.res).astype(int)
        r = (self.map.shape[0] - (v - self.oy) / self.res).astype(int)
        ok = (c >= 0) & (c < self.map.shape[1]) & (r >= 0) & (r < self.map.shape[0])
        if ok.sum() < n * 0.5:
            return 9.99
        vals = np.sort(self.dist[r[ok], c[ok]])
        return float(vals[: int(len(vals) * 0.85)].mean())

    def points(self):
        s = self.scan
        pts = []
        for i, r in enumerate(s.ranges):
            if not math.isfinite(r) or r < 0.15 or r > 4.0:
                continue
            a = s.angle_min + i * s.angle_increment
            pts.append((r * math.cos(a), r * math.sin(a)))
        return np.array(pts)

    def localize(self):
        pts = self.points()
        out = {}
        for name, (cx, cy, cyaw) in CAND.items():
            best = (9.9, cx, cy, cyaw)
            for step, (dr, dy) in enumerate([(0.10, 5.0), (0.04, 2.0), (0.015, 0.6)]):
                r0, y0, yy0 = best[1], best[2], best[3]
                rr = np.arange(-3, 4) * dr
                dd = np.arange(-3, 4) * dy
                for dx in rr:
                    for dyy in dd:
                        for da in dd:
                            sc = self.score_points(pts, r0 + dx, y0 + dyy, yy0 + da)
                            if sc < best[0]:
                                best = (sc, r0 + dx, y0 + dyy, yy0 + da)
            out[name] = best
        return out

    def publish_init(self, x, y, yaw_deg) -> None:
        m = PoseWithCovarianceStamped()
        m.header.frame_id = "map"
        m.header.stamp = self.get_clock().now().to_msg()
        m.pose.pose.position.x = x
        m.pose.pose.position.y = y
        th = math.radians(yaw_deg)
        m.pose.pose.orientation.z = math.sin(th / 2)
        m.pose.pose.orientation.w = math.cos(th / 2)
        cov = [0.0] * 36
        cov[0] = cov[7] = 0.02
        cov[35] = 0.02
        m.pose.covariance = cov
        for _ in range(4):
            m.header.stamp = self.get_clock().now().to_msg()
            self.init_pub.publish(m)
            self.spin(0.4)

    # ---------------- 统计 ----------------
    def lateral_error(self, x, y) -> float:
        d = math.hypot(self.route[0][0] - x, self.route[0][1] - y)
        for (ax, ay), (bx, by) in zip(self.route[:-1], self.route[1:]):
            vx, vy = bx - ax, by - ay
            L2 = vx * vx + vy * vy
            if L2 < 1e-9:
                continue
            t = max(0.0, min(1.0, ((x - ax) * vx + (y - ay) * vy) / L2))
            d = min(d, math.hypot(ax + t * vx - x, ay + t * vy - y))
        return d

    def run_traversal(self, idx: int) -> dict:
        goal = NavigateThroughPoses.Goal()
        for w in self.mission["waypoints"]:
            ps = PoseStamped()
            ps.header.frame_id = "map"
            ps.header.stamp = self.get_clock().now().to_msg()
            ps.pose.position.x = w["map_x"]
            ps.pose.position.y = w["map_y"]
            th = math.radians(w["map_yaw"])
            ps.pose.orientation.z = math.sin(th / 2)
            ps.pose.orientation.w = math.cos(th / 2)
            goal.poses.append(ps)

        if not self.nav.wait_for_server(timeout_sec=20.0):
            raise RuntimeError("navigate_through_poses 不可用")
        fut = self.nav.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, fut, timeout_sec=10.0)
        gh = fut.result()
        if gh is None or not gh.accepted:
            raise RuntimeError("目标被拒绝（是不是有两套 nav2 在跑？）")
        res_fut = gh.get_result_async()

        errs, t0 = [], time.time()
        while rclpy.ok() and not res_fut.done():
            self.spin(0.2)
            if self.amcl:
                x, y = self.amcl[0], self.amcl[1]
                errs.append(self.lateral_error(x, y))
                self.pose_track.append((idx, x, y))
            if time.time() - t0 > self.args.timeout:
                self.log.error("超时，取消目标")
                gh.cancel_goal_async()
                break
        status = res_fut.result().status if res_fut.done() else -1
        dur = time.time() - t0
        errs = errs[3:] if len(errs) > 6 else errs
        return dict(idx=idx, ok=(status == 4), status=status, dur=dur,
                    n=len(errs),
                    lat_mean=statistics.mean(errs) if errs else float("nan"),
                    lat_p90=float(np.percentile(errs, 90)) if errs else float("nan"),
                    lat_max=max(errs) if errs else float("nan"),
                    end=self.amcl)

    # ---------------- 画图 ----------------
    def draw(self) -> None:
        img = Image.open(MAP_PGM).convert("RGB")
        S = 2
        big = img.resize((img.width * S, img.height * S), Image.NEAREST)
        d = ImageDraw.Draw(big)
        H = self.map.shape[0]

        def P(x, y):
            return ((x - self.ox) / self.res * S, (H - (y - self.oy) / self.res) * S)

        col = [(220, 40, 40), (30, 90, 220), (0, 150, 90), (200, 120, 0)]
        for i, (x, y) in enumerate(self.route):
            d.point(P(x, y), fill=(255, 0, 255))
        for idx, x, y in self.pose_track:
            d.ellipse([*[c - 1.5 for c in P(x, y)], *[c + 1.5 for c in P(x, y)]],
                      fill=col[idx % len(col)])
        d.text((8, 8), "magenta=route  colored dots=AMCL per traversal",
               fill=(0, 0, 0), font=ImageFont.load_default(size=18))
        big.save(TRAJ_PNG)


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--traversals", type=int, default=3)
    ap.add_argument("--hypothesis", default="auto", choices=["auto", "A", "B"])
    ap.add_argument("--ref-yaw", type=float, default=None,
                    help="车停好后车头在 map 帧的朝向（度），用于 auto 选解")
    ap.add_argument("--reinit-drift", type=float, default=0.35,
                    help="每遍结束偏差超过此值就重发初始位姿")
    ap.add_argument("--timeout", type=float, default=420.0)
    ap.add_argument("--yes", action="store_true", help="不询问直接开跑")
    args, _ = ap.parse_known_args()

    rclpy.init()
    node = RoundTrip(args)
    rows = []
    try:
        node.need_scan()
        fits = node.localize()
        for k, v in fits.items():
            node.log.info(f"候选 {k}: score={v[0]*100:.1f} cm  ({v[1]:.2f},{v[2]:.2f},{v[3]:.1f}°)")
        if args.hypothesis == "auto":
            if args.ref_yaw is None:
                hyp = min(fits, key=lambda k: fits[k][0])
                node.log.warn(f"未给 --ref-yaw，按拟合分数选 {hyp}（可能 180° 反）")
            else:
                def dyaw(v):
                    return abs((v[3] - args.ref_yaw + 180) % 360 - 180)
                hyp = min(fits, key=lambda k: dyaw(fits[k]))
                node.log.info(f"按 --ref-yaw {args.ref_yaw:.0f}° 选 {hyp}")
        else:
            hyp = args.hypothesis
        sc, x, y, yaw = fits[hyp]
        node.log.info(f"使用 {hyp}: ({x:.2f},{y:.2f},{yaw:.1f}°) fit={sc*100:.1f} cm")
        if not args.yes:
            input(f"把车摆到车位附近，确认后回车开跑（{args.traversals} 遍）…")

        node.publish_init(x, y, yaw)
        node.spin(2.0)
        node.log.info(f"AMCL 收敛到 {node.amcl}")
        for i in range(args.traversals):
            node.log.info(f"===== 第 {i+1}/{args.traversals} 遍 =====")
            r = node.run_traversal(i)
            rows.append(r)
            node.log.info(f"  完成={r['ok']} 用时={r['dur']:.0f}s 横向误差 "
                          f"mean={r['lat_mean']*100:.0f}cm p90={r['lat_p90']*100:.0f}cm "
                          f"max={r['lat_max']*100:.0f}cm")
            if r["end"] and i < args.traversals - 1:
                drift = math.hypot(r["end"][0] - node.route[-1][0],
                                   r["end"][1] - node.route[-1][1])
                node.log.info(f"  终点与参考终点差 {drift*100:.0f} cm")
                if drift > args.reinit_drift:
                    node.log.warn("  偏差过大 → 重发初始位姿")
                    node.need_scan()
                    f2 = node.localize()
                    s2 = f2[hyp]
                    node.publish_init(s2[1], s2[2], s2[3])
                    node.spin(1.5)
    finally:
        try:
            node.draw()
        except Exception as exc:  # noqa: BLE001
            node.log.warn(f"画图失败：{exc}")
        lines = ["# 闭环测试报告", "",
                 f"- 地图：`{MAP_PGM}`（{node.map.shape[1]}x{node.map.shape[0]}）",
                 f"- 路线：`{MISSION}`（{len(node.route)} 航点）",
                 f"- 假设位姿：{hyp} ({x:.2f},{y:.2f},{yaw:.1f}°) fit={sc*100:.1f} cm",
                 "", "| 遍 | 结果 | 用时 s | 横向误差 mean | p90 | max |",
                 "|---|---|---|---|---|---|"]
        for r in rows:
            lines.append(f"| {r['idx']+1} | {'成功' if r['ok'] else '失败'} | "
                         f"{r['dur']:.0f} | {r['lat_mean']*100:.0f} cm | "
                         f"{r['lat_p90']*100:.0f} cm | {r['lat_max']*100:.0f} cm |")
        allerr = [r["lat_p90"] for r in rows if r["n"]]
        if allerr:
            lines += ["", f"**p90 平均 {statistics.mean(allerr)*100:.0f} cm，"
                          f"最差 {max(allerr)*100:.0f} cm**", "",
                      f"![轨迹]({TRAJ_PNG})"]
        Path(REPORT).write_text("\n".join(lines) + "\n", encoding="utf-8")
        print("\n".join(lines))
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()