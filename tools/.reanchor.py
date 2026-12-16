#!/usr/bin/env python3
"""定期用激光在 AMCL 当前位姿附近做局部重定位，并补发 /initialpose。

用途：跑航点时 AMCL 会慢慢漂（实测 5 个目标漂 37 cm），每 N 秒用一帧扫描
在当前位置 ±0.5 m / ±12° 内重新对齐地图，再把结果以很小的协方差补发一次，
把滤波器的方差拉回正常水平，避免漂移越滚越大。

只做局部搜索，所以不会跳到 180° 镜像解上去。
"""
import argparse
import math
import time

import numpy as np
import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
from geometry_msgs.msg import TransformStamped
from PIL import Image
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from sensor_msgs.msg import LaserScan

LASER_OFFSET = (0.1, 0.0)      # base_link -> laser_link 平移
LASER_YAW = math.radians(158.0)  # base_link -> laser_link yaw
# 场地（挡板中心线）参数，用来丢掉穿过挡板缝隙打到场外的点
ARENA_C = (3.553, -0.771)
ARENA_ROT = math.radians(12.40)
ARENA_HALF = (3.683, 2.163)
ARENA_MARGIN = 0.40
INF = 1e6


def read_pgm(path):
    with open(path, 'rb') as f:
        assert f.readline().strip() == b'P5'
        line = f.readline()
        while line.startswith(b'#'):
            line = f.readline()
        w, h = map(int, line.split())
        f.readline()
        return np.frombuffer(f.read(w * h), dtype=np.uint8).reshape(h, w)


def chamfer(occ):
    d = np.where(occ, 0.0, INF)
    h, w = d.shape
    for r in range(h):
        row = d[r]
        if r:
            up = d[r - 1]
            np.minimum(row, up + 1.0, out=row)
            np.minimum(row[1:], up[:-1] + 1.41421356, out=row[1:])
            np.minimum(row[:-1], up[1:] + 1.41421356, out=row[:-1])
        np.minimum(row[1:], row[:-1] + 1.0, out=row[1:])
    for r in range(h - 1, -1, -1):
        row = d[r]
        if r < h - 1:
            dn = d[r + 1]
            np.minimum(row, dn + 1.0, out=row)
            np.minimum(row[1:], dn[:-1] + 1.41421356, out=row[1:])
            np.minimum(row[:-1], dn[1:] + 1.41421356, out=row[:-1])
        np.minimum(row[:-1], row[1:] + 1.0, out=row[:-1])
    return d


class Reanchor(Node):
    def __init__(self, args):
        super().__init__('reanchor')
        self.args = args
        self.map = read_pgm(args.map)
        self.H, self.W = self.map.shape
        self.dist = chamfer(self.map < 100)
        self.scan = None
        self.pose = None   # (x, y, yaw) of base_link in map
        self.pub = self.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(LaserScan, '/scan', self.on_scan, 10)
        self.create_subscription(PoseWithCovarianceStamped, '/amcl_pose', self.on_pose, qos)
        self.create_timer(args.period, self.tick)
        self.n = 0

    def on_scan(self, m):
        r = np.asarray(m.ranges, dtype=np.float64)
        a = m.angle_min + np.arange(len(r)) * m.angle_increment
        ok = (r > 0.15) & (r < min(m.range_max, 6.0))
        self.scan = (a[ok], r[ok])

    def on_pose(self, m):
        p = m.pose.pose
        q = p.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        self.pose = (p.position.x, p.position.y, yaw)

    def score(self, x, y, yaw, step=3):
        a, r = self.scan
        a = a[::step] + yaw
        r = r[::step]
        wx = x + r * np.cos(a)
        wy = y + r * np.sin(a)
        # 只保留场地范围内的点：穿过挡板缝隙打到的房间墙壁会把位姿拉偏
        du = wx - ARENA_C[0]
        dv = wy - ARENA_C[1]
        c, s = math.cos(ARENA_ROT), math.sin(ARENA_ROT)
        u = c * du + s * dv
        v = -s * du + c * dv
        inside = ((np.abs(u) < ARENA_HALF[0] + ARENA_MARGIN) &
                  (np.abs(v) < ARENA_HALF[1] + ARENA_MARGIN))
        px = (wx - self.args.ox) / self.args.res - 0.5
        py = self.H - ((wy - self.args.oy) / self.args.res - 0.5)
        ok = inside & (px >= 0) & (px < self.W) & (py >= 0) & (py < self.H)
        if ok.sum() < 0.4 * len(px):
            return 1.0
        d = self.dist[py[ok].astype(int), px[ok].astype(int)] * self.args.res
        k = max(1, int(0.85 * len(d)))
        return float(np.mean(np.sort(d)[:k]))

    def refine(self):
        bx, by, byaw = self.pose
        # 搜索的是 laser_link 位姿
        lx = bx + LASER_OFFSET[0] * math.cos(byaw)
        ly = by + LASER_OFFSET[0] * math.sin(byaw)
        lyaw = byaw + LASER_YAW
        best = self.score(lx, ly, lyaw)
        for span, step in ((0.5, 0.05), (0.15, 0.02)):
            cx, cy, cth = lx, ly, lyaw
            for dx in np.arange(-span, span + 1e-9, step):
                for dy in np.arange(-span, span + 1e-9, step):
                    for dth in np.arange(-12, 12.1, 2.0 if span > 0.2 else 0.5):
                        s = self.score(cx + dx, cy + dy, math.radians(math.degrees(cth) + dth))
                        if s < best - 1e-6:
                            best, lx, ly = s, cx + dx, cy + dy
                            lyaw = math.radians(math.degrees(cth) + dth)
        return lx, ly, lyaw, best

    def tick(self):
        if self.scan is None or self.pose is None:
            return
        lx, ly, lyaw, sc = self.refine()
        byaw = lyaw - LASER_YAW
        bx = lx - LASER_OFFSET[0] * math.cos(byaw)
        by = ly - LASER_OFFSET[0] * math.sin(byaw)
        d = math.hypot(bx - self.pose[0], by - self.pose[1])
        dth = math.degrees(math.atan2(math.sin(byaw - self.pose[2]),
                                      math.cos(byaw - self.pose[2])))
        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = 'map'
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.pose.pose.position.x = bx
        msg.pose.pose.position.y = by
        msg.pose.pose.orientation.z = math.sin(byaw / 2)
        msg.pose.pose.orientation.w = math.cos(byaw / 2)
        cov = [0.0] * 36
        cov[0] = cov[7] = 0.01
        cov[35] = 0.006
        msg.pose.covariance = cov
        self.pub.publish(msg)
        self.n += 1
        self.get_logger().info(
            'reanchor #%d: base=(%.3f, %.3f, %.1f°) fit=%.1f cm  Δ=%.0f cm / %.1f°'
            % (self.n, bx, by, math.degrees(byaw), sc * 100, d * 100, dth))
        self.pose = (bx, by, byaw)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--map', default='/home/lzt/project/fishbot_v2_slam_ros2/src/'
                                     'fishbot_nav2/maps/fishbot_map_nav.pgm')
    ap.add_argument('--res', type=float, default=0.02)
    ap.add_argument('--ox', type=float, default=-0.68)
    ap.add_argument('--oy', type=float, default=-3.84)
    ap.add_argument('--period', type=float, default=15.0)
    args = ap.parse_args()
    rclpy.init()
    node = Reanchor(args)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()