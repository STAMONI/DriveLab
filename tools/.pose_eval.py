#!/usr/bin/env python3
"""Score a captured /scan at several candidate laser_link poses."""
import math
import sys

import numpy as np
import rclpy
from sensor_msgs.msg import LaserScan

MAP = '/home/lzt/project/fishbot_v2_slam_ros2/src/fishbot_nav2/maps/fishbot_map.pgm'
RES, OX, OY = 0.02, -0.68, -3.84


def read_pgm(p):
    with open(p, 'rb') as f:
        assert f.readline().strip() == b'P5'
        line = f.readline()
        while line.startswith(b'#'):
            line = f.readline()
        w, h = map(int, line.split())
        int(f.readline())
        data = np.frombuffer(f.read(w * h), dtype=np.uint8).reshape(h, w)
    return data, w, h


def chamfer(occ):
    inf = 1e6
    d = np.where(occ, 0.0, inf)
    h, w = d.shape
    for r in range(h):
        row = d[r]
        if r > 0:
            row = np.minimum(row, d[r - 1] + 1.0)
        for c in range(1, w):
            if row[c - 1] + 1.0 < row[c]:
                row[c] = row[c - 1] + 1.0
        d[r] = row
    for r in range(h - 1, -1, -1):
        row = d[r]
        if r < h - 1:
            row = np.minimum(row, d[r + 1] + 1.0)
        for c in range(w - 2, -1, -1):
            if row[c + 1] + 1.0 < row[c]:
                row[c] = row[c + 1] + 1.0
        d[r] = row
    return d


img, W, H = read_pgm(MAP)
d = chamfer(img < 128)


def to_rc(wx, wy):
    col = np.clip(np.rint((wx - OX) / RES - 0.5).astype(int), 0, W - 1)
    row = np.clip(np.rint((OY + H * RES - wy) / RES - 0.5).astype(int), 0, H - 1)
    return row, col


rclpy.init()
node = rclpy.create_node('pose_eval')
got = []
node.create_subscription(LaserScan, '/scan', lambda m: got.append(m) if not got else None, 10)
t0 = node.get_clock().now()
while not got and (node.get_clock().now() - t0).nanoseconds < 10e9:
    rclpy.spin_once(node, timeout_sec=0.2)
node.destroy_node()
rclpy.shutdown()
if not got:
    print('NO SCAN'); sys.exit(1)
msg = got[0]
a = msg.angle_min + msg.angle_increment * np.arange(len(msg.ranges))
r = np.asarray(msg.ranges, dtype=float)
ok = (r > max(msg.range_min, 0.15)) & (r < msg.range_max) & np.isfinite(r)
pts = np.stack([r[ok] * np.cos(a[ok]), r[ok] * np.sin(a[ok])], 1)
print(f'valid {ok.sum()}/{len(r)}  r {r[ok].min():.2f}..{r[ok].max():.2f}')


def score(x, y, deg, cap=0.30):
    th = math.radians(deg)
    c, s = math.cos(th), math.sin(th)
    wx = x + pts[:, 0] * c - pts[:, 1] * s
    wy = y + pts[:, 0] * s + pts[:, 1] * c
    row, col = to_rc(wx, wy)
    dd = d[row, col] * RES
    return dd.mean(), np.median(dd), (dd < 0.05).mean(), (dd > 0.15).mean()


def refine(x, y, deg):
    best = (1e9, x, y, deg)
    step_xy, step_a = 0.02, 0.5
    for _ in range(4):
        for i in range(-4, 5):
            for j in range(-4, 5):
                for k in range(-4, 5):
                    v = score(best[1] + i * step_xy, best[2] + j * step_xy, best[3] + k * step_a)
                    if v[0] < best[0]:
                        best = (v[0], best[1] + i * step_xy, best[2] + j * step_xy, best[3] + k * step_a)
        step_xy *= 0.4
        step_a *= 0.4
    return best


cands = []
import os
if os.environ.get('CANDS'):
    for i, part in enumerate(os.environ['CANDS'].split(';')):
        n, x, y, ang = part.split(',')
        cands.append((n, float(x), float(y), float(ang)))
else:
    cands = [
        ('old-B (AMCL 16:31)', 6.770, -0.865, 290.7),
        ('new-A', 2.875, -2.695, 259.69),
        ('new-B', 4.230, 1.160, 79.81),
    ]
print(f'{"candidate":22s} {"mean":>7s} {"median":>7s} {"<5cm":>7s} {">15cm":>7s}')
for name, x, y, deg in cands:
    m, med, near, far = score(x, y, deg)
    print(f'{name:22s} {m:7.3f} {med:7.3f} {near*100:6.0f}% {far*100:6.0f}%')
print()
for name, x, y, deg in cands:
    b = refine(x, y, deg)
    print(f'{name:22s} -> mean {b[0]:.3f} m  x={b[1]:.3f} y={b[2]:.3f} yaw={b[3] % 360:.1f}')