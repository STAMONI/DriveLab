#!/usr/bin/env python3
"""One-shot: capture /scan, estimate laser_link pose in map by DT scoring."""
import math
import sys

import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan

import argparse
_ap = argparse.ArgumentParser()
_ap.add_argument('--map', default='/home/lzt/project/fishbot_v2_slam_ros2/src/fishbot_nav2/maps/fishbot_map.pgm')
_ap.add_argument('--res', type=float, default=0.02)
_ap.add_argument('--ox', type=float, default=-0.68)
_ap.add_argument('--oy', type=float, default=-3.84)
_A = _ap.parse_args()
MAP, RES, OX, OY = _A.map, _A.res, _A.ox, _A.oy


def read_pgm(p):
    with open(p, 'rb') as f:
        assert f.readline().strip() == b'P5'
        line = f.readline()
        while line.startswith(b'#'):
            line = f.readline()
        w, h = map(int, line.split())
        maxv = int(f.readline())
        data = np.frombuffer(f.read(w * h), dtype=np.uint8).reshape(h, w)
    return data, w, h, maxv


def chamfer(occ):
    """distance (in cells) to nearest occupied cell, 2-pass chamfer."""
    inf = 1e6
    d = np.where(occ, 0.0, inf)
    h, w = d.shape
    for r in range(h):
        row = d[r]
        if r > 0:
            prev = d[r - 1]
            row = np.minimum(row, prev + 1.0)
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



def to_rc(wx, wy):
    col = np.clip(np.rint((wx - OX) / RES - 0.5).astype(int), 0, W - 1)
    row = np.clip(np.rint((OY + H * RES - wy) / RES - 0.5).astype(int), 0, H - 1)
    return row, col

def get_scan(timeout=10.0):
    rclpy.init()
    node = rclpy.create_node('pose_probe')
    got = []

    def cb(msg):
        if not got:
            got.append(msg)

    node.create_subscription(LaserScan, '/scan', cb, 10)
    t0 = node.get_clock().now()
    while not got and (node.get_clock().now() - t0).nanoseconds < timeout * 1e9:
        rclpy.spin_once(node, timeout_sec=0.2)
    node.destroy_node()
    rclpy.shutdown()
    return got[0]


msg = get_scan()
a = msg.angle_min + msg.angle_increment * np.arange(len(msg.ranges))
r = np.asarray(msg.ranges, dtype=float)
ok = (r > max(msg.range_min, 0.15)) & (r < msg.range_max) & np.isfinite(r)
pts = np.stack([r[ok] * np.cos(a[ok]), r[ok] * np.sin(a[ok])], 1)
print(f'scan valid {ok.sum()}/{len(r)} pts, ranges {pts[:,0].min():.2f}..{pts[:,0].max():.2f}')

img, W, H, mx = read_pgm(MAP)
occ = img < 128
d = chamfer(occ)
print('map', W, H, 'occ', occ.sum())

sub = pts[::4]
cap = 0.25

# ---- coarse search -------------------------------------------------------
best = []
ys = np.arange(0.0, 2 * math.pi, math.radians(5.0))
gx = np.arange(-0.55, 7.70, 0.10)
gy = np.arange(-3.70, 2.20, 0.10)
GX, GY = np.meshgrid(gx, gy)
pos = np.stack([GX.ravel(), GY.ravel()], 1)
for yaw in ys:
    c, s = math.cos(yaw), math.sin(yaw)
    p = np.stack([sub[:, 0] * c - sub[:, 1] * s,
                  sub[:, 0] * s + sub[:, 1] * c], 1)   # (N,2)
    wx = pos[:, None, 0] + p[None, :, 0]
    wy = pos[:, None, 1] + p[None, :, 1]
    row, col = to_rc(wx, wy)
    dd = d[row, col] * RES
    score = np.minimum(dd, cap).mean(1)
    for i in np.argsort(score)[:40]:
        best.append((float(score[i]), float(pos[i, 0]), float(pos[i, 1]), float(yaw)))
best.sort(key=lambda t: t[0])

# keep distinct optima
peaks = []
for b in best:
    if all(abs(b[1] - p[1]) > 0.35 or abs(b[2] - p[2]) > 0.35 or
           abs(((b[3] - p[3] + math.pi) % (2 * math.pi)) - math.pi) > 0.35 for p in peaks):
        peaks.append(b)
    if len(peaks) >= 6:
        break

print('\ncoarse optima (score m, x, y, yaw deg):')
for b in peaks:
    print(f'  {b[0]*100:5.1f} cm  x={b[1]:6.3f} y={b[2]:6.3f} yaw={math.degrees(b[3]):7.1f}')

# ---- refine the top 4 ----------------------------------------------------
def fine(yaw, x, y, pts_all, step_xy=0.005, step_a=math.radians(0.25)):
    bestv = (1e9, x, y, yaw)
    for _ in range(3):
        xs = np.arange(-3, 4) * step_xy * 4 + bestv[1]
        ysv = np.arange(-3, 4) * step_xy * 4 + bestv[2]
        asv = np.arange(-3, 4) * step_a + bestv[3]
        for a_ in asv:
            c, s = math.cos(a_), math.sin(a_)
            p = np.stack([pts_all[:, 0] * c - pts_all[:, 1] * s,
                          pts_all[:, 0] * s + pts_all[:, 1] * c], 1)
            PX = xs[:, None, None] + p[None, None, :, 0]
            PY = ysv[None, :, None] + p[None, None, :, 1]
            row, col = to_rc(PX, PY)
            dd = d[row, col] * RES
            sc = np.minimum(dd, cap).mean(-1)
            i = np.unravel_index(np.argmin(sc), sc.shape)
            if sc[i] < bestv[0]:
                bestv = (float(sc[i]), float(xs[i[0]]), float(ysv[i[1]]), float(a_))
        step_xy *= 0.5
        step_a *= 0.5
    return bestv

print('\nrefined:')
for b in peaks[:4]:
    v = fine(b[3], b[1], b[2], pts)
    print(f'  score {v[0]*100:5.1f} cm  x={v[1]:7.3f} y={v[2]:7.3f} '
          f'yaw={math.degrees(v[3]):8.2f}  ({math.degrees(v[3])%360:.1f} deg)')