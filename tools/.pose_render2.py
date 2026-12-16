#!/usr/bin/env python3
"""Render two mirrored pose hypotheses (from .pose_est.py) over the merged map + live scan."""
import math
import sys

import numpy as np
import rclpy
from PIL import Image, ImageDraw, ImageFont
from sensor_msgs.msg import LaserScan

MAP = '/home/lzt/project/fishbot_v2_slam_ros2/src/fishbot_nav2/maps/fishbot_map.pgm'
OUT = '/home/lzt/project/fishbot_map_pose_check2.png'
S = 3
LASER_YAW = math.radians(158.0)
TX, TY = 0.1, 0.0


def read_pgm(p):
    with open(p, 'rb') as f:
        assert f.readline().strip() == b'P5'
        line = f.readline()
        while line.startswith(b'#'):
            line = f.readline()
        w, h = map(int, line.split())
        f.readline()
        return np.frombuffer(f.read(w * h), dtype=np.uint8).reshape(h, w), w, h


def get_scan(timeout=10.0):
    rclpy.init()
    node = rclpy.create_node('pose_render_probe')
    got = []
    node.create_subscription(LaserScan, '/scan', lambda m: got.append(m) if not got else None, 10)
    t0 = node.get_clock().now()
    while not got and (node.get_clock().now() - t0).nanoseconds < timeout * 1e9:
        rclpy.spin_once(node, timeout_sec=0.2)
    node.destroy_node()
    rclpy.shutdown()
    return got[0]


img, W, H = read_pgm(MAP)
res, ox, oy = 0.02, -0.68, -3.84
rgb = np.zeros((H, W, 3), np.uint8)
rgb[img > 240] = (255, 255, 255)
rgb[(img > 190) & (img <= 240)] = (170, 170, 170)
rgb[img < 128] = (20, 20, 20)
base_img = Image.fromarray(rgb).resize((W * S, H * S), Image.NEAREST)

msg = get_scan()
a = msg.angle_min + msg.angle_increment * np.arange(len(msg.ranges))
r = np.asarray(msg.ranges, dtype=float)
ok = (r > max(msg.range_min, 0.15)) & (r < msg.range_max) & np.isfinite(r)
pts = np.stack([r[ok] * np.cos(a[ok]), r[ok] * np.sin(a[ok])], 1)

try:
    font = ImageFont.load_default(size=18)
except TypeError:
    font = ImageFont.load_default()

CANDS = [(t, float(x), float(y), float(d)) for t, x, y, d in
         (c.split(':') for c in sys.argv[1:4])]

panels = []
for tag, lx, ly, ldeg in CANDS:
    th = math.radians(ldeg)
    c, s = math.cos(th), math.sin(th)
    wx = lx + pts[:, 0] * c - pts[:, 1] * s
    wy = ly + pts[:, 0] * s + pts[:, 1] * c
    canvas = base_img.copy()
    d = ImageDraw.Draw(canvas)

    def to_px(x, y):
        return ((x - ox) / res) * S, ((oy + H * res - y) / res) * S

    for x, y in zip(wx, wy):
        px, py = to_px(x, y)
        d.ellipse([px - 2, py - 2, px + 2, py + 2], fill=(255, 40, 40))
    bx = lx - (TX * math.cos(th) - TY * math.sin(th))
    by = ly - (TX * math.sin(th) + TY * math.cos(th))
    bth = th - LASER_YAW
    px, py = to_px(bx, by)
    d.ellipse([px - 7, py - 7, px + 7, py + 7], outline=(0, 90, 255), width=3)
    tip = to_px(bx + 0.55 * math.cos(bth), by + 0.55 * math.sin(bth))
    d.line([px, py, *tip], fill=(0, 90, 255), width=5)
    d.text((12, 10), f'{tag}: car ({bx:.2f},{by:.2f}) yaw {math.degrees(bth):.0f}',
           fill=(0, 60, 255), font=font)
    panels.append(canvas)

out = Image.new('RGB', (panels[0].width * len(panels) + 10 * (len(panels) - 1), panels[0].height),
                (255, 255, 255))
for i, p in enumerate(panels):
    out.paste(p, (i * (panels[0].width + 10), 0))
out.save(OUT)
print('saved', OUT, out.size)
for tag, lx, ly, ldeg in CANDS:
    th = math.radians(ldeg)
    bx = lx - TX * math.cos(th)
    by = ly - TX * math.sin(th)
    print(f'{tag} base_link=({bx:.3f},{by:.3f}) yaw={math.degrees(th - LASER_YAW):.1f}')