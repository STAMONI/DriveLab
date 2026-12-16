#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""把「雷达在 map 里的位姿」换算成 base_link 初始位姿并发布 /initialpose。

为什么需要它：.pose_est.py 拟合出来的是 laser_link 在地图里的位姿，
而 AMCL 的 /initialpose 要的是 base_link 的位姿。两者差一个静态 TF
（base_link->laser_link：平移 (0.1,0,0.1)，yaw 158°），手动换很容易把
四元数的 w 符号写错（写错就会像 2026-12-04 那次一样定位整体偏 160°）。

用法：
  python3 .pose_init.py --x 4.250 --y 1.106 --yaw-deg 78.6
  python3 .pose_init.py --x 4.250 --y 1.106 --yaw-deg 78.6 --repeats 5
"""
import argparse
import math

import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
from rclpy.node import Node

# base_link -> laser_link（与 fishbot_bringup/tf_pub 的默认参数一致）
T_LASER = (0.1, 0.0)
YAW_LASER_DEG = 158.0


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument('--x', type=float, required=True, help='laser_link 在 map 中的 x (m)')
    ap.add_argument('--y', type=float, required=True, help='laser_link 在 map 中的 y (m)')
    ap.add_argument('--yaw-deg', type=float, required=True,
                    help='laser_link 在 map 中的朝向 (度)')
    ap.add_argument('--laser-yaw-deg', type=float, default=YAW_LASER_DEG,
                    help='base_link->laser_link 的 yaw（默认 158）')
    ap.add_argument('--repeats', type=int, default=5)
    ap.add_argument('--interval', type=float, default=0.6)
    ap.add_argument('--cov', type=float, default=0.25, help='x/y 方差')
    args = ap.parse_args()

    # laser -> base：base_yaw = laser_yaw - 158°，base_pos = laser_pos - R(base_yaw)·t
    base_yaw = math.radians(args.yaw_deg) - math.radians(args.laser_yaw_deg)
    bx = args.x - (T_LASER[0] * math.cos(base_yaw) - T_LASER[1] * math.sin(base_yaw))
    by = args.y - (T_LASER[0] * math.sin(base_yaw) + T_LASER[1] * math.cos(base_yaw))
    deg = math.degrees(base_yaw) % 360.0

    print(f'laser 位姿 : x={args.x:.3f} y={args.y:.3f} yaw={args.yaw_deg:.2f}°')
    print(f'base  位姿 : x={bx:.3f} y={by:.3f} yaw={deg:.2f}° '
          f'(quat z={math.sin(base_yaw / 2):.4f} w={math.cos(base_yaw / 2):.4f})')

    rclpy.init()
    node = Node('pose_init')
    pub = node.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)

    msg = PoseWithCovarianceStamped()
    msg.header.frame_id = 'map'
    msg.pose.pose.position.x = bx
    msg.pose.pose.position.y = by
    msg.pose.pose.position.z = 0.0
    msg.pose.pose.orientation.z = math.sin(base_yaw / 2.0)
    msg.pose.pose.orientation.w = math.cos(base_yaw / 2.0)
    msg.pose.covariance[0] = args.cov
    msg.pose.covariance[7] = args.cov
    msg.pose.covariance[35] = 0.06853891945200942

    import time
    for i in range(max(1, args.repeats)):
        msg.header.stamp = node.get_clock().now().to_msg()
        pub.publish(msg)
        print(f'  已发布 /initialpose ({i + 1}/{args.repeats})')
        time.sleep(args.interval)

    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()