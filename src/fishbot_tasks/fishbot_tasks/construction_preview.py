#!/usr/bin/env python3
"""施工区借道预览：算一遍绕行路径并画到 RViz，不动机器人。

发布：
- ``/mission/path``：借道后的可行驶路径
- ``/construction/markers``：施工区多边形（红）、原外车道（灰）、借道路径（绿）

现场把锥体摆好、地图更新后，先跑这个把 polygon 和绕行量调对，再跑真任务。
"""

import math
import os

import rclpy
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Point, PoseStamped
from nav_msgs.msg import Path
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from visualization_msgs.msg import Marker, MarkerArray

from .geometry import nearest_index, path_length, slice_path
from .mission_spec import SpecError, landmark_xy, load_spec
from .mission_runner import yaw_to_quat
from .planner import PlannerError, build_plan, lane_path, load_route


class ConstructionPreview(Node):

    def __init__(self):
        super().__init__('construction_preview')
        self.declare_parameter('missions_file', '')
        self.declare_parameter('lanes_file', '')
        self.declare_parameter('mission', 'construction')
        self.declare_parameter('frame_id', 'map')
        self.declare_parameter('path_topic', '/mission/path')
        self.declare_parameter('marker_topic', '/construction/markers')

        missions_file = str(self.get_parameter('missions_file').value) or os.path.join(
            get_package_share_directory('fishbot_tasks'), 'config', 'missions.yaml')
        lanes_file = str(self.get_parameter('lanes_file').value) or os.path.join(
            get_package_share_directory('fishbot_multi'), 'config', 'lanes.yaml')

        self._spec = load_spec(missions_file)
        self._route = load_route(lanes_file)
        self._frame = str(self.get_parameter('frame_id').value)
        mission = str(self.get_parameter('mission').value)

        latch = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self._path_pub = self.create_publisher(
            Path, str(self.get_parameter('path_topic').value), latch)
        self._marker_pub = self.create_publisher(
            MarkerArray, str(self.get_parameter('marker_topic').value), latch)

        plan = build_plan(self._spec, self._route, mission)
        if not (plan.steps and 'avoid_zones' in str(
                self._spec['missions'][mission]['steps'][0])):
            self.get_logger().warn(
                f'任务 {mission} 没有 avoid_zones，预览的就是普通环线；'
                '用 mission:=construction')
        follow = [s for s in plan.steps if s.kind == 'follow']
        if not follow:
            raise PlannerError(f'任务 {mission} 没有 follow 步骤')

        self._publish(mission, follow[0].points)
        self.get_logger().info(
            f'借道预览：{len(follow[0].points)} 点 / '
            f'{path_length(follow[0].points):.2f} m，{follow[0].detail}')
        for warning in plan.warnings:
            self.get_logger().info(warning)

    def _publish(self, mission, detour):
        raw = self._spec['missions'][mission]['steps'][0]
        zone_name = (raw.get('avoid_zones') or ['construction'])[0]
        zone = self._spec['zones'][zone_name]
        stamp = self.get_clock().now().to_msg()

        path = Path()
        path.header.frame_id = self._frame
        path.header.stamp = stamp
        for i, (x, y) in enumerate(detour):
            a = detour[max(0, i - 1)]
            b = detour[min(len(detour) - 1, i + 1)]
            yaw = math.atan2(b[1] - a[1], b[0] - a[0])
            ps = PoseStamped()
            ps.header.frame_id = self._frame
            ps.header.stamp = stamp
            ps.pose.position.x, ps.pose.position.y = float(x), float(y)
            qx, qy, qz, qw = yaw_to_quat(yaw)
            ps.pose.orientation.x, ps.pose.orientation.y = qx, qy
            ps.pose.orientation.z, ps.pose.orientation.w = qz, qw
            path.poses.append(ps)
        self._path_pub.publish(path)

        markers = [self._make_marker(0, Marker.LINE_STRIP, 0.03,
                                     (1.0, 0.2, 0.2, 0.9),
                                     zone['polygon'] + [zone['polygon'][0]], 0.02, stamp)]

        original = []
        if 'from' in raw and 'to' in raw:
            pts = lane_path(self._route, raw.get('lane', 'outer'),
                            raw.get('direction', 'ccw'))
            i0 = nearest_index(pts, landmark_xy(self._spec, raw['from']), closed=True)
            i1 = nearest_index(pts, landmark_xy(self._spec, raw['to']), closed=True)
            original = slice_path(pts, i0, i1, closed=True)
        if original:
            markers.append(self._make_marker(1, Marker.LINE_STRIP, 0.02,
                                             (0.6, 0.6, 0.6, 0.8), original, 0.01, stamp))
            markers.append(self._make_marker(2, Marker.LINE_STRIP, 0.04,
                                             (0.2, 1.0, 0.3, 0.9), detour, 0.03, stamp))
        self._marker_pub.publish(MarkerArray(markers=markers))

    def _make_marker(self, marker_id, marker_type, width, rgba, points, z, stamp):
        mark = Marker()
        mark.header.frame_id = self._frame
        mark.header.stamp = stamp
        mark.ns = 'construction'
        mark.id = marker_id
        mark.type = marker_type
        mark.action = Marker.ADD
        mark.scale.x = width
        mark.color.r, mark.color.g, mark.color.b, mark.color.a = rgba
        for x, y in points:
            mark.points.append(Point(x=float(x), y=float(y), z=z))
        return mark


def main(args=None):
    rclpy.init(args=args)
    try:
        node = ConstructionPreview()
    except (SpecError, PlannerError) as exc:
        print(f'施工区预览失败：{exc}')
        if rclpy.ok():
            rclpy.shutdown()
        return
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()