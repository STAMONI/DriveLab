#!/usr/bin/env python3
"""地标采集：在 RViz 用 "Publish Point" 点一下，就把当前点记成某个地标。

用法（RViz 里先 Add -> Publish Point 工具）：

    # 1. 给要采集的地标起名（也可以每次点之前用 param 改）
    ros2 topic pub --once /landmark_capture/name std_msgs/String \
        "{data: roundabout_top_left}"
    # 2. 在 RViz 点地图上对应位置（Publish Point），节点会写 yaml
    ros2 run fishbot_tasks landmark_capture --ros-args \
        -p output_file:=/home/lzt/fishbot_v2_slam_ros2/src/fishbot_tasks/config/landmarks_captured.yaml

注意：只写 ``landmarks_captured.yaml``，不会改动带注释的 ``missions.yaml``；
运行任务时把 ``landmarks_file`` 指到这个文件，同名地标会覆盖默认值。
"""

import os
import tempfile

import rclpy
import yaml
from geometry_msgs.msg import PointStamped
from rclpy.node import Node
from std_msgs.msg import String
from visualization_msgs.msg import Marker


class LandmarkCapture(Node):

    def __init__(self):
        super().__init__('landmark_capture')
        self.declare_parameter('output_file', 'landmarks_captured.yaml')
        self.declare_parameter('frame_id', 'map')
        self.declare_parameter('name_topic', '/landmark_capture/name')
        self.declare_parameter('marker_topic', '/landmark_capture/markers')

        self._output = os.path.abspath(str(self.get_parameter('output_file').value))
        self._frame = str(self.get_parameter('frame_id').value)
        self._name = ''
        self._points = {}

        self.create_subscription(PointStamped, '/clicked_point', self._on_click, 10)
        self.create_subscription(String, str(self.get_parameter('name_topic').value),
                                 self._on_name, 10)
        self._marker_pub = self.create_publisher(
            Marker, str(self.get_parameter('marker_topic').value), 1)
        self.get_logger().info(
            f'地标采集就绪，写入 {self._output}；先用 ros2 topic pub 给个名字再点地图')

    def _on_name(self, msg):
        self._name = msg.data.strip()
        self.get_logger().info(f'当前地标名：{self._name or "（空，点击会被忽略）"}')

    def _on_click(self, msg):
        if not self._name:
            self.get_logger().warn('还没给地标名，忽略这次点击；先发 /landmark_capture/name')
            return
        x = float(msg.point.x)
        y = float(msg.point.y)
        self._points[self._name] = {'x': round(x, 3), 'y': round(y, 3)}
        try:
            self._save()
        except OSError as exc:
            self.get_logger().error(f'写文件失败：{exc}')
            return
        self.get_logger().info(f'{self._name} = ({x:.3f}, {y:.3f}) 已写入 {self._output}')
        self._publish_marker(x, y)

    def _save(self):
        data = {'landmarks': {}}
        if os.path.exists(self._output):
            with open(self._output, encoding='utf-8') as fh:
                old = yaml.safe_load(fh) or {}
            data['landmarks'] = dict(old.get('landmarks') or {})
        data['landmarks'].update(self._points)
        data['frame_id'] = self._frame
        directory = os.path.dirname(self._output) or '.'
        os.makedirs(directory, exist_ok=True)
        fd, tmp = tempfile.mkstemp(prefix='.landmarks_', dir=directory)
        try:
            with os.fdopen(fd, 'w', encoding='utf-8') as fh:
                yaml.safe_dump(data, fh, allow_unicode=True, sort_keys=False)
            os.replace(tmp, self._output)
        finally:
            if os.path.exists(tmp):
                os.unlink(tmp)

    def _publish_marker(self, x, y):
        stamp = self.get_clock().now().to_msg()
        for marker_id, text_z in ((0, 0.15),):
            mark = Marker()
            mark.header.frame_id = self._frame
            mark.header.stamp = stamp
            mark.ns = 'landmark_capture'
            mark.id = marker_id
            mark.type = Marker.SPHERE
            mark.action = Marker.ADD
            mark.pose.position.x = x
            mark.pose.position.y = y
            mark.pose.position.z = 0.05
            mark.pose.orientation.w = 1.0
            mark.scale.x = mark.scale.y = mark.scale.z = 0.08
            mark.color.g, mark.color.b = 1.0, 0.4
            mark.color.a = 0.9
            self._marker_pub.publish(mark)

        label = Marker()
        label.header.frame_id = self._frame
        label.header.stamp = stamp
        label.ns = 'landmark_capture'
        label.id = 1
        label.type = Marker.TEXT_VIEW_FACING
        label.action = Marker.ADD
        label.pose.position.x = x
        label.pose.position.y = y
        label.pose.position.z = text_z
        label.pose.orientation.w = 1.0
        label.scale.z = 0.10
        label.color.r = label.color.g = label.color.b = 1.0
        label.color.a = 1.0
        label.text = self._name
        self._marker_pub.publish(label)


def main(args=None):
    rclpy.init(args=args)
    node = LandmarkCapture()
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