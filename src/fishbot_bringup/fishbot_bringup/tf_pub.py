import rclpy
from rclpy.node import Node
from geometry_msgs.msg import TransformStamped
from tf2_ros import StaticTransformBroadcaster
from rclpy.time import Time
import math  # 记得导入 math 库

# --- 辅助函数：欧拉角转四元数 ---
def quaternion_from_euler(roll, pitch, yaw):
    """
    roll: 绕 X 轴 (红)
    pitch: 绕 Y 轴 (绿)
    yaw: 绕 Z 轴 (蓝)
    """
    qx = math.sin(roll/2) * math.cos(pitch/2) * math.cos(yaw/2) - math.cos(roll/2) * math.sin(pitch/2) * math.sin(yaw/2)
    qy = math.cos(roll/2) * math.sin(pitch/2) * math.cos(yaw/2) + math.sin(roll/2) * math.cos(pitch/2) * math.sin(yaw/2)
    qz = math.cos(roll/2) * math.cos(pitch/2) * math.sin(yaw/2) - math.sin(roll/2) * math.sin(pitch/2) * math.cos(yaw/2)
    qw = math.cos(roll/2) * math.cos(pitch/2) * math.cos(yaw/2) + math.sin(roll/2) * math.sin(pitch/2) * math.sin(yaw/2)
    return [qx, qy, qz, qw]

class OdomToTF(Node):

    def __init__(self):
        super().__init__('odom_to_tf_broadcaster')
        # Effective yaw of the published LaserScan frame relative to the chassis.
        self.declare_parameter('laser_yaw_deg', 165.0)
        self.laser_yaw_deg = float(self.get_parameter('laser_yaw_deg').value)
        if not math.isfinite(self.laser_yaw_deg):
            raise ValueError('laser_yaw_deg must be finite')
        self.static_broadcaster = StaticTransformBroadcaster(self)

        self.publish_static_tf()
        self.get_logger().info(
            f"已发布 base_link 到 laser_link 的静态 TF，yaw={self.laser_yaw_deg:.2f}°"
        )

    def publish_static_tf(self):
        static_transform = TransformStamped()
        static_transform.header.stamp = Time(seconds=0).to_msg()
        static_transform.header.frame_id = 'base_link'
        static_transform.child_frame_id = 'laser_link' 

        # 平移保持不变
        static_transform.transform.translation.x = 0.1
        static_transform.transform.translation.y = 0.0
        static_transform.transform.translation.z = 0.1
        
        q = quaternion_from_euler(0, 0, math.radians(self.laser_yaw_deg))
        
        static_transform.transform.rotation.x = q[0]
        static_transform.transform.rotation.y = q[1]
        static_transform.transform.rotation.z = q[2]
        static_transform.transform.rotation.w = q[3]

        self.static_broadcaster.sendTransform(static_transform)

def main(args=None):
    rclpy.init(args=args)
    node = OdomToTF()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
