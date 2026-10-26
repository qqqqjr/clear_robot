#!/usr/bin/env python3
"""假 IMU 发布节点：输出重力 + 零角速度，让无 IMU 的 Cartographer 3D 能跑。"""
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Imu
from geometry_msgs.msg import Quaternion
from std_msgs.msg import Header


class FakeImuNode(Node):
    def __init__(self):
        super().__init__('fake_imu_node')
        self.declare_parameter('frame_id', 'imu_link')
        self.declare_parameter('rate', 100.0)

        self.frame_id = self.get_parameter('frame_id').value
        self.rate = self.get_parameter('rate').value

        self.pub = self.create_publisher(Imu, '/imu', 10)
        self.timer = self.create_timer(1.0 / self.rate, self.publish_imu)
        self.get_logger().info(f"Fake IMU publishing at {self.rate} Hz on /imu")

    def publish_imu(self):
        msg = Imu()
        msg.header = Header()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.frame_id

        # 重力方向（沿 -Z），大小 9.81 m/s^2
        msg.linear_acceleration.x = 0.0
        msg.linear_acceleration.y = 0.0
        msg.linear_acceleration.z = -9.81

        # 零角速度
        msg.angular_velocity.x = 0.0
        msg.angular_velocity.y = 0.0
        msg.angular_velocity.z = 0.0

        # 单位四元数（无旋转）
        msg.orientation = Quaternion()
        msg.orientation.w = 1.0

        # 协方差：对角线设合理值，其余 0.0
        # orientation 协方差设大一点（表示不确定），让 Cartographer 不太信任
        msg.orientation_covariance = [0.01, 0.0, 0.0,
                                      0.0, 0.01, 0.0,
                                      0.0, 0.0, 0.01]
        msg.angular_velocity_covariance = [0.001, 0.0, 0.0,
                                           0.0, 0.001, 0.0,
                                           0.0, 0.0, 0.001]
        msg.linear_acceleration_covariance = [0.01, 0.0, 0.0,
                                               0.0, 0.01, 0.0,
                                               0.0, 0.0, 0.01]

        self.pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = FakeImuNode()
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
