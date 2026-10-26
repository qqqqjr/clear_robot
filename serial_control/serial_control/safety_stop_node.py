#!/usr/bin/env python3
"""安全急停节点：雷达扫描线在安全距离内时，高频发零速度刹住机器人。"""
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import Twist


class SafetyStopNode(Node):
    def __init__(self):
        super().__init__('safety_stop_node')

        self.declare_parameter('safety_distance', 0.13)
        self.declare_parameter('publish_rate', 50.0)
        self.declare_parameter('scan_topic', '/scan')
        self.declare_parameter('cmd_vel_topic', '/cmd_vel')
        self.declare_parameter('scan_timeout', 0.5)
        # 检查角度范围（度），默认检查前方 ±90°
        self.declare_parameter('check_angle_min', -90.0)
        self.declare_parameter('check_angle_max', 90.0)

        self.safety_distance = self.get_parameter('safety_distance').value
        self.publish_rate = self.get_parameter('publish_rate').value
        scan_topic = self.get_parameter('scan_topic').value
        cmd_vel_topic = self.get_parameter('cmd_vel_topic').value
        self.scan_timeout = self.get_parameter('scan_timeout').value
        self.check_angle_min = self.get_parameter('check_angle_min').value
        self.check_angle_max = self.get_parameter('check_angle_max').value

        self.obstacle_close = False
        self.last_scan_stamp = None

        self.cmd_vel_pub = self.create_publisher(Twist, cmd_vel_topic, 10)
        self.scan_sub = self.create_subscription(
            LaserScan, scan_topic, self.scan_callback, 10)

        self.timer = self.create_timer(1.0 / self.publish_rate, self.timer_callback)

        self.get_logger().info(
            f"Safety stop: distance<{self.safety_distance}m, "
            f"rate={self.publish_rate}Hz, "
            f"angle=[{self.check_angle_min}°, {self.check_angle_max}°]"
        )

    def scan_callback(self, msg):
        ranges = np.array(msg.ranges, dtype=np.float32)

        # 过滤无效值
        valid = (ranges >= msg.range_min) & (ranges <= msg.range_max) & np.isfinite(ranges)
        if not np.any(valid):
            self.obstacle_close = False
            return

        # 按角度范围过滤
        angles = msg.angle_min + np.arange(len(ranges)) * msg.angle_increment
        angle_mask = (angles >= np.radians(self.check_angle_min)) & \
                     (angles <= np.radians(self.check_angle_max))
        check_mask = valid & angle_mask

        if np.any(check_mask):
            min_range = np.min(ranges[check_mask])
            self.obstacle_close = min_range < self.safety_distance
        else:
            self.obstacle_close = False

        self.last_scan_stamp = msg.header.stamp

    def timer_callback(self):
        if not self.obstacle_close:
            return

        # 检查 scan 是否超时（太久没收到 scan 也保持刹车）
        if self.last_scan_stamp is not None:
            now = self.get_clock().now()
            scan_age = (now.nanoseconds - self.last_scan_stamp.sec * 1e9 -
                        self.last_scan_stamp.nanosec) / 1e9
            if scan_age > self.scan_timeout:
                # scan 超时，保持刹车状态（安全优先）
                pass

        # 高频发零速度
        twist = Twist()
        self.cmd_vel_pub.publish(twist)


def main(args=None):
    rclpy.init(args=args)
    node = SafetyStopNode()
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
