#!/usr/bin/env python3
"""
里程计测试节点：发布线速度 0.07 m/s 向前走，读取 /wheel_odom 累计位移，
当累计位移达到目标距离（默认 1.0 m）时发零速停止，并打印里程计测得的总位移。

用途：把机器人放好，运行本节点，机器人向前走 1m（按里程计），
然后用卷尺实测实际走了多少米，对比里程计误差。

用法：
    ros2 run serial_control odom_test_node --ros-args \
        -p target_distance:=1.0 \
        -p linear_speed:=0.07 \
        -p timeout:=20.0
"""
import time
import math

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry


class OdomTestNode(Node):
    def __init__(self):
        super().__init__('odom_test_node')

        self.declare_parameter('target_distance', 1.0)   # 目标位移（米）
        self.declare_parameter('linear_speed', 0.07)     # 线速度（m/s），正为向前
        self.declare_parameter('timeout', 20.0)          # 超时（秒），防止卡死

        self.target_distance = self.get_parameter('target_distance').value
        self.linear_speed = self.get_parameter('linear_speed').value
        self.timeout = self.get_parameter('timeout').value

        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)

        self.start_x = None      # 起点 x（里程计）
        self.start_y = None      # 起点 y
        self.start_th = None     # 起点朝向
        self.distance = 0.0      # 累计位移
        self.done = False
        self.time0 = time.time()

        self.create_subscription(Odometry, '/wheel_odom', self.odom_callback, 10)
        self.timer = self.create_timer(0.02, self.control_loop)  # 50Hz

        self.get_logger().info(
            f"Odom test: target={self.target_distance}m, speed={self.linear_speed}m/s, "
            f"timeout={self.timeout}s. Robot will move FORWARD."
        )

    def odom_callback(self, msg):
        x = msg.pose.pose.position.x
        y = msg.pose.pose.position.y
        q = msg.pose.pose.orientation
        th = math.atan2(
            2.0 * (q.w * q.z + q.x * q.y),
            1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        )

        if self.done:
            return

        if self.start_x is None:
            self.start_x = x
            self.start_y = y
            self.start_th = th
            self.get_logger().info(f"Start pose recorded: x={x:.4f}, y={y:.4f}, th={math.degrees(th):.2f}deg")
            return

        # 累计位移（用增量累加，更抗方向变化；这里用欧氏距离累加位移）
        self.distance = math.hypot(x - self.start_x, y - self.start_y)

    def control_loop(self):
        if self.done:
            return

        # 超时保护
        if time.time() - self.time0 > self.timeout:
            self.get_logger().warn("TIMEOUT reached, stopping.")
            self.publish_stop()
            self.print_result()
            self.done = True
            return

        if self.start_x is None:
            # 还没收到里程计，先不发，等待起点建立
            return

        if self.distance < self.target_distance:
            twist = Twist()
            twist.linear.x = self.linear_speed
            self.cmd_pub.publish(twist)
        else:
            self.get_logger().info(
                f"Reached target distance {self.target_distance}m "
                f"(odom read {self.distance:.4f}m). Stopping."
            )
            self.publish_stop()
            self.print_result()
            self.done = True

    def publish_stop(self):
        twist = Twist()
        twist.linear.x = 0.0
        twist.angular.z = 0.0
        # 连续发几帧零速确保停下
        for _ in range(10):
            self.cmd_pub.publish(twist)
            time.sleep(0.02)

    def print_result(self):
        self.get_logger().info("=" * 50)
        self.get_logger().info("ODOM TEST RESULT")
        self.get_logger().info(f"  Commanded speed : {self.linear_speed} m/s (forward)")
        self.get_logger().info(f"  Target distance : {self.target_distance} m")
        self.get_logger().info(f"  Odom measured   : {self.distance:.4f} m")
        self.get_logger().info(
            f"  >> Now measure the ACTUAL distance the robot traveled with a "
            f"tape measure and compare it with odom {self.distance:.4f}m."
        )
        self.get_logger().info("=" * 50)


def main(args=None):
    rclpy.init(args=args)
    node = OdomTestNode()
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
