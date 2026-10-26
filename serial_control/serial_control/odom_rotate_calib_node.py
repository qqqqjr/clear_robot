#!/usr/bin/env python3
"""
里程计角度矫正测试节点（简化版）：
去掉 PID，直接以固定角速度(默认 0.1 rad/s)原地旋转，
实时打印里程计 /wheel_odom 累计角度，转到目标角度(默认720°)后停下。

用途：观察"固定角速度指令"下，里程计测得的旋转角速度/累计角，
与理论 0.1 rad/s × 时间 对比，评估里程计角位移误差。

用法：
    ros2 run serial_control odom_rotate_calib_node --ros-args \
        -p target_deg:=720.0 \
        -p ang_speed:=0.1 \
        -p timeout:=120.0

注意：
  - 运行前确保没有其他节点在发 /cmd_vel（如 nav2 的 controller_server / mppi）
  - 正角速度 /cmd_vel 为逆时针；若转向相反可在代码里取反（sign）
"""
import math
import time

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry


class OdomRotateCalibNode(Node):
    def __init__(self):
        super().__init__('odom_rotate_calib_node')

        # ---- 参数 ----
        self.declare_parameter('target_deg', 720.0)     # 目标转角(度)
        self.declare_parameter('ang_speed', 0.1)        # 固定角速度(rad/s)
        self.declare_parameter('timeout', 120.0)        # 超时(秒)
        self.declare_parameter('odom_topic', '/wheel_odom')  # 里程计话题

        self.target_deg = self.get_parameter('target_deg').value
        self.target_rad = math.radians(self.target_deg)
        self.ang_speed = self.get_parameter('ang_speed').value
        self.timeout = self.get_parameter('timeout').value
        self.odom_topic = self.get_parameter('odom_topic').value

        # ---- 状态 ----
        self.turned_rad = 0.0      # 里程计累计已转角度
        self.prev_yaw = None       # 上一帧 yaw
        self.done = False
        self.time0 = time.time()

        # ---- 发布/订阅 ----
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.create_subscription(Odometry, self.odom_topic, self.odom_callback, 10)
        self.timer = self.create_timer(0.02, self.control_loop)  # 50Hz

        self.get_logger().info(
            f"Rotate calib (fixed speed): target={self.target_deg:.0f}deg, "
            f"ang_speed={self.ang_speed:.2f} rad/s, timeout={self.timeout}s"
        )

    def odom_callback(self, msg):
        """读取里程计 yaw, 增量累加旋转角度(抗 wrap 跳变)。"""
        q = msg.pose.pose.orientation
        yaw = math.atan2(
            2.0 * (q.w * q.z + q.x * q.y),
            1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        )

        if self.done:
            return

        if self.prev_yaw is None:
            self.prev_yaw = yaw
            self.get_logger().info(f"Start yaw = {math.degrees(yaw):.2f}deg (odom)")
            return

        dyaw = yaw - self.prev_yaw
        dyaw = (dyaw + math.pi) % (2 * math.pi) - math.pi
        self.turned_rad += dyaw
        self.prev_yaw = yaw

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

        # 实时打印里程计角度
        self.get_logger().info(
            f"odom={math.degrees(self.turned_rad):.1f}deg / {self.target_deg:.0f}deg",
            throttle_duration_sec=0.5)

        # 到目标角停下
        if abs(self.turned_rad) >= abs(self.target_rad):
            self.get_logger().info(
                f"Reached target {self.target_deg:.0f}deg "
                f"(odom read {math.degrees(self.turned_rad):.1f}deg). Stopping.")
            self.publish_stop()
            self.print_result()
            self.done = True
            return

        # 固定角速度旋转
        twist = Twist()
        twist.linear.x = 0.0
        # 若转向相反, 把这里改成 -self.ang_speed
        twist.angular.z = self.ang_speed
        self.cmd_pub.publish(twist)

    def publish_stop(self):
        twist = Twist()
        twist.linear.x = 0.0
        twist.angular.z = 0.0
        for _ in range(10):
            self.cmd_pub.publish(twist)
            time.sleep(0.02)

    def print_result(self):
        measured_deg = math.degrees(self.turned_rad)
        elapsed = time.time() - self.time0
        self.get_logger().info("=" * 55)
        self.get_logger().info("ODOM ROTATE CALIB RESULT")
        self.get_logger().info(f"  Target rotation : {self.target_deg:.1f} deg")
        self.get_logger().info(f"  Fixed ang_speed : {self.ang_speed:.2f} rad/s")
        self.get_logger().info(f"  Elapsed         : {elapsed:.1f} s")
        self.get_logger().info(f"  Odom measured   : {measured_deg:.1f} deg")
        self.get_logger().info(f"  Error           : {self.target_deg - measured_deg:.1f} deg")
        self.get_logger().info(
            f"  >> 用卷尺/量角器实测机器人实际转角, 与 odom {measured_deg:.1f}deg 对比")
        self.get_logger().info("=" * 55)


def main(args=None):
    rclpy.init(args=args)
    node = OdomRotateCalibNode()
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
