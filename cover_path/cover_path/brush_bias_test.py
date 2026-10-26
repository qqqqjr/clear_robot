#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
刷盘角偏置测试节点 (直接读 odom, 不依赖 TF)
============================================
目的: 量化刷盘推力导致的机器人自转(角偏置)。

流程:
  1. 默认不发任何 cmd_vel (电机自由, 刷盘推力推机器人原地转圈)
  2. 订阅 /odom, 读取 twist.angular.z (实时角速度) 和 yaw
  3. 累计角位移, 计算平均角偏置 (rad/s), 作为后续前馈补偿依据

可选: --send 0.1 发送恒定线速度对比

用法:
  ros2 run cover_path brush_bias_test            # 静止测(不发速度)
  ros2 run cover_path brush_bias_test --send 0.1 # 前进测(发0.1m/s)
  ros2 run cover_path brush_bias_test --duration 10
"""
import math
import argparse

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry


class BrushBiasTest(Node):
    def __init__(self, send_v: float, duration: float, rate: float):
        super().__init__('brush_bias_test')
        self.send_v = send_v
        self.duration = duration
        self.rate = rate

        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self._odom_sub = self.create_subscription(Odometry, '/odom', self._odom_cb, 10)

        self._yaw = None
        self._w_now = 0.0
        self._last_print = -1
        self._start_yaw = None
        self._start_t = None
        self._last_yaw = None
        self._last_t = None
        self._total_dyaw = 0.0
        self._dt_total = 0.0
        self._samples = 0
        self._w_sum = 0.0

        self._period = 1.0 / rate
        self.get_logger().info(
            f"刷盘偏置测试(读odom): send_v={send_v}m/s, duration={duration}s")
        self.get_logger().info(
            "模式: " + ("前进测(发恒定速度)" if send_v > 0 else "静止测(不发速度)"))

        self._timer = self.create_timer(self._period, self._tick)
        self._t0 = self.get_clock().now()

    def _odom_cb(self, msg):
        q = msg.pose.pose.orientation
        self._yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                               1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        self._w_now = msg.twist.twist.angular.z

    def _tick(self):
        now = self.get_clock().now()
        elapsed = (now - self._t0).nanoseconds / 1e9

        if self._yaw is None:
            self.get_logger().info("odom未就绪, 等待...", throttle_duration_sec=1.0)
            return

        if self._start_yaw is None:
            self._start_yaw = self._yaw
            self._start_t = elapsed
            self._last_yaw = self._yaw
            self._last_t = elapsed

        # 累计角位移和角速度
        dyaw = self._yaw - self._last_yaw
        # 处理跨±π
        if dyaw > math.pi:
            dyaw -= 2 * math.pi
        elif dyaw < -math.pi:
            dyaw += 2 * math.pi
        dt = elapsed - self._last_t
        self._total_dyaw += dyaw
        self._dt_total += dt
        self._w_sum += self._w_now
        self._samples += 1

        # 每2秒打印
        sec = int(elapsed - self._start_t)
        if sec != self._last_print and sec % 2 == 0:
            self._last_print = sec
            self.get_logger().info(
                f"t={elapsed-self._start_t:5.1f}s yaw偏移={self._total_dyaw:+.3f} "
                f"实时w={self._w_now:+.3f} rad/s")

        self._last_yaw = self._yaw
        self._last_t = elapsed

        # 前进测: 发恒定速度
        if self.send_v > 0:
            tw = Twist()
            tw.linear.x = self.send_v
            self.cmd_pub.publish(tw)

        # 结束
        if elapsed >= self.duration:
            self._finish()
            self._timer.cancel()
            self.destroy_node()

    def _finish(self):
        if self._dt_total < 1e-6 or self._samples < 3:
            self.get_logger().info("样本不足, 无法计算")
            return
        avg_w = self._total_dyaw / self._dt_total          # 平均角偏置(基于yaw)
        avg_w2 = self._w_sum / self._samples               # 平均角偏置(基于twist)
        self.get_logger().info("=" * 50)
        self.get_logger().info("刷盘角偏置结果 (直接读odom):")
        self.get_logger().info(f"  总时间   : {self._dt_total:.2f}s")
        self.get_logger().info(f"  总角位移 : {math.degrees(self._total_dyaw):.1f}° "
                               f"({self._total_dyaw:+.3f} rad)")
        self.get_logger().info(f"  平均角偏置(yaw) : {avg_w:+.4f} rad/s "
                               f"({math.degrees(avg_w):.2f}°/s)")
        self.get_logger().info(f"  平均角偏置(twist): {avg_w2:+.4f} rad/s "
                               f"({math.degrees(avg_w2):.2f}°/s)")
        self.get_logger().info(f"  >> 前馈补偿: w_compensation = -({avg_w:+.4f}) "
                               f"(反向抵消)")
        self.get_logger().info("=" * 50)


def main(args=None):
    parser = argparse.ArgumentParser(description='刷盘角偏置测试(读odom)')
    parser.add_argument('--send', type=float, default=0.0, help='发送的线速度(0=静止测)')
    parser.add_argument('--duration', type=float, default=8.0, help='测试时长(秒)')
    parser.add_argument('--rate', type=float, default=20.0, help='采样频率(Hz)')
    args, _ = parser.parse_known_args()

    rclpy.init(args=None)
    node = BrushBiasTest(args.send, args.duration, args.rate)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
