#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
雷达噪点检测测试节点
======================
监听 /scan 话题，检测机器人前方 180° 范围内、半米内的"跳动噪点"，
打印噪点的角度和距离，用于后续剔除。

噪点特征：
  - 前方 180°（默认 -90° ~ +90°）
  - 距离很近（默认 < 0.5m）
  - 跳动（时有时无，不稳定）

用法：
  ros2 run serial_control scan_noise_detect_node --ros-args \
    -p scan_topic:=/scan \
    -p angle_range:=180.0 \
    -p max_range:=0.5 \
    -p window_size:=20

输出示例：
  [NOISE] angle=-23.4° dist=0.32m  (frame 5, 出现 12/20 次)
  表示在 -23.4°、0.32m 处检测到跳动噪点，20 帧里出现了 12 次
"""
import math
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from sensor_msgs.msg import LaserScan


class ScanNoiseDetectNode(Node):
    def __init__(self):
        super().__init__('scan_noise_detect_node')

        self.declare_parameter('scan_topic', '/scan')
        self.declare_parameter('angle_range', 180.0)  # 前方检测角度范围（度），±90°
        self.declare_parameter('max_range', 0.5)      # 检测最大距离（米）
        self.declare_parameter('window_size', 20)     # 跳动检测滑动窗口帧数

        self.scan_topic = self.get_parameter('scan_topic').value
        self.angle_range = self.get_parameter('angle_range').value
        self.max_range = self.get_parameter('max_range').value
        self.window_size = self.get_parameter('window_size').value

        # 前方 180° 对应的角度范围（弧度）
        self.half_angle = math.radians(self.angle_range) / 2.0

        # 每个扫描角度的"出现历史"（用于检测跳动）
        # 键：角度索引 i，值：deque 记录近 window_size 帧是否出现
        self.appear_history = {}

        # 雷达话题通常是 BEST_EFFORT（丢包不重传），必须用兼容的 QoS 才能收到数据
        qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=5,
        )
        self.sub = self.create_subscription(LaserScan, self.scan_topic, self.scan_callback, qos)

        self.get_logger().info(
            f"Scan noise detector started: topic={self.scan_topic}, "
            f"angle={self.angle_range}°(±{self.angle_range/2}°), "
            f"max_range={self.max_range}m, window={self.window_size}帧"
        )

    def scan_callback(self, msg):
        # 计算每个采样点对应的角度
        n = len(msg.ranges)
        appear_count = {}   # 本次帧中，该角度是否有噪点

        for i in range(n):
            angle = msg.angle_min + i * msg.angle_increment

            # 只检测前方 180° 范围（-90° ~ +90°）
            if abs(angle) > self.half_angle:
                continue

            dist = msg.ranges[i]

            # 无效数据跳过（inf / nan / 超过最大距离）
            if not math.isfinite(dist):
                continue
            if dist > self.max_range:
                continue

            # 记录该角度本次出现了噪点
            deg = math.degrees(angle)
            appear_count[i] = (deg, dist)

            # 记录历史
            if i not in self.appear_history:
                self.appear_history[i] = []
            self.appear_history[i].append(True)
            if len(self.appear_history[i]) > self.window_size:
                self.appear_history[i].pop(0)

        # 对没出现噪点的角度，也要更新历史（记录 False）
        for i in list(self.appear_history.keys()):
            if i not in appear_count:
                self.appear_history[i].append(False)
                if len(self.appear_history[i]) > self.window_size:
                    self.appear_history[i].pop(0)
                    # 超过窗口且无噪点，移除该角度的历史，避免无限增长
                    if not any(self.appear_history[i]):
                        del self.appear_history[i]

        # 打印当前帧检测到的噪点
        if appear_count:
            for i, (deg, dist) in appear_count.items():
                appear_times = sum(1 for v in self.appear_history[i] if v) if i in self.appear_history else 1
                total = len(self.appear_history[i]) if i in self.appear_history else 1
                self.get_logger().info(
                    f"[NOISE] angle={deg:+.1f}°  dist={dist:.3f}m  "
                    f"(本帧出现 {appear_times}/{total} 次跳动)"
                )


def main(args=None):
    rclpy.init(args=args)
    node = ScanNoiseDetectNode()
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
