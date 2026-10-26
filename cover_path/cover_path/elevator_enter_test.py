#!/usr/bin/env python3
"""进电梯测试节点 —— 模拟"到位信号已到, 执行进电梯流程"。

逻辑(和真实进梯一致, 去掉对电梯信号的依赖):
  启动即视为"电梯已到位+门已开"(模拟 set_signal(True,True)),
  然后执行进梯状态机:
    ENTER  → 直线前进(0.1 m/s), 用【里程计累积位移】+【雷达正前方距离】判断到位
    STOPPED → 已进到位, 停车

进到位判定(取先触发者):
  1) 里程计累积位移 >= enter_dist (默认 1.5m)
  2) 雷达正前方距离 < rear_wall_dist (默认 0.25m) 且已走大半(>=80%),
     兜底防走过头

雷达避障:
  正前方距离 < abort_dist (默认 0.30m) → 立即停车(保护), 进入 STOPPED
  侧向距离 < side_margin (默认 0.15m)  → 立即停车(防擦门框)

用法:
  ros2 run cover_path elevator_enter_test
  ros2 run cover_path elevator_enter_test --dist 1.5 --speed 0.1

注意:
  - 里程计话题默认 /odom, 可用 --odom 修改
  - 雷达话题默认 /scan, 可用 --scan 修改
  - 前进方向取 odom 位置增量(2D 欧氏距离), 不依赖 TF
"""
import math
import argparse

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan


class ElevatorEnterTest(Node):
    """模拟进电梯测试: 到位信号已到 → 直线进 → 靠里程计/雷达判断到位。"""

    ENTER = 1
    STOPPED = 2

    def __init__(self, dist: float, speed: float, odom_topic: str,
                 scan_topic: str):
        super().__init__('elevator_enter_test')

        # ---- 参数 ----
        self.enter_dist = dist            # 里程计要走的总距离(m)
        self.speed = speed                # 进梯线速度(m/s)
        self.rear_wall_dist = 0.25        # 雷达到后壁兜底距离(m)
        self.abort_dist = 0.30            # 雷达避障急停距离(m)
        self.side_margin = 0.15           # 侧向防擦余量(m)
        self.front_sector = math.radians(180.0 / 2.0)  # 正前扇区半角(±90°=共180°)
        self.timeout = 30.0               # 进梯总超时(s)

        # ---- 状态 ----
        self.state = self.ENTER
        self._has_odom = False
        self._has_scan = False
        self._scan_diag_done = False      # 雷达诊断只打印一帧
        self._prev_pos = None             # 上一次 odom 位置(用于累积位移)
        self._dist_traveled = 0.0         # 里程计累积位移(m)
        self._start_time = None           # 进入 ENTER 的时间
        self._front_min = float('inf')    # 正前方最近障碍
        self._left_min = float('inf')
        self._right_min = float('inf')
        self._last_log = None             # 上次日志时间(用于限频)

        # ---- 发布/订阅 ----
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self._odom_sub = self.create_subscription(
            Odometry, odom_topic, self._odom_cb, 10)
        self._scan_sub = self.create_subscription(
            LaserScan, scan_topic, self._scan_cb, 10)

        # ---- 控制定时器(20Hz) ----
        self._timer = self.create_timer(0.05, self._tick)

        self.get_logger().info(
            f'模拟进电梯: dist={self.enter_dist}m speed={self.speed}m/s '
            f'odom={odom_topic} scan={scan_topic}')
        self.get_logger().info(
            '到位信号已到(模拟 set_signal(True,True)), 开始进梯...')

    # ==================== 回调 ====================

    def _odom_cb(self, msg: Odometry):
        """读里程计位置, 累积行走距离。"""
        x = msg.pose.pose.position.x
        y = msg.pose.pose.position.y
        if self._prev_pos is not None:
            dx = x - self._prev_pos[0]
            dy = y - self._prev_pos[1]
            # 只用位移增量累加(不依赖方向)
            self._dist_traveled += math.hypot(dx, dy)
        self._prev_pos = (x, y)
        self._has_odom = True

    def _scan_cb(self, msg: LaserScan):
        """解析雷达: 正前方最近障碍 + 左右侧。"""
        if not msg.ranges:
            self.get_logger().warn('[scan] 收到空 ranges!')
            return
        n = len(msg.ranges)
        safe = msg.range_max * 0.95
        self._front_min = float('inf')
        self._left_min = float('inf')
        self._right_min = float('inf')
        valid_cnt = 0
        raw_min = float('inf')
        for i in range(n):
            r = msg.ranges[i]
            if 0.01 < r <= safe:
                valid_cnt += 1
                raw_min = min(raw_min, r)
            else:
                continue
            ang = msg.angle_min + i * msg.angle_increment
            if -self.front_sector <= ang <= self.front_sector:
                self._front_min = min(self._front_min, r)
            elif ang < -self.front_sector:
                self._left_min = min(self._left_min, r)
            elif ang > self.front_sector:
                self._right_min = min(self._right_min, r)
        self._has_scan = True
        # 诊断: 打印雷达基本信息(只打一帧, 避免刷屏)
        if self._scan_diag_done == False:
            self._scan_diag_done = True
            self.get_logger().info(
                f'[scan] n={n} valid={valid_cnt} range_max={msg.range_max:.2f} '
                f'angle=[{math.degrees(msg.angle_min):.0f}°, '
                f'{math.degrees(msg.angle_max):.0f}°] '
                f'front_sector=±{math.degrees(self.front_sector):.0f}° '
                f'raw_min={raw_min:.2f}m')

    # ==================== 主循环 ====================

    def _tick(self):
        now = self.get_clock().now().nanoseconds / 1e9
        if self._start_time is None:
            self._start_time = now

        if self.state == self.STOPPED:
            self._stop()
            if self._last_log is None or now - self._last_log > 2.0:
                self._last_log = now
                self.get_logger().info(
                    '进梯完成(已停), dist=%.2fm, 等待停止',
                    self._dist_traveled)
            return

        # ---- ENTER ----

        # 超时保护
        if now - self._start_time > self.timeout:
            self.get_logger().error('进梯超时, 停车')
            self._stop()
            self.state = self.STOPPED
            return

        # 雷达避障: 正前方太近(门关了/有障碍) 或 侧向擦框
        if self._has_scan and self._front_min < self.abort_dist:
            self.get_logger().warn(
                f'前方障碍 {self._front_min:.2f}m < {self.abort_dist}, 急停')
            self._stop()
            self.state = self.STOPPED
            return
        if self._has_scan and (
                self._left_min < self.side_margin or
                self._right_min < self.side_margin):
            self.get_logger().warn(
                f'侧向太近 L={self._left_min:.2f} R={self._right_min:.2f}, 急停')
            self._stop()
            self.state = self.STOPPED
            return

        # 到位判定: 里程计走满 或 (走了80%且雷达到后壁)
        reached = (self._dist_traveled >= self.enter_dist) or \
                  (self._dist_traveled >= self.enter_dist * 0.8 and
                   self._has_scan and self._front_min < self.rear_wall_dist)
        if reached:
            self._stop()
            self.get_logger().info(
                f'到位! dist={self._dist_traveled:.2f}m '
                f'(目标 {self.enter_dist}m), front={self._front_min:.2f}m → 停车')
            self.state = self.STOPPED
            return

        # 正常前进(直线, 不转)
        tw = Twist()
        tw.linear.x = self.speed
        self.cmd_pub.publish(tw)

        # 每 0.5s 打印进度(含避障诊断)
        if self._last_log is None or now - self._last_log > 0.5:
            self._last_log = now
            self.get_logger().info(
                f'前进中: dist={self._dist_traveled:.2f}/{self.enter_dist:.2f}m '
                f'has_scan={self._has_scan} '
                f'front={self._front_min:.2f}m '
                f'L={self._left_min:.2f}m R={self._right_min:.2f}m '
                f'(abort<{self.abort_dist})')

    def _stop(self):
        self.cmd_pub.publish(Twist())


def main(args=None):
    parser = argparse.ArgumentParser(description='进电梯测试节点')
    parser.add_argument('--dist', type=float, default=1.5, help='进梯距离(米)')
    parser.add_argument('--speed', type=float, default=0.1, help='进梯线速度(m/s)')
    parser.add_argument('--odom', type=str, default='/odom', help='里程计话题')
    parser.add_argument('--scan', type=str, default='/scan', help='雷达话题')
    args_, _ = parser.parse_known_args()

    rclpy.init(args=None)
    node = ElevatorEnterTest(args_.dist, args_.speed, args_.odom, args_.scan)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
