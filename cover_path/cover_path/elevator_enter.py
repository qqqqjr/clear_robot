#!/usr/bin/env python3
"""进电梯控制模块 —— 负责"电梯口对齐后 → 直线进轿厢 → 停到位"这一段。

职责范围(仅进电梯, 呼梯/选层/出梯/调度由外部其他模块负责):
  WAIT_DOOR: 等待电梯"到位+开门"信号, 未到位则原地等待
  ENTER:     直线慢速进入轿厢, 边走边检测到位/急停
  STOPPED:   已进入轿厢, 停稳保持朝向, 等待电梯关门(不做任何移动)

进到位判定(二选一, 取先触发者):
  1) 编码器累积行走距离 >= enter_dist(预设门→停靠点距离)
  2) 激光到轿厢后壁(或前向障碍)距离 < rear_wall_dist(兜底, 防走过头撞后壁)

急停条件(进梯过程中实时检测, 任一满足立即停车):
  - 前向激光距离突然变近(电梯门开始关闭 / 有人挡路) < abort_dist
  - 侧向(左右)距离 < side_margin(防擦门框)

安全原则(针对差速洗地机器人):
  - 全程直线前进, 【不旋转】—— 差速车原地转身会甩尾, 轿厢内严禁转身
  - 慢速: enter_speed 建议 0.10~0.15 m/s, 保证门缝突变时来得及刹住
  - 门开始关(前向距离骤减) → 立即急停, 不硬闯

对外接口:
  通过 Action 或 Service 触发, 由调用方(调度/桥接)在"机器人已到电梯口、
  车头垂直门缝"后调用本模块。
  也可扩展为订阅电梯信号话题自动触发(见 __main__ 示例)。

用法(集成示例):
    from cover_path.elevator_enter import ElevatorEnter
    ent = ElevatorEnter(...)
    ent.start()   # 启动进梯流程(阻塞, 返回是否成功进到位)
"""
import math

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool as BoolMsg


class ElevatorEnter(Node):
    """进电梯状态机: 等待开门 → 直线进 → 停到位。"""

    WAIT_DOOR = 0
    ENTER = 1
    STOPPED = 2
    DONE = 3

    def __init__(
        self,
        cmd_vel_topic: str = '/cmd_vel',
        scan_topic: str = '/scan',
        door_open_topic: str = '/elevator/door_open',
        arrived_topic: str = '/elevator/arrived',
    ):
        super().__init__('elevator_enter')

        # ---------- 参数 ----------
        self.declare_parameter('enter_dist', 1.2)       # 门→轿厢停靠点预设距离(m)
        self.declare_parameter('enter_speed', 0.12)     # 进梯速度(m/s)
        self.declare_parameter('rear_wall_dist', 0.25)  # 到后壁兜底距离(m)
        self.declare_parameter('abort_dist', 0.25)      # 前向突变急停距离(m)
        self.declare_parameter('side_margin', 0.15)     # 侧向最小余量(m)
        self.declare_parameter('front_sector_deg', 80.0)  # 前向检测扇区半角(度)
        self.declare_parameter('timeout', 15.0)         # 进梯总超时(秒)
        self.declare_parameter('door_wait_timeout', 60.0)  # 等待开门超时(秒)
        self.declare_parameter('stop_tol', 0.02)        # 停稳判定速度阈值(m/s)

        self.enter_dist = self.get_parameter('enter_dist').value
        self.enter_speed = self.get_parameter('enter_speed').value
        self.rear_wall_dist = self.get_parameter('rear_wall_dist').value
        self.abort_dist = self.get_parameter('abort_dist').value
        self.side_margin = self.get_parameter('side_margin').value
        self.front_sector = math.radians(
            self.get_parameter('front_sector_deg').value / 2.0)
        self.timeout = self.get_parameter('timeout').value
        self.door_wait_timeout = self.get_parameter('door_wait_timeout').value
        self.stop_tol = self.get_parameter('stop_tol').value

        # ---------- 状态 ----------
        self.state = self.WAIT_DOOR
        self.door_open = False      # 电梯门已开信号
        self.arrived = False        # 电梯到位信号
        self._front_min = float('inf')   # 前向最近障碍
        self._left_min = float('inf')    # 左侧最近障碍
        self._right_min = float('inf')   # 右侧最近障碍
        self._has_scan = False
        self._state_enter_time = None    # 当前状态进入时间(用于超时)

        # 编码器累积距离(需要外部提供 odom 或由调用方注入)
        self._dist_traveled = 0.0

        # ---------- 发布/订阅 ----------
        self.cmd_pub = self.create_publisher(Twist, cmd_vel_topic, 10)
        # 门/到位信号: 订阅话题(若类型不匹配/话题缺失, 可改用外部 set_signal())
        self._door_sub = self.create_subscription(
            BoolMsg, door_open_topic, self._on_door, 10)
        self._arrived_sub = self.create_subscription(
            BoolMsg, arrived_topic, self._on_arrived, 10)
        # 雷达
        self._scan_sub = self.create_subscription(
            LaserScan, scan_topic, self._on_scan, 10)

    # ==================== 外部接口 ====================

    def set_signal(self, arrived: bool, door_open: bool):
        """外部注入电梯到位/开门信号(当不订阅话题时使用)。"""
        self.arrived = arrived
        self.door_open = door_open

    def set_odom_distance(self, dist: float):
        """外部注入累计行走距离(进梯距离用, 通常由 odom 提供)。"""
        self._dist_traveled = dist

    def reset(self):
        """复位状态机, 准备新一轮进梯。"""
        self.state = self.WAIT_DOOR
        self._dist_traveled = 0.0
        self._state_enter_time = None

    # ==================== 回调 ====================

    def _on_door(self, msg):
        self.door_open = bool(msg.data)

    def _on_arrived(self, msg):
        self.arrived = bool(msg.data)

    def _on_scan(self, msg: LaserScan):
        """解析雷达: 前向最近障碍 + 左右侧最近障碍(用于进梯/防夹)。"""
        if not msg.ranges:
            return
        n = len(msg.ranges)
        safe = msg.range_max * 0.95
        self._front_min = float('inf')
        self._left_min = float('inf')
        self._right_min = float('inf')
        for i in range(n):
            r = msg.ranges[i]
            if not (0.01 < r <= safe):
                continue
            ang = msg.angle_min + i * msg.angle_increment
            if -self.front_sector <= ang <= self.front_sector:
                self._front_min = min(self._front_min, r)
            elif ang < -self.front_sector:
                self._left_min = min(self._left_min, r)
            elif ang > self.front_sector:
                self._right_min = min(self._right_min, r)
        self._has_scan = True

    # ==================== 主状态机 ====================

    def step(self) -> int:
        """推进一帧状态机, 返回当前状态。

        需在定时器中周期性调用(如 20Hz)。返回新状态。
        """
        now = self.get_clock().now().nanoseconds / 1e9  # 秒
        if self.state == self.WAIT_DOOR:
            # 等待开门+到位信号
            if self.arrived and self.door_open:
                self._state_enter_time = now
                self.state = self.ENTER
                self.get_logger().info('Elevator arrived & door open → ENTER')
            else:
                self._stop()   # 未开门, 原地等待(不发速度)
                # 等待超时保护(首次进入 WAIT_DOOR 时记录时间)
                if self._state_enter_time is None:
                    self._state_enter_time = now
                elif now - self._state_enter_time > self.door_wait_timeout:
                    self.get_logger().error('Door open wait timeout')
                    self.state = self.DONE
            return self.state

        if self.state == self.ENTER:
            # 进梯超时保护
            if now - self._state_enter_time > self.timeout:
                self.get_logger().error('Enter timeout, stopping')
                self._stop()
                self.state = self.STOPPED
                return self.state

            # 急停: 前向突变(门开始关/有人) 或 侧向太近(擦门框)
            if self._has_scan and self._front_min < self.abort_dist:
                self.get_logger().warn(
                    f'Front obstacle {self._front_min:.2f}m < {self.abort_dist}, abort')
                self._stop()
                self.state = self.STOPPED
                return self.state
            if self._has_scan and \
                    (self._left_min < self.side_margin or
                     self._right_min < self.side_margin):
                self.get_logger().warn(
                    f'Side too close L={self._left_min:.2f} R={self._right_min:.2f}, abort')
                self._stop()
                self.state = self.STOPPED
                return self.state

            # ---- 到位判定: 【编码器走距为主】, 激光仅作兜底确认 ----
            # 为什么编码器为主: 轿厢内可能有人/反光差(金属镜面), 激光测距不可靠。
            #   - 有人站在前面 → _front_min 被人挡住变小, 若直接用激光判"到后壁"会
            #     让机器人提前停(没走到位)。
            #   - 金属/镜面/深色 → 激光反射差返回 inf, 激光判据永远不触发, 只能靠编码器。
            # 因此: 只有编码器走满 enter_dist 才算真正到位;
            #       激光"前向<rear_wall"仅作为"已走大半(>=80%)后的兜底", 防止编码器漂移/打滑。
            reached = (self._dist_traveled >= self.enter_dist) or \
                      (self._dist_traveled >= self.enter_dist * 0.8 and
                       self._has_scan and self._front_min < self.rear_wall_dist)
            if reached:
                self._stop()
                self.get_logger().info(
                    f'Entered: dist={self._dist_traveled:.2f}m, '
                    f'front={self._front_min:.2f}m → STOPPED')
                self.state = self.STOPPED
                return self.state

            # 正常前进(直线, 不转)
            twist = Twist()
            twist.linear.x = self.enter_speed
            self.cmd_pub.publish(twist)
            return self.state

        if self.state == self.STOPPED:
            # 已进到位: 保持静止(不转身), 等外部接管/电梯关门
            self._stop()
            return self.state

        return self.state

    def _stop(self):
        self.cmd_pub.publish(Twist())

    def is_done(self) -> bool:
        return self.state == self.STOPPED


def main(args=None):
    """独立运行示例: 手动用 set_signal 模拟电梯信号, 周期性驱动状态机。"""
    import time
    rclpy.init(args=args)
    ent = ElevatorEnter()
    # 手动模拟: 门开+到位 → 走一段距离到位
    ent.set_signal(True, True)
    dist = 0.0
    try:
        while rclpy.ok() and not ent.is_done():
            dt = 0.05
            dist += 0.12 * dt   # 模拟以 0.12m/s 前进
            ent.set_odom_distance(dist)
            ent.step()
            time.sleep(dt)
        print('Enter finished, state =', ent.state)
    finally:
        ent.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
