#!/usr/bin/env python3
"""Pure Pursuit 局部路径跟踪节点 —— Action Server 版。

通过 TF (map→base_footprint) 获取机器人位姿。
路径由客户端通过 Action goal (/track_path) 传入：
  网页/前端 → 调 /compute_cover_path service 拿到弓形覆盖路径
           → 作为 TrackPath.action 的 goal 发给本节点
  本节点 → 可选 Nav2 导航到起点 → 对齐方向 → Pure Pursuit 跟踪
        → 全程通过 feedback 回报进度（阶段/百分比/剩余距离/是否被障碍物阻塞）

状态机:
  IDLE              → 等待 goal
  NAVIGATING_START  → Nav2 导航到起点
  ORIENTING         → 原地旋转对齐
  TRACKING          → Pure Pursuit
  DONE              → 到达终点

用法:
    ros2 run cover_path path_tracker
"""
import math
import threading
from typing import Tuple, List, Optional

import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient, ActionServer, CancelResponse, GoalResponse
from rclpy.action.server import ServerGoalHandle
from rclpy.executors import MultiThreadedExecutor
from rclpy.qos import QoSProfile, ReliabilityPolicy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import Twist, Quaternion, Point
from sensor_msgs.msg import LaserScan, Range
from std_msgs.msg import String
from visualization_msgs.msg import Marker
from tf2_ros import Buffer, TransformListener, TransformException
from nav2_msgs.action import NavigateToPose

from cover_path_interfaces.action import TrackPath


class PurePursuitTracker(Node):
    """Pure Pursuit 跟踪器（Action Server）。"""

    IDLE = 0
    NAVIGATING_START = 1
    ORIENTING = 2
    TRACKING = 3
    DONE = 4

    def __init__(self):
        super().__init__('path_tracker')

        # ---------- 参数 ----------
        self.declare_parameter('lookahead_distance', 0.5)
        self.declare_parameter('lookahead_min', 0.2)
        self.declare_parameter('angular_smooth', 0.4)
        self.declare_parameter('turn_speed_ratio', 0.7)
        self.declare_parameter('max_linear_speed', 0.25)
        self.declare_parameter('max_angular_speed', 1.0)
        self.declare_parameter('goal_tolerance', 0.15)
        self.declare_parameter('safety_distance', 0.12)
        self.declare_parameter('enable_safety_stop', True)
        # ---- 简单避障 (减速 + 转向绕行, 默认关闭) ----
        self.declare_parameter('enable_avoid', False)      # 总开关
        self.declare_parameter('avoid_decel_dist', 0.5)    # 前方障碍物<此距离开始减速
        self.declare_parameter('avoid_stop_dist', 0.18)    # 前方障碍物<此距离停车
        self.declare_parameter('avoid_w', 0.4)             # 绕行角速度上限(rad/s)
        self.declare_parameter('avoid_hold_time', 2.0)     # 急停后先停稳多久(秒)再扫描绕行方向
        self.declare_parameter('avoid_scan_range', 1.4)    # 绕行方向扫描扇区半角(rad, ±80°)
        self.declare_parameter('avoid_clear_dist', 0.4)    # 某侧无障碍=该侧最小距离>此值
        self.declare_parameter('avoid_turn_angle', 0.7)    # 转向到选定方向的角容差(rad)
        self.declare_parameter('avoid_move_dist', 0.5)     # 绕行前进距离(m), 走完才交还跟随
        self.declare_parameter('avoid_move_v', 0.12)       # 绕行前进速度(m/s)
        self.declare_parameter('avoid_max_tries', 3)       # 绕行尝试次数上限, 超限放弃避障交还跟随(防无限套娃偏离)
        self.declare_parameter('ultrasonic_left_topic', '/ultrasonic/left')
        self.declare_parameter('ultrasonic_right_topic', '/ultrasonic/right')
        self.declare_parameter('enable_ultrasonic', False)   # 开关: 是否订阅两侧超声波(不必要可关闭)
        # 超声波防撞距离(米): 任一侧超声波距离 < 此值 → 立即停车并【阻止避障转身】。
        # 差速机器人原地旋转时, 尾部(超声波方向)会向外甩, 离墙太近转体会撞墙,
        # 因此超声波近距时宁可不避障、原地等, 也不转身。
        self.declare_parameter('avoid_ultra_stop_dist', 0.25)
        self.declare_parameter('control_rate', 20.0)
        self.declare_parameter('cmd_vel_topic', '/cmd_vel')
        self.declare_parameter('action_name', '/track_path')
        self.declare_parameter('map_frame', 'map')
        # ---- 过弯限速参数 (调参用) ----
        self.declare_parameter('turn_lookahead_mult', 2.0)  # 前方曲率扫描距离 = lookahead × 此值
        self.declare_parameter('turn_curv_thresh', 0.5)     # 前方曲率超过此值=有明显弯道
        self.declare_parameter('turn_speed_limit', 0.35)     # 弯道限速比例 (相对 max_v)
        self.declare_parameter('approach_decel_mult', 1.5)  # 接近终点减速范围 = lookahead × 此值
        self.declare_parameter('approach_min_ratio', 0.2)   # 接近终点最低速度比例
        self.declare_parameter('v_min', 0.05)              # 保底最低线速度(m/s), 锐角弯也不停
        self.declare_parameter('k_cap', 5.0)               # 最大曲率上限, 避免锐角曲率∞→速度0
        # ---- 弯道出口前视钳位 (方案A) ----
        self.declare_parameter('turn_exit_hold_ratio', 0.8)   # 出弯后前视拖在出口后 la×此值
        self.declare_parameter('turn_incurve_hold_ratio', 0.3)  # 弯内前视不超过出口后 la×此值
        # ---- 弯道内转向增益 ----
        self.declare_parameter('turn_steer_gain', 1.3)        # 弯道内转向乘此增益(>1增强转向, 贴弯更紧)
        # ---- 急弯原地旋转 (差速小车可原地转, 急转时停车转向, 避免带速甩外) ----
        self.declare_parameter('enable_spin', False)          # 开关: 是否启用急弯原地旋转(默认关闭)
        self.declare_parameter('spin_curv_thresh', 3.0)       # 曲率超过此值=急弯段(候选)
        self.declare_parameter('spin_min_turn_deg', 120.0)    # 仅需转角>此角度(锐角/掉头)才原地转
        self.declare_parameter('spin_trigger_dist', 0.35)     # 弯道入口距机器人弧长<=此值才触发(避免提前转)
        self.declare_parameter('spin_yaw_tol', 0.15)          # 原地旋转对齐容差(rad), 转够角度就恢复前进
        self.declare_parameter('spin_timeout', 2.0)           # 原地旋转超时(秒), 超时强制恢复前进(防无限转)
        self.declare_parameter('spin_max_turn', 3.2)          # 原地旋转累计角度上限(rad), 超限放弃旋转
        # ---- Stanley 控制参数 ----
        self.declare_parameter('control_mode', 'pure_pursuit')  # stanley / pure_pursuit
        self.declare_parameter('stanley_gain', 3.0)        # 横向误差增益 k_e
        self.declare_parameter('stanley_kw', 2.5)          # 角速度增益(差速小车标定)
        self.declare_parameter('stanley_max_steer', 1.2)   # 前轮转角限幅(rad)

        self.lookahead = self.get_parameter('lookahead_distance').value
        self.lookahead_min = self.get_parameter('lookahead_min').value
        self.angular_smooth = self.get_parameter('angular_smooth').value
        self.turn_speed_ratio = self.get_parameter('turn_speed_ratio').value
        self.turn_lookahead_mult = self.get_parameter('turn_lookahead_mult').value
        self.turn_curv_thresh = self.get_parameter('turn_curv_thresh').value
        self.turn_speed_limit = self.get_parameter('turn_speed_limit').value
        self.approach_decel_mult = self.get_parameter('approach_decel_mult').value
        self.approach_min_ratio = self.get_parameter('approach_min_ratio').value
        self.v_min = self.get_parameter('v_min').value
        self.k_cap = self.get_parameter('k_cap').value
        self.turn_exit_hold_ratio = self.get_parameter('turn_exit_hold_ratio').value
        self.turn_incurve_hold_ratio = self.get_parameter('turn_incurve_hold_ratio').value
        self.turn_steer_gain = self.get_parameter('turn_steer_gain').value
        self.enable_spin = self.get_parameter('enable_spin').value
        self.spin_curv_thresh = self.get_parameter('spin_curv_thresh').value
        self.spin_min_turn_deg = self.get_parameter('spin_min_turn_deg').value
        self.spin_trigger_dist = self.get_parameter('spin_trigger_dist').value
        self.spin_yaw_tol = self.get_parameter('spin_yaw_tol').value
        self.spin_timeout = self.get_parameter('spin_timeout').value
        self.spin_max_turn = self.get_parameter('spin_max_turn').value
        self.control_mode = self.get_parameter('control_mode').value
        self.stanley_gain = self.get_parameter('stanley_gain').value
        self.stanley_kw = self.get_parameter('stanley_kw').value
        self.stanley_max_steer = self.get_parameter('stanley_max_steer').value
        self._prev_w: float = 0.0
        self.max_v = self.get_parameter('max_linear_speed').value
        self.max_w = self.get_parameter('max_angular_speed').value
        self.goal_tol = self.get_parameter('goal_tolerance').value
        self.safety_dist = self.get_parameter('safety_distance').value
        self.safety_enabled = self.get_parameter('enable_safety_stop').value
        self.enable_avoid = self.get_parameter('enable_avoid').value
        self.avoid_decel_dist = self.get_parameter('avoid_decel_dist').value
        self.avoid_stop_dist = self.get_parameter('avoid_stop_dist').value
        self.avoid_w = self.get_parameter('avoid_w').value
        self.avoid_hold_time = self.get_parameter('avoid_hold_time').value
        self.avoid_scan_range = self.get_parameter('avoid_scan_range').value
        self.avoid_clear_dist = self.get_parameter('avoid_clear_dist').value
        self.avoid_turn_angle = self.get_parameter('avoid_turn_angle').value
        self.avoid_move_dist = self.get_parameter('avoid_move_dist').value
        self.avoid_move_v = self.get_parameter('avoid_move_v').value
        self.avoid_max_tries = self.get_parameter('avoid_max_tries').value
        self.enable_ultrasonic = self.get_parameter('enable_ultrasonic').value
        self.avoid_ultra_stop_dist = self.get_parameter('avoid_ultra_stop_dist').value
        self.map_frame = self.get_parameter('map_frame').value
        self.action_name = self.get_parameter('action_name').value

        # ---------- TF (map→base_footprint, AMCL 提供) ----------
        self._tf_buffer = Buffer()
        self._tf_listener = TransformListener(self._tf_buffer, self)

        # ---------- 状态 ----------
        self.path_pts: List[Tuple[float, float]] = []
        self.path_yaws: List[float] = []
        self.path_s: List[float] = []         # 弧长累积数组
        self.current_closest_idx: int = 0
        self.state: int = self.IDLE

        self.robot_x: float = 0.0
        self.robot_y: float = 0.0
        self.robot_yaw: float = 0.0
        self.has_pose: bool = False

        self.obstacle_detected: bool = False

        # ---- 简单避障状态机 (先急停→停稳→选方向→转向→前进→交还跟随) ----
        self.obstacle_dist: float = float('inf')  # 前方最近障碍物距离
        self.obstacle_side: int = 0                # -1=左前有障碍, +1=右前有障碍, 0=无/正前
        self._avoid_phase: str = ''                # '', 'stop_wait', 'pick_side', 'turn', 'move'
        self._avoid_phase_t0 = None                # 当前阶段开始时间
        self._avoid_turn_dir: int = 1              # 选定绕行方向(+1=左转, -1=右转)
        self._avoid_start_yaw = 0.0                # 转向阶段的起始航向
        self._avoid_move_start = None              # (x,y) 绕行前进起始位置
        # 最近一次扫描的左右扇区最小距离(用于选绕行方向)
        self._scan_left_min = float('inf')
        self._scan_right_min = float('inf')
        self._avoid_try_count: int = 0   # 绕行尝试次数, 达到 avoid_max_tries 后不再绕行, 只雷达急停
        # 两侧超声波距离缓存 (Range 消息, max_range 表示无目标)
        self._ultrasonic_left = float('inf')
        self._ultrasonic_right = float('inf')
        self._ultrasonic_left_valid = False
        self._ultrasonic_right_valid = False
        # 超声波防撞标志: 任一侧超声波距离 < avoid_ultra_stop_dist → True
        # 作用: 立即停车 + 阻止避障转身(差速旋转时尾部甩出会撞墙)
        self._ultra_blocked: bool = False

        # 急弯原地旋转迟滞: 退出旋转时的弧长, closest_s 超过它才允许再次旋转,
        # 避免"转一下→走一点→又检测到同一弯→又转"的反复抖动
        self._spin_exit_s: float = -1.0
        # 急弯旋转状态: 起始航向/时间/是否在旋转(用于超时保护, 避免无限转)
        self._spin_start_yaw: float = 0.0
        self._spin_start_time = None
        self._spin_start_s: float = -1.0

        # 当前正在执行的 goal handle（供 cancel / feedback）
        self._goal_handle: Optional[ServerGoalHandle] = None
        # 任务结束标志与结果（由控制循环写，execute_callback 等待）
        self._task_done: bool = False
        self._task_result: Optional[TrackPath.Result] = None
        self._task_start_clock = None
        self._task_event = threading.Event()
        # 取消请求标志：_cancel_callback 置 True，execute_callback 检测到即退出
        self._cancel_requested: bool = False

        # Nav2 action client
        self._nav_client = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self._nav_goal_active: bool = False
        self._nav_result: bool = False
        self._nav_done: bool = False
        self._current_nav_goal_handle = None

        # ---------- 订阅 / 发布 ----------
        if self.safety_enabled:
            self.scan_sub = self.create_subscription(
                LaserScan, '/scan', self._on_scan,
                QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT),
            )
            # 两侧超声波(可开关): 补足雷达(仅前方)看不到的侧向障碍, 用于绕行选方向。
            # enable_ultrasonic=False 时不订阅, 省资源; 避障选方向退回纯激光。
            if self.enable_ultrasonic:
                self.ultra_left_sub = self.create_subscription(
                    Range, self.get_parameter('ultrasonic_left_topic').value,
                    self._on_ultrasonic_left, 10)
                self.ultra_right_sub = self.create_subscription(
                    Range, self.get_parameter('ultrasonic_right_topic').value,
                    self._on_ultrasonic_right, 10)
        self.cmd_pub = self.create_publisher(
            Twist, self.get_parameter('cmd_vel_topic').value, 10)
        self.status_pub = self.create_publisher(String, '/tracker_status', 10)
        # 调试可视化: 前视点/最近点/路径 marker (RViz 订阅 /waypoints)
        self.debug_pub = self.create_publisher(Marker, '/waypoints', 10)

        # ---------- Action Server ----------
        self._action_server = ActionServer(
            self,
            TrackPath,
            self.action_name,
            execute_callback=self._execute_callback,
            goal_callback=self._goal_callback,
            cancel_callback=self._cancel_callback,
        )

        # ---------- 主定时器（仅驱动状态机推进，不再从订阅取路径） ----------
        dt = 1.0 / self.get_parameter('control_rate').value
        self._timer = self.create_timer(dt, self._control_loop)

        self.get_logger().info(
            f'PurePursuitTracker(Action) ready: action={self.action_name}, '
            f'lookahead={self.lookahead:.2f}m, max_v={self.max_v:.2f}, '
            f'max_w={self.max_w:.2f}')

    # ==================== Action Server 回调 ====================

    def _goal_callback(self, goal_request: TrackPath.Goal) -> GoalResponse:
        """接受所有 goal（抢占模式）。

        返回 ACCEPT 后，若已有 active goal，ROS2 会自动 preempt 旧 goal
        （旧 execute_callback 检测到 is_active=False 而 abort 退出），
        然后执行新 goal。这样"发布新路径即抢占旧任务"由 action 框架保证，
        避免桥接侧"取消→立即重发"时序导致的 REJECT 竞态。
        """
        return GoalResponse.ACCEPT

    def _cancel_callback(self, goal_handle: ServerGoalHandle) -> CancelResponse:
        """接受取消：停 cmd_vel，返回 ACCEPT 让 execute_callback 退出。

        若正处于【导航到起点】阶段(NAVIGATING_START), 会主动 cancel Nav2
        导航目标, 让机器人真正停下来——否则 Nav2 会继续往起点导航, 机器人
        不会原地停下(这是"中途退出停不下来"的根因)。
        其他阶段只停 cmd_vel, 让 execute_callback 循环检测 is_active=False 后退出。
        """
        self.get_logger().info('Cancel requested for tracking task')
        self._cancel_requested = True
        self._stop()

        # 导航阶段: 主动取消 Nav2 导航目标, 让 Nav2 平滑停下
        if self.state == self.NAVIGATING_START and \
                self._current_nav_goal_handle is not None:
            try:
                cancel_fut = self._current_nav_goal_handle.cancel_goal_async()
                cancel_fut.add_done_callback(self._nav_cancel_done_cb)
                self.get_logger().info('Cancelling Nav2 navigation goal')
            except Exception as e:
                self.get_logger().warn(
                    f'Failed to cancel Nav2 goal: {e}')

        # 主动唤醒 execute_callback 的等待循环，让它尽快检测到取消并退出，
        # 否则新任务无法发出（依赖旧 execute 退出后 bridge 才 flush 新 goal）。
        self._task_event.set()
        return CancelResponse.ACCEPT

    def _execute_callback(self, goal_handle: ServerGoalHandle):
        """Action 主执行：路径校验 → (可选)Nav2→起点 → 对齐 → 跟踪。"""
        goal: TrackPath.Goal = goal_handle.request
        # 抢占模式下可能多个 execute 先后运行，_goal_handle 始终指向最新一个。
        # 因此清理时用 _release_goal 做"仅清自己的 handle"保护，避免旧任务误清新任务。
        self._goal_handle = goal_handle

        if not goal.path.poses:
            result = TrackPath.Result()
            result.success = False
            result.message = 'Empty path in goal'
            result.elapsed_seconds = 0.0
            goal_handle.abort(result)
            self._release_goal(goal_handle)
            return result

        # ---------- 加载路径（与旧 _on_path 相同逻辑） ----------
        self.path_pts = [(p.pose.position.x, p.pose.position.y)
                         for p in goal.path.poses]
        self._spin_exit_s = -1.0   # 新任务重置急弯旋转迟滞
        n_pts = len(self.path_pts)
        # 用相邻点几何方向重算切线 yaw（不依赖 orientation 字段）
        self.path_yaws = [0.0] * n_pts
        for i in range(n_pts):
            if i < n_pts - 1:
                dx = self.path_pts[i + 1][0] - self.path_pts[i][0]
                dy = self.path_pts[i + 1][1] - self.path_pts[i][1]
            else:  # 末点用前一点方向
                dx = self.path_pts[i][0] - self.path_pts[i - 1][0]
                dy = self.path_pts[i][1] - self.path_pts[i - 1][1]
            self.path_yaws[i] = math.atan2(dy, dx)
        # 弧长数组
        self.path_s = [0.0]
        for i in range(1, len(self.path_pts)):
            px, py = self.path_pts[i - 1]
            cx, cy = self.path_pts[i]
            self.path_s.append(self.path_s[-1] +
                               math.hypot(cx - px, cy - py))
        self.current_closest_idx = 0
        self.state = self.NAVIGATING_START if goal.navigate_to_start else self.ORIENTING

        # 等待 TF 就绪
        if not self._wait_for_tf():
            result = TrackPath.Result()
            result.success = False
            result.message = 'TF (map->base) not available'
            result.elapsed_seconds = 0.0
            goal_handle.abort(result)
            self._release_goal(goal_handle)
            return result

        self.get_logger().info(
            f'Received path: {len(self.path_pts)} pts, {self.path_s[-1]:.2f} m, '
            f'navigate_to_start={goal.navigate_to_start}')

        if goal.navigate_to_start:
            self._send_nav2_goal()

        # 主状态机由定时器 _control_loop 驱动（线程安全：ActionServer 运行在独立线程，
        # 与定时器/订阅回调分属不同线程。共享 state 用简单赋值即可，控制逻辑幂等）。
        self._task_start_clock = self.get_clock().now()
        self._task_done = False
        self._task_result = None
        self._task_event.clear()
        self._cancel_requested = False

        # 阻塞等待任务完成（控制循环在 executor 的定时器线程里推进状态机，
        # 完成后调用 _finish → 置 event）。期间持续响应取消。
        while rclpy.ok() and not self._task_done and not self._cancel_requested:
            if not goal_handle.is_active:
                self.get_logger().info('Goal no longer active, stopping')
                self._stop()
                # 不手动 cancel Nav2：新任务的 Nav2 goal 会抢占覆盖旧目标。
                result = TrackPath.Result()
                result.success = False
                result.message = 'Cancelled by client'
                result.elapsed_seconds = 0.0
                goal_handle.abort(result)
                self._release_goal(goal_handle)
                return result
            # 事件等待：让出 CPU，给 executor 其他线程（定时器/订阅）运行机会
            self._task_event.wait(timeout=0.1)

        # 因取消请求退出循环（_cancel_requested=True）
        if self._cancel_requested and not self._task_done:
            self.get_logger().info('Cancel flag set, aborting task')
            self._stop()
            result = TrackPath.Result()
            result.success = False
            result.message = 'Cancelled by client'
            result.elapsed_seconds = 0.0
            goal_handle.abort(result)
            self._release_goal(goal_handle)
            return result

        self._release_goal(goal_handle)
        if self._task_result is None:
            self._task_result = TrackPath.Result()
            self._task_result.success = False
            self._task_result.message = 'Task ended without result'
        return self._task_result

    # ==================== 控制循环（定时器回调，单线程推进） ====================

    def _control_loop(self):
        """状态机主循环。旧版从订阅取路径启动；现在仅在 _execute_callback 激活时运行。

        关键：没有活跃跟踪任务时【不发布任何 cmd_vel】，把控制权让给其他节点
        （遥控、应急、其他任务）。只有本节点正在跟踪时才对 cmd_vel 有发言权。
        """
        # 没有 active goal / 路径未加载 → 完全不碰 cmd_vel，让出控制权
        if self._goal_handle is None or not self.path_pts:
            return

        # AMCL 给的 map 帧位姿
        self._update_pose_from_tf()
        if not self.has_pose:
            return

        if self.state == self.NAVIGATING_START:
            if self._nav_done and self._nav_result:
                self.state = self.ORIENTING
                self.get_logger().info('Nav2 reached start → ORIENTING')
            elif self._nav_done and not self._nav_result:
                self.get_logger().error('Nav2 failed to reach start!')
                self._finish(success=False, message='Nav2 failed to reach start')
                return
            else:
                self._publish_feedback('NAVIGATING')
            return

        if self.state == self.ORIENTING:
            self._do_orienting()
            return

        # ---- 超声波防撞(最高优先级, 独立于雷达避障) ----
        # 差速机器人原地旋转时尾部(超声波方向)向外甩, 任一侧超声波近距会撞墙。
        # 因此: 只要超声波近距 → 立即停车, 且【中断避障状态机/阻止转身】,
        # 直到超声波侧恢复安全距离才允许继续(交还跟随或重新避障)。
        if self._ultra_blocked:
            self._stop()
            # 中断任何进行中的避障(尤其 turn 阶段, 防止转身甩尾撞墙)
            self._avoid_phase = ''
            self._avoid_phase_t0 = None
            self._publish_feedback('TRACKING', blocked=True)
            return

        # ---- 避障状态机: 一旦进入避障就持续执行, 直到走完绕行距离才交还跟随 ----
        if self._avoid_phase != '':
            self._do_avoid()
            return
        if self.enable_avoid and self.safety_enabled and self.obstacle_detected:
            # 检测到障碍 → 进入避障(新一轮, 重置计数)
            self._avoid_try_count = 0
            self._enter_avoid()
            self._do_avoid()
            self._publish_feedback('TRACKING', blocked=True)
            return

        if self.state == self.TRACKING:
            self._do_tracking()
        elif self.state == self.DONE:
            self._stop()

    # ==================== 任务结束处理 ====================

    def _finish(self, success: bool, message: str):
        """设置任务结束标志与结果（由控制循环调用，唤醒 execute_callback 收尾）。"""
        self._task_done = True
        elapsed = 0.0
        if self._task_start_clock is not None:
            elapsed = (self.get_clock().now() - self._task_start_clock).nanoseconds / 1e9
        result = TrackPath.Result()
        result.success = success
        result.message = message
        result.elapsed_seconds = float(elapsed)
        self._task_result = result
        self._task_event.set()

    def _release_goal(self, gh: ServerGoalHandle):
        """仅当 gh 仍是当前活跃 handle 时清空引用。

        抢占模式下，旧 execute_callback 退出时不能把新任务的 handle 清掉，
        否则新任务将无法被 _control_loop 驱动。用 is 判断保护。
        """
        if self._goal_handle is gh:
            self._goal_handle = None

    # ==================== Nav2 action 回调 ====================

    def _send_nav2_goal(self):
        if not self._nav_client.wait_for_server(timeout_sec=3.0):
            self.get_logger().error('Nav2 action server not available!')
            self._finish(success=False, message='Nav2 action server not available')
            return
        sx, sy = self.path_pts[0]
        syaw = self.path_yaws[0] if self.path_yaws else 0.0
        goal_msg = NavigateToPose.Goal()
        goal_msg.pose.header.frame_id = self.map_frame
        goal_msg.pose.header.stamp = self.get_clock().now().to_msg()
        goal_msg.pose.pose.position.x = sx
        goal_msg.pose.pose.position.y = sy
        goal_msg.pose.pose.orientation = self._yaw_to_quat(syaw)
        self._nav_goal_active = True
        self._nav_done = False
        self._nav_result = False
        self.state = self.NAVIGATING_START
        send_fut = self._nav_client.send_goal_async(
            goal_msg, feedback_callback=self._nav_feedback_cb)
        send_fut.add_done_callback(self._nav_goal_response_cb)
        self.get_logger().info(
            f'Path: {len(self.path_pts)} pts → Nav2 to ({sx:.2f},{sy:.2f})')

    def _nav_goal_response_cb(self, future):
        gh = future.result()
        if not gh.accepted:
            self.get_logger().error('Nav2 goal rejected!')
            self._nav_done = True
            self._nav_result = False
            self._finish(success=False, message='Nav2 goal rejected')
            return
        self._current_nav_goal_handle = gh
        self.get_logger().info('Nav2 goal accepted')
        gh.get_result_async().add_done_callback(self._nav_result_cb)

    def _nav_cancel_done_cb(self, future):
        """Nav2 目标取消请求的回调: 确认取消是否成功, 并复位导航状态。"""
        try:
            resp = future.result()
            if resp.return_code == 1:  # CANCELED
                self.get_logger().info('Nav2 navigation goal cancelled')
            else:
                self.get_logger().info(
                    f'Nav2 cancel request returned code={resp.return_code}')
        except Exception as e:
            self.get_logger().warn(f'Nav2 cancel result read failed: {e}')
        # 无论取消是否成功, 都标记导航结束, 避免后续状态机误以为"已到起点"
        self._nav_done = True
        self._nav_result = False

    def _nav_feedback_cb(self, msg):
        # 可选：打印剩余距离
        pass

    def _nav_result_cb(self, future):
        """Nav2 导航结果回调。

        必须区分【成功到达】vs【取消/失败】：
        - Nav2 目标被取消时也会触发此回调，若一律置 _nav_result=True，
          会让 _control_loop 误判"已到达起点"而进入 ORIENTING/TRACKING，
          导致小车沿旧路径一直走。因此用 result.status 区分。
        """
        self._nav_done = True
        try:
            response = future.result()
            status = response.status
        except Exception as e:
            self.get_logger().warn(f'Nav2 result read failed: {e}')
            self._nav_result = False
            return
        if status == GoalStatus.STATUS_SUCCEEDED:
            self._nav_result = True
            self.get_logger().info('Nav2 navigation SUCCEEDED (reached start)')
        else:
            self._nav_result = False
            self.get_logger().info(
                f'Nav2 navigation ended with status={status} (not reached)')

    # ==================== 反馈推送 ====================

    def _publish_feedback(self, phase_name: str, blocked: bool = False):
        """推送进度 feedback 给客户端（网页）。"""
        if self._goal_handle is None or not self._goal_handle.is_active:
            return
        fb = TrackPath.Feedback()
        fb.state = self.state
        fb.phase_name = phase_name
        fb.obstacle_blocked = blocked
        fb.current_x = self.robot_x
        fb.current_y = self.robot_y
        if self.path_s:
            fb.remaining_distance = max(
                0.0, self.path_s[-1] - self.path_s[self.current_closest_idx])
            fb.progress_percent = float(
                self.path_s[self.current_closest_idx] / self.path_s[-1] * 100.0)
        self._goal_handle.publish_feedback(fb)
        # 兼容旧接口：同时发布字符串状态（供现有订阅方/rviz）
        self.status_pub.publish(
            String(data=f'[{phase_name}] '
                        f'{fb.progress_percent:.0f}% '
                        f'rem={fb.remaining_distance:.2f} '
                        f'blocked={blocked}'))

    # ==================== 阶段1: 对齐方向 ====================

    def _do_orienting(self):
        target_yaw = self.path_yaws[0] if self.path_yaws else 0.0
        yaw_err = target_yaw - self.robot_yaw
        yaw_err = (yaw_err + math.pi) % (2 * math.pi) - math.pi
        twist = Twist()
        if abs(yaw_err) < 0.08:
            self._stop()
            self.state = self.TRACKING
            self.get_logger().info('Oriented → TRACKING')
            return
        twist.angular.z = (0.5 if yaw_err > 0 else -0.5)
        twist.angular.z = max(-self.max_w, min(self.max_w, twist.angular.z))
        self.cmd_pub.publish(twist)
        self._publish_feedback('ORIENTING')

    # ==================== 阶段2: Pure Pursuit ====================

    def _do_tracking(self):
        # 实时计算当前弧长位置, 用于完成判定。
        # 注意: 绕边/闭合类路径的终点(path_pts[-1])在几何上可能靠近起点,
        # 若仅凭"距终点<容差"会误判完成——机器人才走一半就停下。
        # 因此完成必须【同时】满足: 剩余弧长足够小 且 实际距终点足够近。
        _, closest_s = self._find_closest()
        remaining = self.path_s[-1] - closest_s
        last_x, last_y = self.path_pts[-1]
        dist_to_end = math.hypot(last_x - self.robot_x, last_y - self.robot_y)
        if remaining < self.goal_tol and dist_to_end < self.goal_tol:
            self._stop()
            self.state = self.DONE
            self.get_logger().info('Goal reached → DONE')
            self._finish(success=True, message='Goal reached')
            return
        if self.control_mode == 'stanley':
            v, w = self._stanley()
        else:
            v, w = self._pure_pursuit()
        twist = Twist()
        twist.linear.x = v
        twist.angular.z = w
        self.cmd_pub.publish(twist)
        self._publish_feedback('TRACKING')

    def _apply_avoid(self, v: float, w: float) -> Tuple[float, float]:
        """简单避障: 前方障碍物距离决定减速/停车, 障碍偏侧决定绕行方向。

        三级:
          障碍距离 < avoid_stop_dist → 停车(并原地朝远离方向转)
          障碍距离 < avoid_decel_dist → 减速, 朝无障碍一侧绕行
          障碍距离 >= avoid_decel_dist → 正常跟踪(不干预)
        """
        d = self.obstacle_dist
        if d >= self.avoid_decel_dist:
            return v, w   # 足够远, 不干预

        # 距离不够近, 但可能偏左/偏右, 先向无障碍一侧加角速度
        steer = 0.0
        if self.obstacle_side == -1:      # 左前有障碍 → 右转
            steer = -self.avoid_w
        elif self.obstacle_side == 1:     # 右前有障碍 → 左转
            steer = self.avoid_w

        if d < self.avoid_stop_dist:
            # 太近: 停车 + 向远离方向转
            return 0.0, max(-self.max_w, min(self.max_w, steer))
        # 中等距离: 减速 + 绕行
        ratio = max(0.0, (d - self.avoid_stop_dist) /
                    (self.avoid_decel_dist - self.avoid_stop_dist))
        v_avoid = v * ratio
        return v_avoid, max(-self.max_w, min(self.max_w, w + steer))

    def _enter_avoid(self):
        """进入避障状态机: 先急停。绕行次数达到上限则退化为纯急停(stuck_stop), 不再绕行。"""
        self._avoid_try_count += 1
        self._avoid_phase = 'stop_wait'
        self._avoid_phase_t0 = self.get_clock().now()
        self._stop()
        if self._avoid_try_count > self.avoid_max_tries:
            # 绕行次数超限: 放弃绕行, 退化为纯雷达急停(停车等待), 避免无限套娃偏离路径
            self._avoid_phase = 'stuck_stop'
            self.get_logger().warn(
                f'Avoid tries exceeded ({self.avoid_try_count}), '
                'stuck-stop waiting for obstacle to clear')

    def _phase_elapsed(self) -> float:
        if self._avoid_phase_t0 is None:
            return 999.0
        return (self.get_clock().now() - self._avoid_phase_t0).nanoseconds / 1e9

    def _set_phase(self, phase: str):
        self._avoid_phase = phase
        self._avoid_phase_t0 = self.get_clock().now()

    def _do_avoid(self):
        """避障状态机: stop_wait → pick_side → turn → move → 交还跟随。

        流程(按需求): 雷达急停 → 停2s → 扫描左右选无障碍侧 → 原地转过去 →
        前进走一段(avoid_move_dist) → 才交还给跟随。
        避障过程中跟随不参与, 不会抢控制权/摆头。
        """
        phase = self._avoid_phase

        # ---- 绕行次数超限: 纯急停, 停车等待障碍物移开(不绕行, 不偏离) ----
        if phase == 'stuck_stop':
            # 一直停车, 直到障碍物消失(自然解决), 然后交还跟随
            if not self.obstacle_detected:
                self._avoid_phase = ''
                self._avoid_phase_t0 = None
                self._avoid_try_count = 0   # 障碍清除, 重置计数
                return
            self._stop()
            return

        # ---- 阶段1: 急停等待 ----
        if phase == 'stop_wait':
            if self._phase_elapsed() >= self.avoid_hold_time:
                ok = self._pick_avoid_side()
                if not ok:
                    # 两侧都堵: 无法绕行, 停车等待(不转向), 周期性重扫
                    self._set_phase('stuck_stop')
                    return
                self._set_phase('turn')
                self._avoid_start_yaw = self.robot_yaw
            else:
                self._stop()   # 继续停车等待
            return

        # ---- 阶段2: 原地转向到选定方向 ----
        if phase == 'turn':
            # 转向目标: 相对起始航向转 avoid_turn_angle × dir
            target_yaw = self._avoid_start_yaw \
                + self.avoid_turn_angle * self._avoid_turn_dir
            yaw_err = target_yaw - self.robot_yaw
            yaw_err = (yaw_err + math.pi) % (2 * math.pi) - math.pi
            if abs(yaw_err) < 0.1:
                # 转到位 → 开始绕行前进
                self._avoid_move_start = (self.robot_x, self.robot_y)
                self._set_phase('move')
                return
            twist = Twist()
            twist.angular.z = math.copysign(self.avoid_w, yaw_err)
            twist.angular.z = max(-self.max_w, min(self.max_w, twist.angular.z))
            self.cmd_pub.publish(twist)
            return

        # ---- 阶段3: 沿选定方向前进走一段 ----
        if phase == 'move':
            moved = math.hypot(self.robot_x - self._avoid_move_start[0],
                               self.robot_y - self._avoid_move_start[1])
            if moved >= self.avoid_move_dist:
                # 走完绕行距离 → 交还跟随
                self._avoid_phase = ''
                self._avoid_phase_t0 = None
                return
            # 前进(保持当前朝向), 若前方又有障碍则回到急停
            if self.obstacle_detected:
                self._enter_avoid()
                return
            twist = Twist()
            twist.linear.x = self.avoid_move_v
            self.cmd_pub.publish(twist)
            return

        # 未知阶段: 复位
        self._avoid_phase = ''
        self._avoid_phase_t0 = None

    def _pick_avoid_side(self) -> bool:
        """融合激光+两侧超声波, 选择较空旷一侧作为绕行方向。

        返回 True=已选方向, False=两侧都堵(无法绕行, 应停车等待)。
        """
        left_min = self._side_clear_dist('left')
        right_min = self._side_clear_dist('right')
        # 两侧都堵(都很近) → 无法绕行, 停车等待
        if (left_min < self.avoid_stop_dist and right_min < self.avoid_stop_dist):
            self._avoid_turn_dir = 0
            return False
        if left_min > self.avoid_clear_dist and right_min > self.avoid_clear_dist:
            # 两侧都空旷 → 默认右转(负方向)
            self._avoid_turn_dir = -1
        elif left_min >= right_min:
            self._avoid_turn_dir = 1    # 左侧更空 → 左转
        else:
            self._avoid_turn_dir = -1   # 右侧更空 → 右转
        return True

    # ==================== Stanley 算法（差速小车版） ====================

    def _stanley(self) -> Tuple[float, float]:
        """Stanley 轨迹跟踪: 以路径最近点 + 该点切线为基准。

        用两个误差:
          θ_e = 机器人航向 - 路径切线角        (航向误差)
          e   = 机器人到路径最近点的有向横向误差 (正=路径左侧)
        前轮转角 δ = θ_e + atan2(k_e·e, v)   (Stanley 原始公式)
        差速小车: w = δ · k_w  (k_w 为角速度标定增益)

        相比纯追(前视点易跨过 U 形弯心导致切弯), Stanley 直接以
        "离路径最近点的横向误差 + 航向误差"纠正, U 形/锐角/直角都能收敛。
        """
        idx, closest_s = self._find_closest()
        proj_x, proj_y, yaw_path = self._path_nearest_pose(idx, closest_s)

        # 有向横向误差: e = n̂ · (robot - proj), n̂=(-sin, cos) 为切线左法向
        ex = self.robot_x - proj_x
        ey = self.robot_y - proj_y
        e = -math.sin(yaw_path) * ex + math.cos(yaw_path) * ey

        # 航向误差 (归一化到 -π..π)
        theta_e = self.robot_yaw - yaw_path
        theta_e = (theta_e + math.pi) % (2 * math.pi) - math.pi

        # 基础线速度: 沿路径以 max_v 前进, 后方限速
        v = self.max_v

        # 前方最大曲率 → 弯道限速 (提前减速, 入弯/出弯都不冲)
        ahead_max_k = self._ahead_max_curvature(
            closest_s, self.lookahead * self.turn_lookahead_mult)
        if ahead_max_k > self.turn_curv_thresh:
            v = min(v, self.max_v * self.turn_speed_limit)

        # 接近终点减速
        remaining = self.path_s[-1] - closest_s
        if remaining < self.lookahead * self.approach_decel_mult:
            v *= max(remaining / (self.lookahead * self.approach_decel_mult),
                     self.approach_min_ratio)

        # Stanley 转向: atan2 保证 v→0 时转向仍有限, 不会除零爆炸
        steering = theta_e + math.atan2(self.stanley_gain * e, max(v, 0.05))
        steering = max(-self.stanley_max_steer, min(self.stanley_max_steer, steering))

        # 差速小车角速度: 转向角 × 角速度增益, 限幅
        w = steering * self.stanley_kw
        w = max(-self.max_w, min(self.max_w, w))

        # 保底最低速度
        v = max(v, self.v_min)

        self.current_closest_idx = idx
        return v, w

    def _path_nearest_pose(
        self, idx: int, closest_s: float
    ) -> Tuple[float, float, float]:
        """根据 _find_closest 返回的段索引/弧长, 求最近投影点坐标与该点路径切线角。

        用投影点所在段的方向作为切线角(前后段方向平均更稳, 但段内单段方向足够)。
        """
        if idx < 0:
            idx = 0
        if idx >= len(self.path_pts):
            idx = len(self.path_pts) - 2
        a = self.path_pts[idx]
        b = self.path_pts[idx + 1]
        # 投影参数(与 _find_closest 一致)
        dx, dy = b[0] - a[0], b[1] - a[1]
        seg_len2 = dx * dx + dy * dy
        if seg_len2 < 1e-12:
            t = 0.0
        else:
            t = ((self.robot_x - a[0]) * dx
                 + (self.robot_y - a[1]) * dy) / seg_len2
            t = max(0.0, min(1.0, t))
        proj_x = a[0] + t * dx
        proj_y = a[1] + t * dy
        # 切线方向: 优先取路径在投影点附近的方向
        yaw_path = math.atan2(dy, dx)
        return proj_x, proj_y, yaw_path

    # ==================== Pure Pursuit 算法（与旧版完全一致） ====================

    def _pure_pursuit(self) -> Tuple[float, float]:
        idx, closest_s = self._find_closest()

        # 第一遍: 用满前视计算曲率 (长 la 对跟踪误差不敏感, cur_full≈路径曲率)
        tx, ty = self._find_target(closest_s, self.lookahead, idx)
        alpha_full, _Lf, cur_full = self._geom_to(tx, ty)
        ratio = 1.0 - 0.6 * min(abs(alpha_full) / (math.pi / 2), 1.0)
        v_est = self.max_v * max(ratio, 0.05)

        # 自适应前视: la 随速度缩短, 低速/转弯时缩短,
        # 避免 U 形回转处前视点跨到对面回程线
        la = max(self.lookahead_min,
                 min(self.lookahead, (self.lookahead / self.max_v) * v_est))

        # 第二遍: 用缩短后的前视算目标点 → 转向更灵敏
        tx, ty = self._find_target(closest_s, la, idx)
        alpha, _L, cur_steer = self._geom_to(tx, ty)
        ratio = 1.0 - 0.6 * min(abs(alpha) / (math.pi / 2), 1.0)
        v = self.max_v * max(ratio, 0.05)

        # 转弯限速: 用前方路径最大曲率预判限速 (提前减速, 出弯保持低速避免超调)
        # ahead_max_k 是前方 turn_lookahead_mult×la 距离内的最大曲率
        ahead_max_k = self._ahead_max_curvature(
            closest_s, self.lookahead * self.turn_lookahead_mult)
        # 结合当前曲率和前方曲率, 取较大的(更保守), 但用 k_cap 限制曲率上限
        # (避免锐角弯曲率→∞ 导致速度被压到 0 而卡住)
        k_eff = min(max(abs(cur_full), ahead_max_k, 0.1), self.k_cap)
        v = min(v, self.max_w * self.turn_speed_ratio / max(k_eff, 0.1))

        # 过弯/接近弯道: 额外降低速度, 允许过弯减速到很低(惯性小→不超调)
        if ahead_max_k > self.turn_curv_thresh:   # 前方有明显弯道
            v = min(v, self.max_v * self.turn_speed_limit)   # 弯道限速

        # 接近终点减速
        remaining = self.path_s[-1] - closest_s
        if remaining < self.lookahead * self.approach_decel_mult:
            v *= max(remaining / (self.lookahead * self.approach_decel_mult),
                     self.approach_min_ratio)

        # 保底最低速度: 即使前方是锐角弯/极端情况, 车也保持前进不停
        v = max(v, self.v_min)

        # 转向用短 la 的曲率 → 对偏差响应快
        w_raw = cur_steer * v
        # 弯道内转向增益: 前方有高曲率弯段时, 加大转向力矩, 让车更快转向贴住弯道
        # (入弯/出弯都受益, 避免出弯因转向不足甩向外侧)。受下方 max_w 限幅保护。
        if self.turn_steer_gain > 1.0 and ahead_max_k > self.turn_curv_thresh:
            w_raw *= self.turn_steer_gain

        # ---- 急弯原地旋转: 差速小车可原地转, 锐角/掉头弯(转角大)且已到弯道入口才停车转向 ----
        # 用 _next_sharp_curve 同时约束: ①需转角>spin_min_turn_deg(只处理锐角弯)
        # ②弯道入口距机器人弧长<=spin_trigger_dist(避免还走不到弯内就提前转)。
        # 关键点:
        #  - 旋转目标 = 弯道入口切线 + turn_angle×dir (比 _curve_exit_yaw 更可靠)
        #  - 进入旋转记录起始状态, 加【超时】与【累计转角上限】保护, 防止目标角算错时无限转圈
        #  - 旋转对齐后必须恢复 v (否则 v=0 且 w=0 → 车卡死)
        #  - 迟滞: closest_s 必须超过上次退出旋转的弧长 + spin_trigger_dist 才再次触发
        if self.enable_spin and closest_s > self._spin_exit_s + self.spin_trigger_dist:
            sharp = self._next_sharp_curve(
                closest_s, self.spin_trigger_dist)
            if sharp is not None:
                cstart, _cend, turn_angle = sharp
                # 旋转目标方向 = 弯道入口切线方向(由 _find_target 处获得入口 yaw)
                entry_yaw = self._path_tangent_at_s(cstart)
                # 转向方向: 路径在弯道处是左转还是右转(由 turn_angle 符号判断)
                # 用入口到出口切线差的方向
                exit_yaw = self._curve_exit_yaw(closest_s)
                d = (exit_yaw - entry_yaw + math.pi) % (2 * math.pi) - math.pi
                target_yaw = entry_yaw + d   # 直接转需要的净角度

                # ---- 首次进入旋转: 记录起始状态 ----
                if self._spin_start_time is None:
                    self._spin_start_time = self.get_clock().now()
                    self._spin_start_yaw = self.robot_yaw
                    self._spin_start_s = closest_s

                yaw_err = target_yaw - self.robot_yaw
                yaw_err = (yaw_err + math.pi) % (2 * math.pi) - math.pi
                # 已累计转过的角度(从起始航向算, 取绝对值)
                turned = abs((self.robot_yaw - self._spin_start_yaw + math.pi)
                             % (2 * math.pi) - math.pi)
                # 超时 或 累计转角超限 或 已对齐 → 放弃旋转/恢复前进
                elapsed = 0.0
                if self._spin_start_time is not None:
                    elapsed = (self.get_clock().now()
                               - self._spin_start_time).nanoseconds / 1e9
                if (abs(yaw_err) < self.spin_yaw_tol
                        or elapsed > self.spin_timeout
                        or turned > self.spin_max_turn):
                    # 恢复前进(低速), 记录退出弧长加迟滞
                    v = max(self.v_min, self.max_v * self.turn_speed_limit)
                    self._spin_exit_s = closest_s
                    self._spin_start_time = None   # 复位, 允许下次重新计时
                else:
                    # 未对齐且未超时: 停车原地旋转, 朝目标方向转满
                    v = 0.0
                    w_raw = math.copysign(self.max_w, yaw_err) * 0.9
        # 单向低通: w 增大时全速响应(入弯快), w 减小时平滑衰减(出弯不超调)
        if abs(w_raw) >= abs(self._prev_w):
            w = w_raw                           # 入弯/加速 → 不拖慢
        else:
            w = (self.angular_smooth * w_raw
                 + (1.0 - self.angular_smooth) * self._prev_w)  # 出弯/减速 → 平滑
        w = max(-self.max_w, min(self.max_w, w))
        self._prev_w = w
        self.current_closest_idx = idx
        # 调试: 发布前视点(目标点)、最近投影点、路径
        self._publish_debug(idx, closest_s, tx, ty)
        return v, w

    def _publish_debug(
        self, idx: int, closest_s: float, look_x: float, look_y: float
    ):
        """发布调试 Marker: 前视点(红)、最近投影点(绿)、路径(灰蓝)、机器人(黄)。"""
        # 最近投影点
        proj_x, proj_y, _ = self._path_nearest_pose(idx, closest_s)
        # 前视点 → 红球
        m = Marker()
        m.header.frame_id = self.map_frame
        m.header.stamp = self.get_clock().now().to_msg()
        m.ns = 'lookahead'
        m.id = 0
        m.type = Marker.SPHERE
        m.action = Marker.ADD
        m.scale.x = m.scale.y = m.scale.z = 0.12
        m.color.r = 1.0
        m.color.g = 0.2
        m.color.b = 0.2
        m.color.a = 1.0
        m.pose.position.x = float(look_x)
        m.pose.position.y = float(look_y)
        self.debug_pub.publish(m)
        # 最近投影点 → 绿球
        m.id = 1
        m.ns = 'projection'
        m.color.r = 0.2
        m.color.g = 1.0
        m.color.b = 0.2
        m.pose.position.x = float(proj_x)
        m.pose.position.y = float(proj_y)
        self.debug_pub.publish(m)
        # 机器人当前位置 → 黄球
        m.id = 2
        m.ns = 'robot'
        m.color.r = 1.0
        m.color.g = 0.9
        m.color.b = 0.2
        m.pose.position.x = float(self.robot_x)
        m.pose.position.y = float(self.robot_y)
        self.debug_pub.publish(m)
        # 整条路径 → 灰蓝线
        pm = Marker()
        pm.header.frame_id = self.map_frame
        pm.header.stamp = self.get_clock().now().to_msg()
        pm.ns = 'path'
        pm.id = 0
        pm.type = Marker.LINE_STRIP
        pm.action = Marker.ADD
        pm.scale.x = 0.03
        pm.color.r = 0.4
        pm.color.g = 0.7
        pm.color.b = 1.0
        pm.color.a = 0.7
        for wp in self.path_pts:
            p = Point()
            p.x = float(wp[0])
            p.y = float(wp[1])
            p.z = 0.0
            pm.points.append(p)
        self.debug_pub.publish(pm)

    def _geom_to(self, tx: float, ty: float):
        """计算机器人→目标点的 (alpha 航向误差, 距离 L, 曲率 κ)。"""
        dx = tx - self.robot_x
        dy = ty - self.robot_y
        L = math.hypot(dx, dy)
        if L < 1e-6:
            return 0.0, 0.0, 0.0
        alpha = math.atan2(dy, dx) - self.robot_yaw
        alpha = (alpha + math.pi) % (2 * math.pi) - math.pi
        curvature = 2.0 * math.sin(alpha) / L
        return alpha, L, curvature

    def _ahead_max_curvature(self, start_s: float, dist: float) -> float:
        """扫描机器人前方 dist 距离内路径的最大曲率, 用于提前限速。
        用相邻路径点方向角的变化率近似曲率: κ ≈ |Δyaw| / Δs
        """
        if len(self.path_s) < 3:
            return 0.0
        end_s = min(start_s + dist, self.path_s[-1])
        max_k = 0.0
        for i in range(len(self.path_s) - 2):
            s0, s1, s2 = self.path_s[i], self.path_s[i + 1], self.path_s[i + 2]
            # 只考虑前方 [start_s, end_s] 内的段
            if s2 < start_s:
                continue
            if s0 > end_s:
                break
            # 段方向角
            dx0 = self.path_pts[i + 1][0] - self.path_pts[i][0]
            dy0 = self.path_pts[i + 1][1] - self.path_pts[i][1]
            dx1 = self.path_pts[i + 2][0] - self.path_pts[i + 1][0]
            dy1 = self.path_pts[i + 2][1] - self.path_pts[i + 1][1]
            yaw0 = math.atan2(dy0, dx0)
            yaw1 = math.atan2(dy1, dx1)
            dyaw = (yaw1 - yaw0 + math.pi) % (2 * math.pi) - math.pi
            ds = s2 - s0
            if ds > 1e-9:
                k = abs(dyaw) / ds
                if k > max_k:
                    max_k = k
        return max_k

    def _find_closest(self) -> Tuple[int, float]:
        """逐段线性推进 → (段索引, 弧长位置)。

        从 current_closest_idx 开始, 检查机器人是否沿段方向"越过"终点:
          - 不钳位投影 t > 1.0 → 沿段方向已过终点 → 推进
          - 否则停在当前段

        仅用"方向过终点"判据, 不用"距离 < X"兜底。后者在锐角处会误判——
        锐角处段长极短(几cm), 段终点密集, 一个 end_dist<0.15 会同时
        命中多个段, 一次性跳过好几段, 索引跑过锐角、机器人还停在前面。
        """
        robot = (self.robot_x, self.robot_y)
        n = len(self.path_pts)
        idx = self.current_closest_idx

        while idx < n - 1:
            ax, ay = self.path_pts[idx]
            bx, by = self.path_pts[idx + 1]
            dx, dy = bx - ax, by - ay
            seg_len2 = dx * dx + dy * dy
            if seg_len2 < 1e-12:
                idx += 1
                continue
            # 不钳位的投影参数: 机器人沿段方向的位置
            t = ((robot[0] - ax) * dx + (robot[1] - ay) * dy) / seg_len2
            if t > 1.0:
                idx += 1       # 沿段方向真正过终点 → 推进
            else:
                break          # 未过终点 → 停在当前段

        # 若机器人已越过路径末尾，钳位到最后一段，避免访问 path_pts[idx+1] 越界
        if idx >= n - 1:
            idx = n - 2

        # 当前段内精确定位
        cx, cy, t = self._point_on_seg(
            self.path_pts[idx], self.path_pts[idx + 1], robot)
        seg_len = self.path_s[idx + 1] - self.path_s[idx]
        best_s = self.path_s[idx] + max(0.0, min(1.0, t)) * seg_len \
            if seg_len > 1e-9 else self.path_s[idx]

        self.current_closest_idx = idx
        return idx, best_s

    def _next_curve_end(self, start_s: float) -> Optional[float]:
        """返回机器人前方第一个高曲率弯段的【出口弧长】, 无则返回 None。

        曲率估算与 _ahead_max_curvature 一致: κ ≈ |Δyaw| / Δs。
        用于方案A(弯道出口钳位): 当前视点会跨过弯道出口时, 把它钳在出口附近,
        让 alpha 不在出弯瞬间骤降到 0, w 保持一段时间的转向, 避免出弯甩尾。
        """
        if len(self.path_s) < 3:
            return None
        end_s = min(start_s + self.lookahead * 3.0, self.path_s[-1])
        curve_start = None
        curve_end = None
        for i in range(len(self.path_s) - 2):
            s0 = self.path_s[i]
            s2 = self.path_s[i + 2]
            if s2 < start_s:
                continue
            if s0 > end_s:
                break
            dx0 = self.path_pts[i + 1][0] - self.path_pts[i][0]
            dy0 = self.path_pts[i + 1][1] - self.path_pts[i][1]
            dx1 = self.path_pts[i + 2][0] - self.path_pts[i + 1][0]
            dy1 = self.path_pts[i + 2][1] - self.path_pts[i + 1][1]
            yaw0 = math.atan2(dy0, dx0)
            yaw1 = math.atan2(dy1, dx1)
            dyaw = (yaw1 - yaw0 + math.pi) % (2 * math.pi) - math.pi
            ds = s2 - s0
            if ds <= 1e-9:
                continue
            k = abs(dyaw) / ds
            if k > self.turn_curv_thresh:
                if curve_start is None:
                    curve_start = s0
                curve_end = s2   # 持续高曲率, 持续更新弯段出口
            else:
                if curve_start is not None:
                    # 已离开弯段, 记录出口后跳出
                    break
        return curve_end

    def _next_sharp_curve(
        self, start_s: float, max_dist: float
    ) -> Optional[Tuple[float, float, float]]:
        """返回前方第一个"锐角急弯"的 (入口弧长, 出口弧长, 需转角度) 。

        仅当该弯道【需转角度 > spin_min_turn】且【入口距离 <= max_dist】时返回,
        用于急弯原地旋转: 只有真正的锐角/掉头弯才停车原地转, 且只在走到弯道入口附近才触发,
        避免"还走不到弯内就提前原地转"。
        返回 None 表示前方没有符合条件的锐角急弯。
        """
        if len(self.path_s) < 3:
            return None
        end_s = min(start_s + max_dist, self.path_s[-1])
        # 记录连续高曲率弯段的入口/出口(按弧度扫描)
        curve_start = None
        curve_end = None
        yaw_in = None   # 弯段入口切线角
        for i in range(len(self.path_s) - 2):
            s0 = self.path_s[i]
            s2 = self.path_s[i + 2]
            if s2 < start_s:
                continue
            if s0 > end_s:
                break
            dx0 = self.path_pts[i + 1][0] - self.path_pts[i][0]
            dy0 = self.path_pts[i + 1][1] - self.path_pts[i][1]
            dx1 = self.path_pts[i + 2][0] - self.path_pts[i + 1][0]
            dy1 = self.path_pts[i + 2][1] - self.path_pts[i + 1][1]
            yaw0 = math.atan2(dy0, dx0)
            yaw1 = math.atan2(dy1, dx1)
            dyaw = (yaw1 - yaw0 + math.pi) % (2 * math.pi) - math.pi
            ds = s2 - s0
            if ds <= 1e-9:
                continue
            k = abs(dyaw) / ds
            if k > self.spin_curv_thresh:
                if curve_start is None:
                    curve_start = s0
                    yaw_in = yaw0
                curve_end = s2
                yaw_out = yaw1
            else:
                if curve_start is not None:
                    break
        if curve_start is None:
            return None
        # 该弯道需要转过的角度(0..π)
        turn_angle = abs((yaw_out - yaw_in + math.pi) % (2 * math.pi) - math.pi)
        # 只有锐角(转角够大)才原地转
        if turn_angle < math.radians(self.spin_min_turn_deg):
            return None
        return curve_start, curve_end, turn_angle

    def _path_tangent_at_s(self, s: float) -> float:
        """返回路径在弧长 s 处的切线角(与路径行进方向一致)。"""
        n = len(self.path_pts)
        if n < 2:
            return self.robot_yaw
        s = max(0.0, min(s, self.path_s[-1]))
        k = 0
        for k in range(n - 1):
            if self.path_s[k + 1] >= s:
                break
        if k >= n - 1:
            k = n - 2
        dx = self.path_pts[k + 1][0] - self.path_pts[k][0]
        dy = self.path_pts[k + 1][1] - self.path_pts[k][1]
        if abs(dx) < 1e-9 and abs(dy) < 1e-9:
            return self.robot_yaw
        return math.atan2(dy, dx)

    def _curve_exit_yaw(self, start_s: float) -> float:
        """返回机器人前方第一个高曲率弯段的【出口切线方向】, 用于急弯原地旋转对齐。

        找不到弯段时返回机器人当前航向(不旋转)。
        """
        curve_end = self._next_curve_end(start_s)
        if curve_end is None:
            return self.robot_yaw
        return self._path_tangent_at_s(curve_end)

    def _find_target(self, closest_s: float, la: float, start_idx: int = 0) -> Tuple[float, float]:
        """弧长前视：从 closest_s 沿路径走 la 距离，插值目标点。

        start_idx: 参考点所在段索引, 搜索从该段开始(路径有序, 必在 start_idx 之后)。

        方案A(弯道出口钳位): 若 s_look 会跨过前方高曲率弯段的出口, 把 s_look 钳在
        "弯道出口 + 一小段(lookahead_min)"处, 而不是落到直线深处。
        这样出弯后前视点仍靠近弯道出口, alpha 不会骤降到 0, w 保持转向一段时间,
        避免机器人出弯甩尾。
        """
        s_look = min(closest_s + la, self.path_s[-1])
        # 弯道出口钳位: 前视点不跨过弯道出口, 而是拖在出口后一段, 让出弯时
        # w 保持转向. 延申量取 la 的较大比例(比 lookahead_min 长), 出弯更晚过渡到直线.
        curve_end = self._next_curve_end(closest_s)
        if curve_end is not None:
            if s_look > curve_end:
                # 前视点要越过出口 → 拖在出口后 la×turn_exit_hold_ratio 处
                s_look = min(s_look, curve_end + la * self.turn_exit_hold_ratio)
            else:
                # 前视点仍在弯内: 即便没越过出口, 也限制它不超过出口后一小段,
                # 让弯道后半段前视点不提前落到直线
                s_look = min(s_look, curve_end + la * self.turn_incurve_hold_ratio)
        n = len(self.path_pts)
        k = start_idx
        for k in range(start_idx, n - 1):
            if self.path_s[k + 1] >= s_look:
                break
        if k >= n - 1:
            k = n - 2
        seg_len = self.path_s[k + 1] - self.path_s[k]
        t = (s_look - self.path_s[k]) / seg_len if seg_len > 1e-9 else 1.0
        t = max(0.0, min(1.0, t))
        return (self.path_pts[k][0] + t * (self.path_pts[k + 1][0] - self.path_pts[k][0]),
                self.path_pts[k][1] + t * (self.path_pts[k + 1][1] - self.path_pts[k][1]))

    # ==================== 工具 ====================

    def _wait_for_tf(self) -> bool:
        """等待 map→base_footprint TF 就绪（最多 5 秒）。"""
        deadline = self.get_clock().now() + rclpy.duration.Duration(seconds=5.0)
        while rclpy.ok() and self.get_clock().now() < deadline:
            self._update_pose_from_tf()
            if self.has_pose:
                return True
            self.get_clock().sleep_for(rclpy.duration.Duration(seconds=0.2))
        return self.has_pose

    def _update_pose_from_tf(self):
        """从 TF 获取 base_footprint 在 map 帧下的位姿。AMCL 提供 map→odom→base_footprint。"""
        try:
            now = rclpy.time.Time()
            t = self._tf_buffer.lookup_transform(
                self.map_frame, 'base_footprint', now,
                timeout=rclpy.duration.Duration(seconds=0.1))
            self.robot_x = t.transform.translation.x
            self.robot_y = t.transform.translation.y
            q = t.transform.rotation
            self.robot_yaw = self._quat_to_yaw(q.x, q.y, q.z, q.w)
            self.has_pose = True
        except TransformException:
            if self.has_pose:
                self.get_logger().warn(
                    'TF (map→base_footprint) lost, holding last pose',
                    throttle_duration_sec=2.0)

    def _on_scan(self, msg: LaserScan):
        if not self.safety_enabled or not msg.ranges:
            return
        n = len(msg.ranges)
        safe_range = msg.range_max * 0.95
        # 前方扇区 (±1.3963 rad ≈ 80°)
        start = max(int((-1.3963 - msg.angle_min) / msg.angle_increment), 0)
        end = min(int((1.3963 - msg.angle_min) / msg.angle_increment), n - 1)
        self.obstacle_detected = any(
            0.01 < r < self.safety_dist
            for r in msg.ranges[start:end + 1] if r <= safe_range)

        # ---- 简单避障分析: 前方最近障碍距离 + 障碍偏左/偏右 + 左右扇区最小距离 ----
        self.obstacle_dist = float('inf')
        self.obstacle_side = 0
        self._scan_left_min = float('inf')
        self._scan_right_min = float('inf')
        if self.enable_avoid:
            min_r = float('inf')
            min_i = -1
            for i in range(start, end + 1):
                r = msg.ranges[i]
                if r <= safe_range and r > 0.01:
                    ang = msg.angle_min + i * msg.angle_increment
                    # 左右扇区(避开正前窄带): 左 = 前方偏左, 右 = 前方偏右
                    if ang < -0.15:
                        self._scan_left_min = min(self._scan_left_min, r)
                    elif ang > 0.15:
                        self._scan_right_min = min(self._scan_right_min, r)
                    if r < min_r:
                        min_r = r
                        min_i = i
            self.obstacle_dist = min_r
            if min_i >= 0:
                # 该障碍物对应的角度(相对机器人前方)
                ang = msg.angle_min + min_i * msg.angle_increment
                if ang < -0.1:
                    self.obstacle_side = -1   # 左前有障碍
                elif ang > 0.1:
                    self.obstacle_side = 1    # 右前有障碍
                else:
                    self.obstacle_side = 0    # 正前方

    def _on_ultrasonic_left(self, msg: Range):
        """缓存左侧超声波距离。range 接近 max_range 视为无目标(inf)。"""
        if msg.range >= msg.max_range * 0.95:
            self._ultrasonic_left = float('inf')
        else:
            self._ultrasonic_left = max(msg.range, msg.min_range)
        self._ultrasonic_left_valid = True
        self._update_ultra_blocked()

    def _on_ultrasonic_right(self, msg: Range):
        """缓存右侧超声波距离。range 接近 max_range 视为无目标(inf)。"""
        if msg.range >= msg.max_range * 0.95:
            self._ultrasonic_right = float('inf')
        else:
            self._ultrasonic_right = max(msg.range, msg.min_range)
        self._ultrasonic_right_valid = True
        self._update_ultra_blocked()

    def _update_ultra_blocked(self):
        """刷新超声波防撞标志: 任一有效超声波距离 < 防撞阈值 → True。

        注意: 只有当超声波订阅启用(enable_ultrasonic=True)且该侧数据有效时才参与判断。
        没订阅/无数据时该侧视为 inf(不阻塞), 避免误触发。
        """
        self._ultra_blocked = False
        if not self.enable_ultrasonic:
            return
        if self._ultrasonic_left_valid and \
                self._ultrasonic_left < self.avoid_ultra_stop_dist:
            self._ultra_blocked = True
        if self._ultrasonic_right_valid and \
                self._ultrasonic_right < self.avoid_ultra_stop_dist:
            self._ultra_blocked = True

    def _scan_sector_min(self, side: str) -> float:
        """返回左侧/右侧扇区最近障碍距离(由 _on_scan 缓存)。"""
        if side == 'left':
            return self._scan_left_min
        return self._scan_right_min

    def _side_clear_dist(self, side: str) -> float:
        """返回激光左右扇区的最近障碍距离。

        超声波【不再参与】选方向——它的独立职责是防撞停车(_ultra_blocked,
        阻止差速机器人转身时尾部甩出撞墙)。绕行方向只用激光左右扇区判断。
        """
        return self._scan_left_min if side == 'left' else self._scan_right_min

    def _stop(self):
        self.cmd_pub.publish(Twist())

    @staticmethod
    def _quat_to_yaw(x, y, z, w):
        return math.atan2(2.0 * (w * z + x * y),
                          1.0 - 2.0 * (y * y + z * z))

    @staticmethod
    def _yaw_to_quat(yaw):
        q = Quaternion()
        q.z = math.sin(yaw * 0.5)
        q.w = math.cos(yaw * 0.5)
        return q

    @staticmethod
    def _dist(a, b):
        return math.hypot(b[0] - a[0], b[1] - a[1])

    @staticmethod
    def _point_on_seg(a, b, p):
        ax, ay = a
        bx, by = b
        px, py = p
        dx, dy = bx - ax, by - ay
        l2 = dx * dx + dy * dy
        if l2 < 1e-12:
            return ax, ay, 0.0
        t = max(0.0, min(1.0, ((px - ax) * dx + (py - ay) * dy) / l2))
        return ax + t * dx, ay + t * dy, t


def main(args=None):
    rclpy.init(args=args)
    node = PurePursuitTracker()
    # Action 的 execute_callback 运行在独立线程，需用多线程执行器
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
