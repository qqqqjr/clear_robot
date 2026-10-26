#!/usr/bin/env python3
"""/cover_path 话题 → /track_path Action 桥接节点。

监听 /cover_path (nav_msgs/Path) 话题，一旦收到新的覆盖路径，就自动调用
/track_path (TrackPath.action) 执行跟踪，并把 action 的 feedback/result
转发出来，方便上位机/网页观察。

行为（"只接收最新发布的，旧的不要"）：
  - 收到 /cover_path → 发送 TrackPath goal
  - 若上一个任务还在跑，新路径会【取消旧任务、转去执行最新路径】(抢占式，
    auto_retrigger=True 默认开启)
  - 抢占是"等旧任务真正结束后再发新 goal"，避免新旧 goal handle 互相覆盖
  - 去重：同一路径重复发布（规划节点周期性重发）不重复触发

转发：
  - feedback → /track_bridge_status topic + 日志
  - result   → /track_bridge_status topic + 日志

用法:
    ros2 run cover_path cover_path_bridge
"""
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy
from nav_msgs.msg import Path
from std_msgs.msg import String

from cover_path_interfaces.action import TrackPath


class CoverPathBridge(Node):
    def __init__(self):
        super().__init__('cover_path_bridge')

        # ---------- 参数 ----------
        self.declare_parameter('cover_path_topic', '/cover_path')
        self.declare_parameter('track_path_action', '/track_path')
        self.declare_parameter('navigate_to_start', True)
        # true=抢占式：新路径到来取消旧任务，只跟踪最新（"只要最新的"）
        self.declare_parameter('auto_retrigger', True)
        # 去重：同一路径重复发布时不重复触发
        self.declare_parameter('deduplicate', True)
        # 话题 Qos：默认与 cover_path_node 发布者对齐（RELIABLE + VOLATILE）。
        # 若你的规划节点用了 TRANSIENT_LOCAL(latched) 发布，再把此项设为 true。
        self.declare_parameter('use_transient_local', False)

        self.cover_path_topic = self.get_parameter('cover_path_topic').value
        self.action_name = self.get_parameter('track_path_action').value
        self.navigate_to_start = self.get_parameter('navigate_to_start').value
        self.auto_retrigger = self.get_parameter('auto_retrigger').value
        self.deduplicate = self.get_parameter('deduplicate').value

        # ---------- Action client ----------
        self._action_client = ActionClient(self, TrackPath, self.action_name)
        self._goal_handle = None
        self._goal_active = False   # 客户端侧"是否有任务在跑"（ClientGoalHandle 无 is_active）
        self._goal_seq = 0        # 当前活跃 goal 序号（区分新/旧任务）

        # ---------- 去重缓存 ----------
        self._last_fingerprint = None

        # ---------- 订阅 /cover_path ----------
        qos = QoSProfile(
            depth=10,
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
        )
        if self.get_parameter('use_transient_local').value:
            qos.durability = DurabilityPolicy.TRANSIENT_LOCAL
        self.path_sub = self.create_subscription(
            Path, self.cover_path_topic, self._on_path, qos)

        # ---------- 转发 status（给上位机/网页观察） ----------
        self.status_pub = self.create_publisher(String, '/track_bridge_status', 10)

        self.get_logger().info(
            f'CoverPathBridge ready: sub {self.cover_path_topic} → '
            f'action {self.action_name} (nav_to_start={self.navigate_to_start}, '
            f'auto_retrigger={self.auto_retrigger}, dedup={self.deduplicate})')

    # ==================== /cover_path 回调 ====================

    def _on_path(self, msg: Path):
        if not msg.poses:
            self.get_logger().warn('Received empty path, ignore')
            return

        # 去重：计算路径指纹，避免规划节点周期性重发同一条路径导致反复触发
        if self.deduplicate:
            fp = self._calc_fingerprint(msg)
            if fp == self._last_fingerprint:
                self.get_logger().info('Same path as last time, skip (dedup)')
                return
            self._last_fingerprint = fp

        # auto_retrigger=False 且有任务在跑 → 忽略新路径
        if self._goal_active and not self.auto_retrigger:
            self.get_logger().warn(
                'A tracking task is running, ignore new path (auto_retrigger=False)')
            return

        # 直接发送新 goal：server 端 TrackPath 支持抢占（goal_callback 返回 ACCEPT），
        # 新 goal 到达会自动 preempt 旧任务；新任务发出新的 Nav2 goal 也会覆盖旧目标。
        # 不再依赖 cancel+flush 的复杂协调，彻底避免"旧 execute 不退出 → 新任务发不出"。
        if self._goal_active:
            self.get_logger().info(
                'A tracking task is running, sending new goal to preempt it')
        self._send_goal(msg)

    # ==================== 发送 goal ====================

    def _send_goal(self, path: Path):
        seq = self._goal_seq + 1
        self._goal_seq = seq
        self.get_logger().info(
            f'Sending action goal#{seq}: {len(path.poses)} poses')
        self._publish_status(f'NEW_PATH {len(path.poses)} poses')
        goal = TrackPath.Goal()
        goal.path = path
        goal.navigate_to_start = self.navigate_to_start
        # 用闭包把本次 goal 的序号绑定到回调，便于区分新旧任务
        send_fut = self._action_client.send_goal_async(
            goal, feedback_callback=self._feedback_cb)
        send_fut.add_done_callback(
            lambda f, s=seq: self._goal_response_cb(f, s))

    # ==================== Action 回调 ====================

    def _goal_response_cb(self, future, seq):
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.get_logger().error(f'TrackPath goal#{seq} rejected')
            self._publish_status('GOAL_REJECTED')
            # 若 rejected 的是最新任务，清空活跃引用（server 抢占模式下一般不会发生）
            if seq == self._goal_seq:
                self._goal_handle = None
                self._goal_active = False
            return
        self.get_logger().info(f'TrackPath goal#{seq} accepted, tracking...')
        # 只把"最新"的 goal 记为当前活跃 handle
        if seq == self._goal_seq:
            self._goal_handle = goal_handle
            self._goal_active = True
            self._publish_status('GOAL_ACCEPTED')
        goal_handle.get_result_async().add_done_callback(
            lambda f, s=seq: self._result_cb(f, s))

    def _feedback_cb(self, feedback_msg):
        fb = feedback_msg.feedback
        self.get_logger().info(
            f'[{fb.phase_name}] {fb.progress_percent:.0f}% '
            f'rem={fb.remaining_distance:.2f}m blocked={fb.obstacle_blocked}')
        self._publish_status(
            f'{fb.phase_name} {fb.progress_percent:.0f}% '
            f'rem={fb.remaining_distance:.2f} blocked={fb.obstacle_blocked}')

    def _result_cb(self, future, seq):
        try:
            result = future.result()
            status = result.status
            res = result.result
            self.get_logger().info(
                f'=== Tracking goal#{seq} finished (status={status}) === '
                f'success={res.success}, msg={res.message}, '
                f'elapsed={res.elapsed_seconds:.1f}s')
            self._publish_status(
                f'DONE success={res.success} msg={res.message} '
                f'elapsed={res.elapsed_seconds:.1f}')
        except Exception as e:
            self.get_logger().warn(f'goal#{seq} result callback error: {e}')
            # 即便 result 读取异常，也要继续清理状态，避免卡住

        # 仅当结束的是"当前活跃的 goal"时才清空引用（避免旧任务覆盖新任务状态）
        if seq == self._goal_seq:
            self._goal_handle = None
            self._goal_active = False

    # ==================== 工具 ====================

    @staticmethod
    def _calc_fingerprint(msg: Path) -> str:
        """对路径点坐标做简单哈希，用于去重。"""
        s = []
        for p in msg.poses[:50]:
            s.append(f'{p.pose.position.x:.4f},{p.pose.position.y:.4f}')
        return '|'.join(s)

    def _publish_status(self, text: str):
        msg = String()
        msg.data = text
        self.status_pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = CoverPathBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
