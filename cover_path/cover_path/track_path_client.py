#!/usr/bin/env python3
"""TrackPath Action 客户端示例。

演示完整流程（网页端对接的参考实现）：
  1. 调 /compute_cover_path service 计算弓形覆盖路径
  2. 把返回的路径作为 goal 发给 /track_path action
  3. 持续接收 feedback，打印进度（阶段/百分比/剩余距离/是否阻塞）
  4. 打印最终 result

支持 Ctrl+C 中途取消（模拟网页"停止"按钮）。

用法:
    ros2 run cover_path track_path_client
    ros2 run cover_path track_path_client --cancel-after 5   # 5 秒后自动取消
"""
import argparse
import math
import sys

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from nav_msgs.msg import Path
from geometry_msgs.msg import PoseStamped

from cover_path_interfaces.srv import ComputeCoverPath
from cover_path_interfaces.action import TrackPath


class TrackPathClient(Node):
    def __init__(self, polygon, holes=None, navigate_to_start=True,
                 cancel_after=None):
        super().__init__('track_path_client')
        self.cancel_after = cancel_after
        self.navigate_to_start = navigate_to_start
        self._start_time = None

        # ---------- Action client ----------
        self._action_client = ActionClient(self, TrackPath, '/track_path')
        # ---------- 规划 Service client ----------
        self._srv_client = self.create_client(
            ComputeCoverPath, '/compute_cover_path')

        self.polygon = polygon
        self.holes = holes or []

    # ==================== 步骤1: 规划 ====================

    def plan(self) -> Path:
        if not self._srv_client.wait_for_service(timeout_sec=5.0):
            self.get_logger().error('/compute_cover_path service not available')
            return None

        req = ComputeCoverPath.Request()
        for x, y in self.polygon:
            p = req.polygon.add()
            p.x = float(x)
            p.y = float(y)
        for hole in self.holes:
            hp = req.holes.add()
            for x, y in hole:
                p = hp.points.add()
                p.x = float(x)
                p.y = float(y)

        self.get_logger().info('Computing coverage path...')
        fut = self._srv_client.call_async(req)
        rclpy.spin_until_future_complete(self, fut)
        if not fut.done() or fut.result() is None:
            self.get_logger().error('Planning failed')
            return None

        path = fut.result().path
        # 转成 nav_msgs/Path（service 返回的是自有 CoverPath 类型）
        nav_path = Path()
        nav_path.header.frame_id = 'map'
        nav_path.header.stamp = self.get_clock().now().to_msg()
        for wp in path.waypoints:
            pose = PoseStamped()
            pose.header = nav_path.header
            pose.pose.position.x = float(wp.x)
            pose.pose.position.y = float(wp.y)
            pose.pose.orientation.z = math.sin(float(wp.yaw) / 2.0)
            pose.pose.orientation.w = math.cos(float(wp.yaw) / 2.0)
            nav_path.poses.append(pose)
        self.get_logger().info(
            f'Planned path: {len(nav_path.poses)} waypoints')
        return nav_path

    # ==================== 步骤2: 发送跟踪 goal ====================

    def run(self, nav_path: Path):
        if not self._action_client.wait_for_server(timeout_sec=5.0):
            self.get_logger().error('/track_path action server not available')
            return

        goal = TrackPath.Goal()
        goal.path = nav_path
        goal.navigate_to_start = self.navigate_to_start

        self._start_time = self.get_clock().now()
        self.get_logger().info('Sending tracking goal...')
        send_fut = self._action_client.send_goal_async(
            goal, feedback_callback=self._feedback_cb)
        send_fut.add_done_callback(self._goal_response_cb)

    def _goal_response_cb(self, future):
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.get_logger().error('Goal rejected')
            return
        self.get_logger().info('Goal accepted, tracking...')
        self._gh = goal_handle
        goal_handle.get_result_async().add_done_callback(self._result_cb)

    def _feedback_cb(self, feedback_msg):
        fb = feedback_msg.feedback
        self.get_logger().info(
            f'[{fb.phase_name}] {fb.progress_percent:.0f}% '
            f'rem={fb.remaining_distance:.2f}m '
            f'pos=({fb.current_x:.2f},{fb.current_y:.2f}) '
            f'blocked={fb.obstacle_blocked}')

    def _result_cb(self, future):
        result = future.result()
        status = result.status
        res = result.result
        self.get_logger().info(
            f'=== DONE (status={status}) === '
            f'success={res.success}, msg={res.message}, '
            f'elapsed={res.elapsed_seconds:.1f}s')
        # 触发退出
        self._done = True

    # ==================== 主循环 ====================

    def spin_until_done(self):
        self._done = False
        while rclpy.ok() and not self._done:
            # 可选：到时间自动取消（模拟网页停止按钮）
            if (self.cancel_after is not None
                    and self._start_time is not None):
                elapsed = (self.get_clock().now() - self._start_time).seconds
                if elapsed >= self.cancel_after:
                    self.get_logger().info(
                        f'Auto-cancel after {self.cancel_after}s')
                    self._gh.cancel_goal()
                    self.cancel_after = None  # 只取消一次
            rclpy.spin_once(self, timeout_sec=0.1)


def main(args=None):
    parser = argparse.ArgumentParser(description='TrackPath action client')
    parser.add_argument('--polygon', type=str,
                        default='0,0 10,0 10,5 0,5',
                        help='多边形顶点: "x,y x,y ..."')
    parser.add_argument('--no-nav', action='store_true',
                        help='不 Nav2 导航到起点，直接原地跟踪')
    parser.add_argument('--cancel-after', type=int, default=None,
                        help='多少秒后自动取消（测试取消功能）')
    cli_args, ros_args = parser.parse_known_args()

    rclpy.init(args=ros_args)
    node = TrackPathClient(
        polygon=[tuple(map(float, p.split(',')))
                 for p in cli_args.polygon.split()],
        navigate_to_start=not cli_args.no_nav,
        cancel_after=cli_args.cancel_after,
    )
    try:
        nav_path = node.plan()
        if nav_path is None:
            return 1
        node.run(nav_path)
        node.spin_until_done()
    except KeyboardInterrupt:
        node.get_logger().info('Interrupted by user')
        if hasattr(node, '_gh') and node._gh is not None:
            node._gh.cancel_goal()
    finally:
        node.destroy_node()
        rclpy.shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
