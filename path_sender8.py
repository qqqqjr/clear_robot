import os
import sys
import signal
import threading
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import Path
from nav2_msgs.action import FollowPath, ComputePathThroughPoses
from rclpy.action import ActionClient
from std_msgs.msg import String
from sensor_msgs.msg import LaserScan
import yaml
from nav2_msgs.srv import ClearEntireCostmap
import numpy as np


class PathSender(Node):
    def __init__(self):
        super().__init__('path_sender')

        self.declare_parameter('map_name', 'default_map')
        self.declare_parameter('task_name', 'default_task')
        self.declare_parameter('file_name', 'recorded_path1.yaml')

        map_name = self.get_parameter('map_name').get_parameter_value().string_value
        task_name = self.get_parameter('task_name').get_parameter_value().string_value
        file_name_param = self.get_parameter('file_name').get_parameter_value().string_value
        if not file_name_param.endswith('.yaml'):
            file_name_param += '.yaml'

        base_dir = f'/home/unitree/Share/B2Robot/B2_robot/src/b2_nav/paths/{map_name}/{task_name}'
        self.path_file = os.path.join(base_dir, file_name_param)
        self.get_logger().info(f'PathSender will load path from: {self.path_file}')

        self.keypoints = self.load_keypoints_from_yaml(self.path_file)
        if not self.keypoints:
            self.get_logger().error('No keypoints loaded, exiting.')
            rclpy.shutdown()
            sys.exit(1)

        # 清理全局代价地图服务客户端
        self.clear_global_entire_costmap_client = self.create_client(
            ClearEntireCostmap,
            '/global_costmap/clear_entirely_global_costmap'
        )
        self.get_logger().info('Waiting for /global_costmap/clear_entirely_global_costmap service...')
        while not self.clear_global_entire_costmap_client.wait_for_service(timeout_sec=1.0):
            self.get_logger().warn('Waiting for /global_costmap/clear_entirely_global_costmap service...')
        self.get_logger().info('/global_costmap/clear_entirely_global_costmap service available.')

        self.clear_global_entire_costmap_once()

        self._follow_path_client = ActionClient(self, FollowPath, '/follow_path')
        self.get_logger().info('Waiting for follow_path action server...')
        self._follow_path_client.wait_for_server()
        self.get_logger().info('Connected to follow_path action server')

        self._planner_client = ActionClient(self, ComputePathThroughPoses, 'compute_path_through_poses')
        self.get_logger().info('Waiting for compute_path_through_poses action server...')
        self._planner_client.wait_for_server()
        self.get_logger().info('Connected to compute_path_through_poses action server')

        self.sent_goal = False
        self.retry_count = 0
        self.max_retries = 3
        self.waiting_for_result = False
        self.current_goal_handle = None

        self.nav_status_pub = self.create_publisher(String, '/robot_nav_status', 10)

        self.is_shutting_down = False

        signal.signal(signal.SIGINT, self.signal_handler)

        # === 安全急停 + 自动重规划 ===
        self.declare_parameter('safety_distance', 0.15)
        self.declare_parameter('emergency_stop_rate', 50.0)
        self.declare_parameter('replan_cooldown', 2.0)
        self.declare_parameter('check_angle_min', -90.0)
        self.declare_parameter('check_angle_max', 90.0)

        self.safety_distance = self.get_parameter('safety_distance').value
        self.stop_rate = self.get_parameter('emergency_stop_rate').value
        self.replan_cooldown = self.get_parameter('replan_cooldown').value
        self.check_angle_min = self.get_parameter('check_angle_min').value
        self.check_angle_max = self.get_parameter('check_angle_max').value

        self.cmd_vel_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.scan_sub = self.create_subscription(LaserScan, '/scan', self.scan_callback, 10)

        self.emergency_stop = False
        self.replanning = False
        self.last_replan_time = self.get_clock().now()

        self.stop_timer = self.create_timer(1.0 / self.stop_rate, self.stop_timer_callback)

        self.get_logger().info(
            f'Safety stop armed: distance<{self.safety_distance}m, '
            f'rate={self.stop_rate}Hz, '
            f'angle=[{self.check_angle_min}, {self.check_angle_max}]'
        )

        self.call_planner_action()

    # ==================== 安全急停 + 重规划 ====================

    def scan_callback(self, msg):
        ranges = np.array(msg.ranges, dtype=np.float32)
        valid = (ranges >= msg.range_min) & (ranges <= msg.range_max) & np.isfinite(ranges)
        if not np.any(valid):
            return

        angles = msg.angle_min + np.arange(len(ranges)) * msg.angle_increment
        angle_mask = (angles >= np.radians(self.check_angle_min)) & \
                     (angles <= np.radians(self.check_angle_max))
        check_mask = valid & angle_mask

        if np.any(check_mask):
            min_range = np.min(ranges[check_mask])
            if min_range < self.safety_distance:
                now = self.get_clock().now()
                elapsed = (now - self.last_replan_time).nanoseconds / 1e9
                if not self.replanning and elapsed > self.replan_cooldown:
                    self.trigger_emergency_stop_and_replan(min_range)

    def trigger_emergency_stop_and_replan(self, min_range):
        self.get_logger().warn(
            f'Obstacle at {min_range:.3f}m < {self.safety_distance}m! '
            f'Emergency stop + replanning...'
        )
        self.emergency_stop = True
        self.replanning = True
        self.last_replan_time = self.get_clock().now()

        nav_msg = String()
        nav_msg.data = 'Emergency stop: obstacle too close, replanning...'
        self.nav_status_pub.publish(nav_msg)

        # 取消当前 FollowPath
        if self.current_goal_handle is not None:
            self.get_logger().info('Cancelling current FollowPath goal...')
            cancel_future = self.current_goal_handle.cancel_goal_async()
            self.current_goal_handle = None
        self.waiting_for_result = False

        # 延迟 0.5s 后重规划（等机器人停稳 + costmap 更新）
        threading.Timer(0.5, self.replan_from_current).start()

    def stop_timer_callback(self):
        if self.emergency_stop:
            self.cmd_vel_pub.publish(Twist())

    def replan_from_current(self):
        self.get_logger().info('Clearing global costmap and replanning from current position...')

        # 清全局 costmap，去掉旧的障碍标记
        self.clear_global_entire_costmap_once()

        # use_start=False: 规划器用机器人当前位置作为起点
        goal_msg = ComputePathThroughPoses.Goal()
        goal_msg.goals = [self.create_pose_from_keypoint(kp) for kp in self.keypoints[1:]]
        goal_msg.use_start = False

        self.get_logger().info(f'Sending replan request with {len(goal_msg.goals)} waypoints...')
        send_goal_future = self._planner_client.send_goal_async(goal_msg)
        send_goal_future.add_done_callback(self.replan_response_callback)

    def replan_response_callback(self, future):
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.get_logger().error('Replan goal rejected by server')
            self.emergency_stop = False
            self.replanning = False
            return
        self.get_logger().info('Replan accepted, waiting for result...')
        get_result_future = goal_handle.get_result_async()
        get_result_future.add_done_callback(self.replan_result_callback)

    def replan_result_callback(self, future):
        result = future.result().result
        path = result.path
        status = future.result().status

        if status == 4:  # SUCCEEDED
            self.get_logger().info(f'Replan succeeded! New path with {len(path.poses)} poses')
            # 停止急停，恢复导航
            self.emergency_stop = False
            self.replanning = False
            self.send_path(path)
        else:
            self.get_logger().error(f'Replan failed with status: {status}')
            self.emergency_stop = False
            self.replanning = False

            fail_msg = String()
            fail_msg.data = f'Replan failed with status: {status}'
            self.nav_status_pub.publish(fail_msg)

            if self.retry_count < self.max_retries:
                self.retry_count += 1
                self.get_logger().info(f'Retrying, attempt {self.retry_count}/{self.max_retries}')
                threading.Timer(1.0, self.call_planner_action).start()
            else:
                self.get_logger().error('Max retries reached, giving up.')
                final_msg = String()
                final_msg.data = 'Navigation failed'
                self.nav_status_pub.publish(final_msg)
                self.shutdown_and_exit()

    # ==================== 原有导航逻辑 ====================

    def clear_global_entire_costmap_once(self):
        self.get_logger().info('Calling clear_entirely_global_costmap service...')
        req = ClearEntireCostmap.Request()
        future = self.clear_global_entire_costmap_client.call_async(req)
        rclpy.spin_until_future_complete(self, future)
        if future.result() is not None:
            self.get_logger().info('Global entire costmap cleared successfully.')
        else:
            self.get_logger().error('Failed to clear entire global costmap.')

    def load_keypoints_from_yaml(self, filepath):
        try:
            with open(filepath, 'r') as f:
                data = yaml.safe_load(f)
            path_points = data.get('path_points', [])
            keypoints = []
            for item in path_points:
                pos = item.get('position', {})
                ori = item.get('orientation', {})
                keypoints.append({
                    'position': {
                        'x': float(pos.get('x', 0.0)),
                        'y': float(pos.get('y', 0.0)),
                        'z': float(pos.get('z', 0.0)),
                    },
                    'orientation': {
                        'x': float(ori.get('x', 0.0)),
                        'y': float(ori.get('y', 0.0)),
                        'z': float(ori.get('z', 0.0)),
                        'w': float(ori.get('w', 1.0)),
                    }
                })
            self.get_logger().info(f'Loaded {len(keypoints)} keypoints from {filepath}')
            return keypoints
        except Exception as e:
            self.get_logger().error(f'Failed to load path file: {e}')
            return []

    def create_pose_from_keypoint(self, keypoint):
        p = PoseStamped()
        p.header.frame_id = 'map'
        p.pose.position.x = keypoint['position']['x']
        p.pose.position.y = keypoint['position']['y']
        p.pose.position.z = keypoint['position'].get('z', 0.0)
        p.pose.orientation.x = keypoint['orientation']['x']
        p.pose.orientation.y = keypoint['orientation']['y']
        p.pose.orientation.z = keypoint['orientation']['z']
        p.pose.orientation.w = keypoint['orientation']['w']
        return p

    def call_planner_action(self):
        goal_msg = ComputePathThroughPoses.Goal()
        goal_msg.start = self.create_pose_from_keypoint(self.keypoints[0])
        goal_msg.goals = [self.create_pose_from_keypoint(kp) for kp in self.keypoints[1:]]
        goal_msg.use_start = True

        self.get_logger().info(f'Sending ComputePathThroughPoses goal with {len(goal_msg.goals)} waypoints...')
        send_goal_future = self._planner_client.send_goal_async(goal_msg)
        send_goal_future.add_done_callback(self.planner_response_callback)

    def planner_response_callback(self, future):
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.get_logger().error('ComputePathThroughPoses goal rejected by server')
            return
        self.get_logger().info('ComputePathThroughPoses goal accepted, waiting for result...')
        get_result_future = goal_handle.get_result_async()
        get_result_future.add_done_callback(self.planner_result_callback)

    def planner_result_callback(self, future):
        result = future.result().result
        path = result.path
        status = future.result().status

        if status == 4:  # SUCCEEDED
            self.get_logger().info(f'Received planned path with {len(path.poses)} poses')
            self.send_path(path)
        else:
            self.get_logger().error(f'Navigation failed with status: {status}')
            fail_msg = String()
            fail_msg.data = f'Navigation failed with status: {status}'
            self.nav_status_pub.publish(fail_msg)

    def send_path(self, path: Path):
        if not path or not path.poses:
            self.get_logger().error('Empty path received, cannot send goal')
            return

        if self.waiting_for_result:
            self.get_logger().warn('Already waiting for navigation result, not sending new path')
            return

        goal_msg = FollowPath.Goal()
        goal_msg.path = path

        self.get_logger().info(f'Sending FollowPath goal with {len(path.poses)} poses')
        send_goal_future = self._follow_path_client.send_goal_async(goal_msg, feedback_callback=self.feedback_callback)
        send_goal_future.add_done_callback(self.follow_path_goal_response_callback)

        self.waiting_for_result = True
        self.sent_goal = True

    def follow_path_goal_response_callback(self, future):
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.get_logger().error('FollowPath goal rejected by server')
            self.waiting_for_result = False
            return
        self.get_logger().info('FollowPath goal accepted, waiting for result...')
        self.current_goal_handle = goal_handle
        get_result_future = goal_handle.get_result_async()
        get_result_future.add_done_callback(self.follow_path_result_callback)

    def follow_path_result_callback(self, future):
        result = future.result()
        status = future.result().status

        self.waiting_for_result = False
        self.current_goal_handle = None

        if status == 4:  # SUCCEEDED
            self.get_logger().info('Navigation succeeded!')
            self.retry_count = 0
            success_msg = String()
            success_msg.data = 'Navigation succeeded'
            self.nav_status_pub.publish(success_msg)
            self.shutdown_and_exit()
        else:
            self.get_logger().error(f'Navigation failed with status: {status}')
            fail_msg = String()
            fail_msg.data = f'Navigation failed with status: {status}'
            self.nav_status_pub.publish(fail_msg)

            if self.retry_count < self.max_retries:
                self.retry_count += 1
                self.get_logger().info(f'Retrying navigation, attempt {self.retry_count}/{self.max_retries} after 1 second delay')
                threading.Timer(1.0, self.call_planner_action).start()
            else:
                self.get_logger().error('Reached max retry attempts, giving up.')
                final_fail_msg = String()
                final_fail_msg.data = 'Navigation failed'
                self.nav_status_pub.publish(final_fail_msg)
                self.shutdown_and_exit()

    def feedback_callback(self, feedback_msg):
        feedback = feedback_msg.feedback
        distance = feedback.distance_to_goal
        speed = feedback.speed
        self.get_logger().info(f"Distance to goal: {distance:.2f} m, Speed: {speed:.2f} m/s")

    def signal_handler(self, sig, frame):
        if self.is_shutting_down:
            self.get_logger().warn('Shutdown already in progress, ignoring signal.')
            return
        self.is_shutting_down = True
        self.get_logger().info('SIGINT received, cancelling navigation and shutting down...')

        cancel_msg = String()
        cancel_msg.data = 'Navigation task cancelled by user'
        self.nav_status_pub.publish(cancel_msg)

        if self.current_goal_handle is not None:
            cancel_future = self.current_goal_handle.cancel_goal_async()
            cancel_future.add_done_callback(self.cancel_done_and_shutdown)
        else:
            self.get_logger().info('No active goal to cancel, shutting down immediately.')
            self.shutdown_and_exit()

    def cancel_done_and_shutdown(self, future):
        cancel_response = future.result()
        if len(cancel_response.goals_canceling) > 0:
            self.get_logger().info('Navigation goal cancel request accepted')
        else:
            self.get_logger().warn('Navigation goal cancel request rejected or no goals to cancel')
        self.shutdown_and_exit()

    def shutdown_and_exit(self):
        self.get_logger().info('Shutting down rclpy and exiting...')
        rclpy.shutdown()
        sys.exit(0)


def main(args=None):
    rclpy.init(args=args)
    node = PathSender()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
