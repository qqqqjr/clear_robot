import sys
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import String
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
import tf2_ros
# import tf_transformations
from action_msgs.msg import GoalStatus
import math

class Nav2ClientNode(Node):
    def __init__(self, x, y, yaw):
        super().__init__('nav2_client_node')

        self.target_x = x
        self.target_y = y
        self.target_yaw = yaw

        self.status_pub = self.create_publisher(String, 'robot_nav_status', 10)

        self._action_client = ActionClient(self, NavigateToPose, 'navigate_to_pose')

        self.send_goal()

    def send_goal(self):
        self.get_logger().info(f'Sending goal: x={self.target_x}, y={self.target_y}, yaw={self.target_yaw}')
        if not self._action_client.wait_for_server(timeout_sec=5.0):
            self.get_logger().error('Action server not available!')
            self.status_pub.publish(String(data='Action server not available'))
            return

        goal_msg = NavigateToPose.Goal()
        goal_msg.pose.header.frame_id = 'map'
        goal_msg.pose.header.stamp = self.get_clock().now().to_msg()

        goal_msg.pose.pose.position.x = self.target_x
        goal_msg.pose.pose.position.y = self.target_y
        quat = tf_transformations.quaternion_from_euler(0, 0, self.target_yaw)
        goal_msg.pose.pose.orientation.x = quat[0]
        goal_msg.pose.pose.orientation.y = quat[1]
        goal_msg.pose.pose.orientation.z = quat[2]
        goal_msg.pose.pose.orientation.w = quat[3]

        self._send_goal_future = self._action_client.send_goal_async(
            goal_msg,
            feedback_callback=self.feedback_callback)
        self._send_goal_future.add_done_callback(self.goal_response_callback)

    def goal_response_callback(self, future):
        self.goal_handle = future.result()
        if not self.goal_handle.accepted:
            self.get_logger().error('Goal rejected')
            self.status_pub.publish(String(data='Goal rejected'))
            return

        self.get_logger().info('Goal accepted')
        self.status_pub.publish(String(data='Goal accepted'))
        self._get_result_future = self.goal_handle.get_result_async()
        self._get_result_future.add_done_callback(self.get_result_callback)

    def feedback_callback(self, feedback_msg):
        # 这里不再访问distance_to_goal和speed，简单打印反馈信息即可
        self.get_logger().info('Received feedback')

    def get_result_callback(self, future):
        result = future.result()
        status = result.status

        if status == GoalStatus.STATUS_SUCCEEDED:
            self.get_logger().info('Navigation succeeded!')
            self.status_pub.publish(String(data='Navigation succeeded'))
        else:
            self.get_logger().error(f'Navigation failed with status: {status}')
            self.status_pub.publish(String(data=f'Navigation failed with status: {status}'))

        # 导航结束后关闭节点和程序
        rclpy.shutdown()
        sys.exit(0)

def main(args=None):
    rclpy.init(args=args)
    import sys
    if len(sys.argv) < 4:
        print("Usage: ros2 run <pkg> <node> x y yaw")
        return
    try:
        x = float(sys.argv[1])
        y = float(sys.argv[2])
        yaw = float(sys.argv[3])
    except Exception as e:
        print(f"Invalid parameters: {e}")
        return

    node = Nav2ClientNode(x, y, yaw)
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
