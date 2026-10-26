import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import Odometry
from rclpy.qos import QoSProfile, ReliabilityPolicy

class ScanQoSBridge(Node):
    def __init__(self):
        super().__init__('scan_qos_bridge')

        self.latest_odom_stamp = None

        # 订阅 odom，只取时间戳
        self.sub_odom = self.create_subscription(
            Odometry,
            '/odom',
            self.odom_callback,
            10)

        # 订阅 scan，BEST_EFFORT
        qos_sub = QoSProfile(depth=10)
        qos_sub.reliability = ReliabilityPolicy.BEST_EFFORT

        self.sub_scan = self.create_subscription(
            LaserScan,
            '/scan_reflector',
            self.scan_callback,
            qos_sub)

        # 发布 scan，RELIABLE
        qos_pub = QoSProfile(depth=10)
        qos_pub.reliability = ReliabilityPolicy.RELIABLE

        self.pub = self.create_publisher(LaserScan, '/scan_reflector1', qos_pub)

        self.get_logger().info(
            'scan_qos_bridge: /scan_reflector → /scan_reflector1 '
            '(QoS修复 + 时间戳同步到odom)')

    def odom_callback(self, msg):
        self.latest_odom_stamp = msg.header.stamp

    def scan_callback(self, msg):
        if self.latest_odom_stamp is not None:
            # 用最新 odom 时间戳替换，和 odom 同源时钟，collator 不会丢帧
            msg.header.stamp = self.latest_odom_stamp
        else:
            msg.header.stamp = self.get_clock().now().to_msg()
        self.pub.publish(msg)

def main(args=None):
    rclpy.init(args=args)
    node = ScanQoSBridge()
    rclpy.spin(node)
    rclpy.shutdown()

if __name__ == '__main__':
    main()
