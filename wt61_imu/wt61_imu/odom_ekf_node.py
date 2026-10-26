#!/usr/bin/env python3
"""
里程计 EKF 融合节点：轮速 vx + IMU wz → 融合 /odom。

订阅:
  /wheel_odom   — 轮式里程计 (用 twist.linear.x)
  /imu_data_raw — IMU (用 angular_velocity.z)

发布:
  /odom         — 融合后里程计
  TF odom → base_footprint

状态 x = [x, y, yaw, vx, wz]
EKF: Predict(运动模型) → Update(vx + wz)
"""

import math
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSDurabilityPolicy
from geometry_msgs.msg import TransformStamped, Quaternion
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu
from tf2_ros import TransformBroadcaster

N = 5
X, Y, YAW, VX, WZ = range(N)


def norm_angle(a: float) -> float:
    while a > math.pi:
        a -= 2.0 * math.pi
    while a < -math.pi:
        a += 2.0 * math.pi
    return a


class OdomEkfNode(Node):
    def __init__(self):
        super().__init__('odom_ekf_node')

        # ---- 参数 ----
        self.declare_parameter('wheel_topic', '/wheel_odom')
        self.declare_parameter('imu_topic', '/imu_data_raw')
        self.declare_parameter('odom_topic', '/odom')
        self.declare_parameter('publish_rate', 20.0)
        self.declare_parameter('publish_tf', True)
        self.declare_parameter('max_dt', 0.2)

        # 观测噪声
        self.declare_parameter('r_vx', 0.01)
        self.declare_parameter('r_wz', 0.005)

        # 过程噪声
        self.declare_parameter('q_x', 0.01)
        self.declare_parameter('q_y', 0.01)
        self.declare_parameter('q_yaw', 0.02)
        self.declare_parameter('q_vx', 0.05)
        self.declare_parameter('q_wz', 0.02)

        # IMU 零偏估计
        self.declare_parameter('bias_samples', 200)
        self.declare_parameter('bias_timeout', 5.0)

        wheel_topic = self.get_parameter('wheel_topic').value
        imu_topic = self.get_parameter('imu_topic').value
        odom_topic = self.get_parameter('odom_topic').value
        self._publish_tf = self.get_parameter('publish_tf').value
        self._max_dt = self.get_parameter('max_dt').value
        rate = self.get_parameter('publish_rate').value

        self._r_vx = self.get_parameter('r_vx').value
        self._r_wz = self.get_parameter('r_wz').value

        q_diag = np.array([
            self.get_parameter('q_x').value,
            self.get_parameter('q_y').value,
            self.get_parameter('q_yaw').value,
            self.get_parameter('q_vx').value,
            self.get_parameter('q_wz').value,
        ])

        bias_n = self.get_parameter('bias_samples').value
        bias_t = self.get_parameter('bias_timeout').value

        # ---- EKF 初始化 ----
        self._x = np.zeros(N)
        self._P = np.diag([0.1, 0.1, 0.5, 0.5, 0.5])
        self._Q = np.diag(q_diag)

        # ---- 时间管理 ----
        self._last_t = None
        self._init = False

        # ---- IMU 零偏 ----
        self._bias = 0.0
        self._bias_buf = []
        self._bias_done = False
        self._bias_start = None
        self._bias_n = bias_n
        self._bias_t = bias_t

        # ---- QoS (IMU 用 BEST_EFFORT，和 imu_node 一致) ----
        sensor_qos = QoSProfile(
            depth=10,
            reliability=QoSReliabilityPolicy.BEST_EFFORT,
            durability=QoSDurabilityPolicy.VOLATILE,
        )

        # ---- 订阅 ----
        self.create_subscription(Odometry, wheel_topic, self._on_wheel, 10)
        self.create_subscription(Imu, imu_topic, self._on_imu, sensor_qos)

        # ---- 发布 ----
        self._pub = self.create_publisher(Odometry, odom_topic, 10)
        self._tf = TransformBroadcaster(self) if self._publish_tf else None

        self.create_timer(1.0 / rate, self._publish)

        self.get_logger().info(
            f'里程计EKF启动 | wheel={wheel_topic} imu={imu_topic} -> {odom_topic}'
        )

    # ============================================================
    # EKF 核心
    # ============================================================

    def _predict(self, t: float):
        if self._last_t is None:
            self._last_t = t
            self._init = True
            return
        dt = t - self._last_t
        if dt <= 0.0:
            return
        if dt > self._max_dt:
            dt = self._max_dt

        x, y, yaw, vx, wz = self._x
        dth = wz * dt
        mid = yaw + 0.5 * dth

        self._x[X] = x + vx * math.cos(mid) * dt
        self._x[Y] = y + vx * math.sin(mid) * dt
        self._x[YAW] = norm_angle(yaw + dth)

        # 雅可比 F
        c, s = math.cos(mid), math.sin(mid)
        F = np.eye(N)
        F[X, YAW] = -vx * s * dt
        F[X, VX] = c * dt
        F[X, WZ] = -vx * s * 0.5 * dt * dt
        F[Y, YAW] = vx * c * dt
        F[Y, VX] = s * dt
        F[Y, WZ] = vx * c * 0.5 * dt * dt
        F[YAW, WZ] = dt

        self._P = F @ self._P @ F.T + self._Q
        self._last_t = t

    def _update(self, z: float, idx: int, r: float):
        H = np.zeros((1, N))
        H[0, idx] = 1.0
        y = z - (H @ self._x)[0]
        S = H @ self._P @ H.T + r
        K = self._P @ H.T / S[0, 0]
        self._x += (K * y).ravel()
        self._x[YAW] = norm_angle(self._x[YAW])
        self._P = (np.eye(N) - K @ H) @ self._P

    # ============================================================
    # 回调
    # ============================================================

    def _on_imu(self, msg: Imu):
        raw = msg.angular_velocity.z
        now = self.get_clock().now()

        if not self._bias_done:
            if self._bias_start is None:
                self._bias_start = now
                self.get_logger().info('估计 IMU 零偏中，请保持静止...')
            self._bias_buf.append(raw)
            if (len(self._bias_buf) >= self._bias_n or
                    (now - self._bias_start).nanoseconds / 1e9 >= self._bias_t):
                self._bias = sum(self._bias_buf) / len(self._bias_buf)
                self._bias_done = True
                self.get_logger().info(
                    f'IMU 零偏: {self._bias:.6f} rad/s ({len(self._bias_buf)} 帧)'
                )
            return

        t = self._stamp(msg.header.stamp)
        self._predict(t)
        self._update(raw - self._bias, WZ, self._r_wz)

    def _on_wheel(self, msg: Odometry):
        vx = msg.twist.twist.linear.x
        t = self._stamp(msg.header.stamp)
        self._predict(t)
        self._update(vx, VX, self._r_vx)

    # ============================================================
    # 定时发布
    # ============================================================

    def _publish(self):
        if not self._init or not self._bias_done:
            return

        now = self.get_clock().now()
        self._predict(now.nanoseconds * 1e-9)

        x, y, yaw, vx, wz = self._x
        stamp = now.to_msg()
        q = self._yaw_to_quat(yaw)

        odom = Odometry()
        odom.header.stamp = stamp
        odom.header.frame_id = 'odom'
        odom.child_frame_id = 'base_footprint'
        odom.pose.pose.position.x = float(x)
        odom.pose.pose.position.y = float(y)
        odom.pose.pose.orientation = q
        odom.twist.twist.linear.x = float(vx)
        odom.twist.twist.angular.z = float(wz)

        p = self._P
        odom.pose.covariance[0] = float(p[X, X])
        odom.pose.covariance[7] = float(p[Y, Y])
        odom.pose.covariance[35] = float(p[YAW, YAW])
        odom.twist.covariance[0] = float(p[VX, VX])
        odom.twist.covariance[35] = float(p[WZ, WZ])

        self._pub.publish(odom)

        if self._tf is not None:
            t = TransformStamped()
            t.header.stamp = stamp
            t.header.frame_id = 'odom'
            t.child_frame_id = 'base_footprint'
            t.transform.translation.x = float(x)
            t.transform.translation.y = float(y)
            t.transform.rotation = q
            self._tf.sendTransform(t)

    # ============================================================
    # 工具
    # ============================================================

    @staticmethod
    def _stamp(stamp) -> float:
        return float(stamp.sec) + float(stamp.nanosec) * 1e-9

    @staticmethod
    def _yaw_to_quat(yaw: float) -> Quaternion:
        q = Quaternion()
        q.z = math.sin(yaw * 0.5)
        q.w = math.cos(yaw * 0.5)
        return q


def main(args=None):
    rclpy.init(args=args)
    node = OdomEkfNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
