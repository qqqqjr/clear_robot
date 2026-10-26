#!/usr/bin/env python3
import math
import time
import threading
import queue

import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Twist, TransformStamped
from std_msgs.msg import String
from tf2_ros import TransformBroadcaster
from scipy.spatial.transform import Rotation

import serial
from serial.serialutil import SerialException


def crc(data: bytes) -> int:
    return sum(data) & 0xFF


def dEncoder(e: int, e0: int) -> int:
    diff = e - e0
    if diff > 32767:
        diff -= 65536
    elif diff < -32767:
        diff += 65536
    return diff


def quaternion_from_euler(roll, pitch, yaw):
    r = Rotation.from_euler('xyz', [roll, pitch, yaw])
    x, y, z, w = r.as_quat()
    return [x, y, z, w]


class ChassisNode(Node):
    def __init__(self):
        super().__init__('chassis_node')

        # ---------- 参数声明 ----------
        self.declare_parameter('serial_port', '/dev/ttyS4')
        self.declare_parameter('baudrate', 115200)
        self.declare_parameter('wheel_track', 0.36)
        self.declare_parameter('gear_reduction', 0.165)
        self.declare_parameter('publish_rate', 10.0)
        self.declare_parameter('acceleration_limit', 0.1)

        self.serial_port = self.get_parameter('serial_port').value
        self.baudrate = self.get_parameter('baudrate').value
        self.wheel_track = self.get_parameter('wheel_track').value
        self.gear_reduction = self.get_parameter('gear_reduction').value
        self.publish_rate = self.get_parameter('publish_rate').value
        self.acceleration_limit = self.get_parameter('acceleration_limit').value

        # ---------- 持久化打开串口 ----------
        try:
            self.ser = serial.Serial(
                port=self.serial_port,
                baudrate=self.baudrate,
                bytesize=8,
                timeout=0.05
            )
            self.get_logger().info(f"Opened serial port {self.serial_port}")
        except SerialException as e:
            self.get_logger().error(f"Failed to open serial port {self.serial_port}: {e}")
            raise

        # ---------- 里程计状态 ----------
        self.pub = self.create_publisher(Odometry, '/odom', 20)
        self.tf_broadcaster = TransformBroadcaster(self)

        self.x = 0.0
        self.y = 0.0
        self.th = 0.0

        self.lp0 = None
        self.rp0 = None
        self.time0 = None

        # ---------- 帧队列 + 后台读取线程 ----------
        self.frame_queue = queue.Queue(maxsize=50)
        self.reader_thread = threading.Thread(target=self._read_loop, daemon=True)
        self.reader_thread.start()

        self.timer = self.create_timer(1.0 / self.publish_rate, self.timer_callback)

        # ---------- 电机控制状态 ----------
        self.oldTime = time.time()
        self.oldX = 0.0
        self.is_brake = False

        self.cmd_vel_sub = self.create_subscription(
            Twist,
            '/cmd_vel',
            self.send_batholith,
            10)

        self.brake_sub = self.create_subscription(
            String,
            '/isbrake',
            self.brake_control,
            10)

        self.get_logger().info("ChassisNode started: odometry + motor control on one serial port")

    # ==================== 后台串口读取 ====================

    def _read_loop(self):
        """后台线程：持续从串口读取编码器帧，放入队列"""
        while rclpy.ok():
            try:
                frame = self._read_frame()
                if frame is not None:
                    try:
                        self.frame_queue.put(frame, timeout=0.1)
                    except queue.Full:
                        self.get_logger().warn("Frame queue full, dropping frame")
            except Exception as e:
                self.get_logger().error(f"Read loop error: {e}")
                time.sleep(0.1)

    def _read_frame(self):
        while rclpy.ok():
            byte = self.ser.read(1)
            if not byte:
                continue
            if byte[0] == 0xAA:
                rest = self.ser.read(35)
                if len(rest) != 35:
                    continue
                frame = byte + rest
                if frame[35] == 0xCC and crc(frame[0:34]) == frame[34]:
                    return frame
                else:
                    self.get_logger().debug("Invalid data frame received")

    # ==================== 里程计 ====================

    def timer_callback(self):
        """主线程：从队列取帧，计算发布里程计"""
        try:
            data = self.frame_queue.get_nowait()
        except queue.Empty:
            return

        # 清空积压帧，只保留最新
        while True:
            try:
                data = self.frame_queue.get_nowait()
            except queue.Empty:
                break

        now_time = self.get_clock().now()

        lp = int.from_bytes(data[5:7], 'big', signed=True)
        rp = int.from_bytes(data[7:9], 'big', signed=True)

        if self.lp0 is None or self.rp0 is None or self.time0 is None:
            self.lp0 = lp
            self.rp0 = rp
            self.time0 = now_time
            self.get_logger().info("Encoder counts initialized")
            return

        dlp = dEncoder(lp, self.lp0)
        drp = dEncoder(rp, self.rp0)

        self.get_logger().info(f"dlp={dlp}, drp={drp}")

        dl = dlp / 4096 * math.pi * self.gear_reduction
        dr = drp / 4096 * math.pi * self.gear_reduction

        dxy_ave = (dr + dl) / 2.0
        dth = (dl - dr) / self.wheel_track

        dx = dxy_ave * math.cos(self.th + dth / 2.0)
        dy = dxy_ave * math.sin(self.th + dth / 2.0)

        duration = now_time - self.time0
        dt = duration.nanoseconds / 1e9

        if dt <= 0:
            self.get_logger().warn("Non-positive dt, skipping update")
            return

        # 旋转中心偏移
        x_offset = 0.175
        y_offset = 0.0

        rot_c_x = self.x + x_offset * math.cos(self.th) - y_offset * math.sin(self.th)
        rot_c_y = self.y + x_offset * math.sin(self.th) + y_offset * math.cos(self.th)

        rot_c_x_new = rot_c_x + dx
        rot_c_y_new = rot_c_y + dy
        th_new = self.th + dth

        self.x = rot_c_x_new - x_offset * math.cos(th_new) + y_offset * math.sin(th_new)
        self.y = rot_c_y_new - x_offset * math.sin(th_new) - y_offset * math.cos(th_new)
        self.th = th_new

        v = dxy_ave / dt
        vth = dth / dt

        quaternion = quaternion_from_euler(0.0, 0.0, self.th)

        self.lp0 = lp
        self.rp0 = rp
        self.time0 = now_time

        odom = Odometry()
        odom.header.stamp = now_time.to_msg()
        odom.header.frame_id = "odom"
        odom.child_frame_id = "base_footprint"

        odom.pose.pose.position.x = self.x
        odom.pose.pose.position.y = self.y
        odom.pose.pose.position.z = 0.0

        odom.pose.pose.orientation.x = quaternion[0]
        odom.pose.pose.orientation.y = quaternion[1]
        odom.pose.pose.orientation.z = quaternion[2]
        odom.pose.pose.orientation.w = quaternion[3]

        odom.twist.twist.linear.x = v
        odom.twist.twist.linear.y = 0.0
        odom.twist.twist.angular.z = vth

        self.pub.publish(odom)

        t = TransformStamped()
        t.header.stamp = now_time.to_msg()
        t.header.frame_id = "odom"
        t.child_frame_id = "base_footprint"
        t.transform.translation.x = self.x
        t.transform.translation.y = self.y
        t.transform.translation.z = 0.0
        t.transform.rotation.x = quaternion[0]
        t.transform.rotation.y = quaternion[1]
        t.transform.rotation.z = quaternion[2]
        t.transform.rotation.w = quaternion[3]

        self.tf_broadcaster.sendTransform(t)

    # ==================== 电机控制 ====================

    def _motor_crc(self, data: bytes) -> bytes:
        s = sum(data) & 0xff
        return s.to_bytes(1, 'big')

    def send_batholith(self, msg: Twist):
        isbrake_byte = b"\x11" if self.is_brake else b"\x02"

        x = msg.linear.x * 1000  # m/s -> mm/s
        th = msg.angular.z  # rad/s

        time0 = time.time()
        dx = (time0 - self.oldTime) * self.acceleration_limit * 1000

        if (x - self.oldX) > dx:
            x = dx + self.oldX
        if (x - self.oldX) < -dx:
            if self.oldX <= 0:
                x = self.oldX - dx
            elif self.oldX > 0 and x <= 0:
                x = 0

        self.oldTime = time0
        self.oldX = x

        # 方案1：正常计算（如果转向反了，尝试方案2或方案3）
        left = int(x - th * self.wheel_track * 1000 / 2.0)
        right = int(x + th * self.wheel_track * 1000 / 2.0)

        left_h = ((left & 0xff00) >> 8).to_bytes(1, 'big')
        left_l = (left & 0x00ff).to_bytes(1, 'big')
        right_h = ((right & 0xff00) >> 8).to_bytes(1, 'big')
        right_l = (right & 0x00ff).to_bytes(1, 'big')

        buffer = b"\xAA\x55\x01\x03\x0B" + left_h + left_l + right_h + right_l + isbrake_byte + b"\x00"
        buffer += self._motor_crc(buffer) + b"\xCC"

        try:
            self.ser.write(buffer)
            self.get_logger().info(f"Sent command: left={left}, right={right}, linear_x={x}, angular_z={th}")
        except SerialException as e:
            self.get_logger().error(f"Failed to write to serial port: {e}")

    def brake_control(self, msg: String):
        if msg.data == "ok":
            self.is_brake = True
        else:
            self.is_brake = False


def main(args=None):
    rclpy.init(args=args)
    node = ChassisNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if hasattr(node, 'ser') and node.ser.is_open:
            node.ser.close()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
