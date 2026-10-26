#!/usr/bin/env python3
import math
import time

import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
# from tf2_ros import TransformBroadcaster
# from geometry_msgs.msg import TransformStamped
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


class OdomNode(Node):
    def __init__(self):
        super().__init__('odom_node')

        self.declare_parameter('serial_port', '/dev/ttyS4')
        self.declare_parameter('baudrate', 115200)
        self.declare_parameter('wheel_track', 0.50)       # URDF: y=±0.25
        self.declare_parameter('wheel_diameter', 0.165)    # URDF: radius=0.085
        # 线位移修正系数：实测距离 / 里程计读数（仅作用于线位移，不影响角位移）。
        # 例：实测 108cm、里程计读数 100cm -> 1.08
        self.declare_parameter('odom_scale', 1.08)
        self.declare_parameter('publish_rate', 30.0)  # Hz

        self.serial_port = self.get_parameter('serial_port').value
        self.baudrate = self.get_parameter('baudrate').value
        self.wheel_track = self.get_parameter('wheel_track').value
        self.wheel_diameter = self.get_parameter('wheel_diameter').value
        self.odom_scale = self.get_parameter('odom_scale').value
        self.publish_rate = self.get_parameter('publish_rate').value

        self.pub = self.create_publisher(Odometry, '/wheel_odom', 20)
        # TF 由融合节点统一发布，这里不再发布
        # self.tf_broadcaster = TransformBroadcaster(self)

        self.x = 0.0
        self.y = 0.0
        self.th = 0.0

        self.lp0 = None
        self.rp0 = None
        self.time0 = None

        self.rx_buffer = bytearray()
        self.frame_len = 36  # 0xAA + 34 bytes payload + CRC + 0xCC
        self._no_data_count = 0

        # \u6301\u4e45\u5316\u6253\u5f00\u4e32\u53e3\uff0c\u907f\u514d\u9891\u7e41\u5f00\u5173\u5bfc\u81f4\u65ad\u8fde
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

        self.timer = self.create_timer(1.0 / self.publish_rate, self.timer_callback)

    def read_frame(self, ser):
        """非阻塞读取：从串口取可用数据放入缓冲区，扫描完整帧，找不到返回 None。"""
        n = ser.in_waiting
        if n:
            self.rx_buffer.extend(ser.read(n))
        else:
            byte = ser.read(1)
            if byte:
                self.rx_buffer.extend(byte)

        # 缓冲区过长（超过10帧）仍未找到帧头，丢弃旧数据防止无限增长
        if len(self.rx_buffer) > self.frame_len * 10:
            self.rx_buffer = self.rx_buffer[-self.frame_len:]

        while len(self.rx_buffer) >= self.frame_len:
            idx = self.rx_buffer.find(0xAA)
            if idx < 0:
                self.rx_buffer.clear()
                break
            if idx > 0:
                del self.rx_buffer[:idx]

            if len(self.rx_buffer) < self.frame_len:
                break

            frame = bytes(self.rx_buffer[:self.frame_len])
            del self.rx_buffer[:self.frame_len]

            if (frame[-1] == 0xCC and
                    crc(frame[0:self.frame_len - 2]) == frame[self.frame_len - 2]):
                return frame
            else:
                self.get_logger().debug(
                    f"Invalid frame: tail=0x{frame[-1]:02X}, "
                    f"crc_calc=0x{crc(frame[0:-2]):02X}, "
                    f"crc_recv=0x{frame[-2]:02X}"
                )
                continue

        return None

    def timer_callback(self):
        data = self.read_frame(self.ser)
        if data is None:
            self._no_data_count += 1
            if self._no_data_count % 20 == 1:
                self.get_logger().warn(
                    f"No valid frame received (count={self._no_data_count}). "
                    f"Check serial port / baudrate / protocol."
                )
            return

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

        dl = dlp / 4096 * math.pi * self.wheel_diameter
        dr = drp / 4096 * math.pi * self.wheel_diameter

        dxy_ave = (dr + dl) / 2.0
        dth = (dl - dr) / self.wheel_track

        # 只修正线位移，不动角位移（系数来自直线标定）
        dxy_ave *= self.odom_scale

        dxy_ave = dxy_ave  # 前后反

        dx = dxy_ave * math.cos(self.th + dth / 2.0)
        dy = dxy_ave * math.sin(self.th + dth / 2.0)

        duration = now_time - self.time0
        dt = duration.nanoseconds / 1e9

        if dt <= 0:
            self.get_logger().warn("Non-positive dt, skipping update")
            return

        # 标准差速驱动积分，旋转中心 = base_footprint 中心
        self.x += dx
        self.y += dy
        self.th += dth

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

        # TF 由融合节点统一发布
        # t = TransformStamped()
        # t.header.stamp = now_time.to_msg()
        # t.header.frame_id = "odom"
        # t.child_frame_id = "base_footprint"
        # t.transform.translation.x = self.x
        # t.transform.translation.y = self.y
        # t.transform.translation.z = 0.0
        # t.transform.rotation.x = quaternion[0]
        # t.transform.rotation.y = quaternion[1]
        # t.transform.rotation.z = quaternion[2]
        # t.transform.rotation.w = quaternion[3]
        # self.tf_broadcaster.sendTransform(t)


def main(args=None):
    rclpy.init(args=args)
    node = OdomNode()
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