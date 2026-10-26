"""
reflector_injector.py
订阅 /scan 和 /rslidar_points，从 raw buffer 矢量化提取反光板点并注入 /scan2。
"""
import math

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan, PointCloud2
import sensor_msgs_py.point_cloud2 as pc2
import numpy as np

# sensor_msgs PointField datatype
_FLOAT32 = 7
_UINT8 = 2
_FLOAT64 = 8
DT_SIZES = {1: 1, 2: 1, 3: 2, 4: 2, 5: 4, 6: 4, 7: 4, 8: 8}


class ReflectorInjector(Node):
    def __init__(self):
        super().__init__('reflector_injector')
        for p, v in [('reflector_min_height', -1.8), ('reflector_max_height', 0.0),
                     ('intensity_min', 60.0), ('intensity_max', 255.0)]:
            self.declare_parameter(p, v)
        self.ref_min_h = self.get_parameter('reflector_min_height').value
        self.ref_max_h = self.get_parameter('reflector_max_height').value
        self.int_min = self.get_parameter('intensity_min').value
        self.int_max = self.get_parameter('intensity_max').value
        self.latest_scan = None

        self.scan_sub = self.create_subscription(LaserScan, '/scan', self.scan_cb, 10)
        self.cloud_sub = self.create_subscription(
            PointCloud2, '/rslidar_points', self.cloud_cb,
            rclpy.qos.qos_profile_sensor_data)
        self.pub = self.create_publisher(
            LaserScan, '/scan2',
            rclpy.qos.QoSProfile(depth=10, reliability=rclpy.qos.ReliabilityPolicy.RELIABLE))
        self.pub3 = self.create_publisher(
            LaserScan, '/scan3',
            rclpy.qos.QoSProfile(depth=10, reliability=rclpy.qos.ReliabilityPolicy.RELIABLE))

    def scan_cb(self, msg):
        self.latest_scan = msg

    # ---------- raw buffer 读取 ----------
    def _field_offset(self, fields, name):
        for f in fields:
            if f.name == name:
                return f.offset, f.datatype
        return None, None

    def _read_float32(self, raw, off, pt_step):
        """从 (N, pt_step) raw buffer 中抽 float32 字段"""
        return np.frombuffer(raw[:, off:off + 4].ravel().tobytes(), dtype=np.float32)

    def _read_intensity(self, raw, off, dtype, pt_step, default=255.0):
        if off is None:
            n = raw.shape[0]
            return np.full(n, default, dtype=np.float32)
        if dtype == _FLOAT32:
            return self._read_float32(raw, off, pt_step)
        if dtype == _UINT8:
            return raw[:, off].astype(np.float32)
        if dtype == _FLOAT64:
            buf = np.frombuffer(raw[:, off:off + 8].ravel().tobytes(), dtype=np.float64)
            return buf.astype(np.float32)
        return np.full(raw.shape[0], default, dtype=np.float32)

    def cloud_cb(self, msg: PointCloud2):
        if self.latest_scan is None:
            return
        scan = self.latest_scan
        n = len(scan.ranges)
        if n == 0:
            return

        n_pts = msg.width * msg.height
        if n_pts == 0:
            self.pub.publish(scan)
            return

        # 一次性把整包 reshape 成 (N, point_step)
        raw = np.frombuffer(msg.data, dtype=np.uint8)
        if len(raw) == n_pts * msg.point_step:
            raw = raw.reshape(n_pts, msg.point_step)
        else:
            # 有 padding，保守回退
            self.pub.publish(scan)
            return

        pt_step = msg.point_step
        off_x, _ = self._field_offset(msg.fields, 'x')
        off_y, _ = self._field_offset(msg.fields, 'y')
        off_z, _ = self._field_offset(msg.fields, 'z')
        off_i, dt_i = self._field_offset(msg.fields, 'intensity')

        x = self._read_float32(raw, off_x, pt_step)
        y = self._read_float32(raw, off_y, pt_step)
        z = self._read_float32(raw, off_z, pt_step)
        intens = self._read_intensity(raw, off_i, dt_i, pt_step)
        del raw

        # ---- 矢量化过滤 ----
        total = len(z)
        mask_h = (z >= self.ref_min_h) & (z <= self.ref_max_h)
        n_h = mask_h.sum()
        if n_h == 0:
            self.get_logger().info(f'高度过滤: {total}→0, 全丢', throttle_duration_sec=3)
            self.pub.publish(scan)
            return

        mask_i = (intens >= self.int_min) & (intens <= self.int_max)
        mask = mask_h & mask_i
        n_hi = mask.sum()
        if n_hi == 0:
            # 打印实际强度范围帮助调参
            sample_z = z[mask_h]
            sample_i = intens[mask_h]
            self.get_logger().info(
                f'高度{int(n_h)}→强度{self.int_min}~{self.int_max}: 0个 '
                f'(实际强度 {sample_i.min():.0f}~{sample_i.max():.0f})',
                throttle_duration_sec=3)
            self.pub.publish(scan)
            return

        x, y = x[mask], y[mask]
        r = np.sqrt(x * x + y * y)
        ang = np.arctan2(y, x)
        mask_ra = (r >= scan.range_min) & (r <= scan.range_max) & \
                  (ang >= scan.angle_min) & (ang <= scan.angle_max)
        n_ra = mask_ra.sum()
        if n_ra == 0:
            self.get_logger().info(
                f'高强{int(n_hi)}→距离/角度: 0, 全丢 '
                f'(r:{r.min():.1f}~{r.max():.1f} a:{ang.min():.2f}~{ang.max():.2f})',
                throttle_duration_sec=3)
            self.pub.publish(scan)
            return

        ang, r = ang[mask_ra], r[mask_ra]
        idx = np.round((ang - scan.angle_min) / scan.angle_increment).astype(int)
        valid = (idx >= 0) & (idx < n)
        idx, r = idx[valid], r[valid]

        # ---- 注入 + 膨胀（加粗反光板特征） ----
        smear = 2  # 膨胀半径（bins），0=不膨胀
        merged = np.array(scan.ranges, dtype=np.float32)
        injected = 0
        for i in range(len(idx)):
            for j in range(-smear, smear + 1):
                k = idx[i] + j
                if 0 <= k < n:
                    d = r[i] / math.cos(j * scan.angle_increment)  # 补偿角度偏移
                    if not np.isfinite(merged[k]) or d < merged[k]:
                        merged[k] = d
                        injected += 1

        self.get_logger().info(
            f'反光板: 总{total}→高{n_h}→强{n_hi}→距角{int(n_ra)}→注入{injected}',
            throttle_duration_sec=3)

        out = LaserScan()
        out.header = scan.header
        out.angle_min = scan.angle_min
        out.angle_max = scan.angle_max
        out.angle_increment = scan.angle_increment
        out.time_increment = scan.time_increment
        out.scan_time = scan.scan_time
        out.range_min = scan.range_min
        out.range_max = scan.range_max
        out.ranges = merged.tolist()
        out.intensities = [0.0] * n
        self.pub.publish(out)

        # /scan3: 只显示反光板点，其余填 0.0
        ref_only = [float(merged[i]) if merged[i] != scan.ranges[i] and np.isfinite(merged[i])
                    else 0.0 for i in range(n)]
        out3 = LaserScan()
        out3.header = scan.header
        out3.angle_min = scan.angle_min
        out3.angle_max = scan.angle_max
        out3.angle_increment = scan.angle_increment
        out3.time_increment = scan.time_increment
        out3.scan_time = scan.scan_time
        out3.range_min = scan.range_min
        out3.range_max = scan.range_max
        out3.ranges = ref_only
        out3.intensities = [0.0] * n
        self.pub3.publish(out3)


def main():
    rclpy.init()
    rclpy.spin(ReflectorInjector())
    rclpy.shutdown()

if __name__ == '__main__':
    main()
