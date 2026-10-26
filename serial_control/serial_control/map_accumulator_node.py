#!/usr/bin/env python3
"""3D 点云累积节点：把每帧雷达点云变换到 map 坐标系，体素降采样后叠加，发布完整 3D 地图。"""
import struct

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.duration import Duration
from sensor_msgs.msg import PointCloud2, PointField
from tf2_ros import Buffer, TransformListener


class MapAccumulatorNode(Node):
    def __init__(self):
        super().__init__('map_accumulator_node')

        self.declare_parameter('input_topic', '/tanwaylidar_pointcloud')
        self.declare_parameter('output_topic', '/accumulated_map')
        self.declare_parameter('target_frame', 'map')
        self.declare_parameter('voxel_size', 0.1)
        self.declare_parameter('publish_rate', 1.0)
        self.declare_parameter('max_points', 500000)

        input_topic = self.get_parameter('input_topic').value
        output_topic = self.get_parameter('output_topic').value
        self.target_frame = self.get_parameter('target_frame').value
        self.voxel_size = self.get_parameter('voxel_size').value
        self.max_points = self.get_parameter('max_points').value

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        # 累积点云：Nx4 数组 (x, y, z, intensity)
        self.accumulated = np.zeros((0, 4), dtype=np.float32)

        self.pub = self.create_publisher(PointCloud2, output_topic, 10)
        self.sub = self.create_subscription(PointCloud2, input_topic, self.cloud_callback, 10)

        rate = self.get_parameter('publish_rate').value
        self.timer = self.create_timer(1.0 / rate, self.publish_accumulated)

        self.get_logger().info(
            f"Accumulating '{input_topic}' -> '{output_topic}' "
            f"in '{self.target_frame}', voxel={self.voxel_size}m"
        )

    def cloud_callback(self, msg):
        # 查 TF
        try:
            transform = self.tf_buffer.lookup_transform(
                self.target_frame, msg.header.frame_id, msg.header.stamp,
                timeout=Duration(seconds=0.1))
        except Exception as e:
            self.get_logger().debug(f"TF lookup failed: {e}", throttle_duration_sec=2.0)
            return

        # 找字段偏移
        x_off = y_off = z_off = i_off = None
        for f in msg.fields:
            if f.name == 'x': x_off = f.offset
            elif f.name == 'y': y_off = f.offset
            elif f.name == 'z': z_off = f.offset
            elif f.name == 'intensity': i_off = f.offset
        if x_off is None or y_off is None or z_off is None:
            return

        point_step = msg.point_step
        n_points = msg.width
        raw = np.frombuffer(msg.data, dtype=np.uint8).reshape(n_points, point_step)

        # 提取 xyz（float32 = 4 bytes）
        xyz = np.zeros((n_points, 3), dtype=np.float32)
        xyz[:, 0] = raw[:, x_off:x_off + 4].copy().view(np.float32).ravel()
        xyz[:, 1] = raw[:, y_off:y_off + 4].copy().view(np.float32).ravel()
        xyz[:, 2] = raw[:, z_off:z_off + 4].copy().view(np.float32).ravel()

        # 提取 intensity
        if i_off is not None:
            intensity = raw[:, i_off:i_off + 4].copy().view(np.float32).ravel()
        else:
            intensity = np.zeros(n_points, dtype=np.float32)

        # 过滤 NaN/Inf
        valid = np.all(np.isfinite(xyz), axis=1)
        xyz = xyz[valid]
        intensity = intensity[valid]

        if len(xyz) == 0:
            return

        # 变换到 target_frame
        t = transform.transform.translation
        q = transform.transform.rotation
        qx, qy, qz, qw = q.x, q.y, q.z, q.w
        R = np.array([
            [1 - 2 * (qy * qy + qz * qz), 2 * (qx * qy - qz * qw), 2 * (qx * qz + qy * qw)],
            [2 * (qx * qy + qz * qw), 1 - 2 * (qx * qx + qz * qz), 2 * (qy * qz - qx * qw)],
            [2 * (qx * qz - qy * qw), 2 * (qy * qz + qx * qw), 1 - 2 * (qx * qx + qy * qy)],
        ], dtype=np.float32)

        xyz = xyz @ R.T + np.array([t.x, t.y, t.z], dtype=np.float32)

        # 合并到累积点云
        new_points = np.column_stack([xyz, intensity])
        combined = np.vstack([self.accumulated, new_points])

        # 体素降采样：每个体素只保留一个点
        vs = self.voxel_size
        keys = np.floor(combined[:, :3] / vs).astype(np.int64)
        # 编码为单一整数键
        encoded = keys[:, 0] * 10000000 + keys[:, 1] * 10000 + keys[:, 2]
        _, unique_idx = np.unique(encoded, return_index=True)

        self.accumulated = combined[unique_idx]

        # 限制总点数
        if len(self.accumulated) > self.max_points:
            # 随机采样
            idx = np.random.choice(len(self.accumulated), self.max_points, replace=False)
            self.accumulated = self.accumulated[idx]

        self.get_logger().info(
            f"Accumulated: {len(self.accumulated)} points", throttle_duration_sec=2.0)

    def publish_accumulated(self):
        if len(self.accumulated) == 0:
            return

        points = self.accumulated
        n = len(points)

        fields = [
            PointField(name='x', offset=0, datatype=PointField.FLOAT32, count=1),
            PointField(name='y', offset=4, datatype=PointField.FLOAT32, count=1),
            PointField(name='z', offset=8, datatype=PointField.FLOAT32, count=1),
            PointField(name='intensity', offset=12, datatype=PointField.FLOAT32, count=1),
        ]

        msg = PointCloud2()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.target_frame
        msg.height = 1
        msg.width = n
        msg.fields = fields
        msg.is_bigendian = False
        msg.point_step = 16
        msg.row_step = 16 * n
        msg.data = points.astype(np.float32).tobytes()
        msg.is_dense = True

        self.pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = MapAccumulatorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
