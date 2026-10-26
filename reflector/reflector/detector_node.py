#!/usr/bin/env python3
"""
反光板检测节点：订阅 PointCloud2 → intensity 过滤 → 欧氏聚类 → 输出到 RVIZ。

零额外依赖：仅 numpy + 标准库。
"""

import struct
import sys

import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import PointCloud2, PointField
from visualization_msgs.msg import Marker, MarkerArray
from geometry_msgs.msg import Point
from std_msgs.msg import ColorRGBA

# ─── PointCloud2 字段解析 ───
_DATATYPES = {
    PointField.INT8:    ('b', 1),
    PointField.UINT8:   ('B', 1),
    PointField.INT16:   ('h', 2),
    PointField.UINT16:  ('H', 2),
    PointField.INT32:   ('i', 4),
    PointField.UINT32:  ('I', 4),
    PointField.FLOAT32: ('f', 4),
    PointField.FLOAT64: ('d', 8),
}


def read_points(cloud: PointCloud2):
    """快速解析 x/y/z/intensity，按 field offset 正确对齐，缓存 dtype。"""
    tag = (cloud.point_step, tuple(sorted((f.name, f.offset, f.datatype) for f in cloud.fields)))
    if not hasattr(read_points, '_cache') or read_points._cache[0] != tag:
        # 构建只含 x/y/z/intensity 的精简 dtype（含空隙填充）
        wanted = {'x', 'y', 'z', 'intensity', 'echo'}
        sorted_f = sorted(cloud.fields, key=lambda f: f.offset)
        spec = []; prev_end = 0
        for f in sorted_f:
            if f.name not in wanted:
                continue
            if f.offset > prev_end:
                spec.append((f'_p{prev_end}', f'V{f.offset - prev_end}'))
            spec.append((f.name, _DATATYPES[f.datatype][0]))
            prev_end = f.offset + _DATATYPES[f.datatype][1]
        if prev_end < cloud.point_step:
            spec.append(('_ptail', f'V{cloud.point_step - prev_end}'))
        read_points._cache = (tag, np.dtype(spec))
    return np.frombuffer(cloud.data, dtype=read_points._cache[1])


# ─── 欧氏聚类（零依赖 BFS + 网格加速）───
def euclidean_cluster(points, tolerance=0.15, min_points=3):
    """对点集做欧氏聚类，返回簇列表（每簇是索引列表）。"""
    if len(points) == 0:
        return []
    cell_size = tolerance
    grid = {}
    for i, (x, y) in enumerate(points):
        cx, cy = int(x / cell_size), int(y / cell_size)
        grid.setdefault((cx, cy), []).append(i)

    def neighbors(idx):
        x, y = points[idx]
        cx, cy = int(x / cell_size), int(y / cell_size)
        result = []
        for dx in (-1, 0, 1):
            for dy in (-1, 0, 1):
                for ni in grid.get((cx + dx, cy + dy), []):
                    if ni == idx:
                        continue
                    nx, ny = points[ni]
                    if (x - nx) ** 2 + (y - ny) ** 2 < tolerance ** 2:
                        result.append(ni)
        return result

    visited = [False] * len(points)
    clusters = []
    for i in range(len(points)):
        if visited[i]:
            continue
        cluster = []
        queue = [i]
        visited[i] = True
        while queue:
            cur = queue.pop()
            cluster.append(cur)
            for nb in neighbors(cur):
                if not visited[nb]:
                    visited[nb] = True
                    queue.append(nb)
        if len(cluster) >= min_points:
            clusters.append(cluster)
    return clusters


_COLORS = [
    (1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0),
    (1.0, 1.0, 0.0), (1.0, 0.0, 1.0), (0.0, 1.0, 1.0),
    (1.0, 0.5, 0.0), (0.5, 0.0, 1.0), (0.0, 0.5, 1.0),
    (0.5, 1.0, 0.0), (1.0, 0.0, 0.5), (0.0, 1.0, 0.5),
]


class ReflectorDetectorNode(Node):
    def __init__(self):
        super().__init__('reflector_detector')

        self.declare_parameter('intensity_threshold', 120.0)
        self.declare_parameter('cluster_tolerance', 0.15)
        self.declare_parameter('min_cluster_points', 3)
        self.declare_parameter('max_reflectors', 20)
        self.declare_parameter('pointcloud_topic', '/tanwaylidar_pointcloud')

        self.intensity_th = self.get_parameter('intensity_threshold').value
        self.cluster_tol = self.get_parameter('cluster_tolerance').value
        self.min_pts = self.get_parameter('min_cluster_points').value
        self.max_ref = self.get_parameter('max_reflectors').value

        self.sub = self.create_subscription(
            PointCloud2,
            self.get_parameter('pointcloud_topic').value,
            self._on_cloud,
            1,  # qos depth=1，只留最新帧
        )

        self.cloud_pub = self.create_publisher(PointCloud2, '/reflector_clusters', 10)
        self.marker_pub = self.create_publisher(MarkerArray, '/reflector_markers', 10)

        self.get_logger().info(
            f'反光板检测: int_th={self.intensity_th}, '
            f'cluster_tol={self.cluster_tol}m, min_pts={self.min_pts}')

        self._debug_logged = False

    def _on_cloud(self, msg: PointCloud2):
        raw = read_points(msg)

        if 'intensity' not in raw.dtype.names:
            self.get_logger().warn('点云无 intensity 字段', throttle_duration_sec=5.0)
            return

        # 首次打印字段信息
        if not self._debug_logged:
            self._debug_logged = True
            self.get_logger().info(f'点云: point_step={msg.point_step}, 字段={list(raw.dtype.names)}')

        # intensity 过滤
        mask_i = raw['intensity'] > self.intensity_th
        n_high = int(np.sum(mask_i))
        if n_high == 0:
            self.get_logger().info(
                f'无高亮点 (总{len(raw)}点, max_I={raw["intensity"].max():.0f})',
                throttle_duration_sec=10.0)
            return

        pts = np.column_stack([raw['x'][mask_i], raw['y'][mask_i], raw['z'][mask_i]])
        xy = pts[:, :2]

        # 聚类
        cluster_indices = euclidean_cluster(xy, self.cluster_tol, self.min_pts)

        if not cluster_indices:
            self.get_logger().info(
                f'{n_high} 点无法成簇', throttle_duration_sec=10.0)
            return

        cluster_indices.sort(key=lambda c: -len(c))
        cluster_indices = cluster_indices[:self.max_ref]
        n_clusters = len(cluster_indices)

        # 只在簇数变化时打印详情
        if not hasattr(self, '_last_n') or self._last_n != n_clusters:
            self._last_n = n_clusters
            cx = float(np.mean(xy[cluster_indices[0], 0]))
            cy = float(np.mean(xy[cluster_indices[0], 1]))
            self.get_logger().info(
                f'检测到 {n_clusters} 簇, 最近 ({cx:+.2f}, {cy:+.2f}) '
                f'points={len(cluster_indices[0])} (高亮={n_high}/{len(raw)})')

        self._publish_cluster_cloud(msg.header, pts, cluster_indices)
        self._publish_markers(msg.header, xy, cluster_indices)

    def _publish_cluster_cloud(self, header, pts, clusters):
        all_x, all_y, all_z, all_rgb = [], [], [], []

        for ci, cl in enumerate(clusters):
            r, g, b = _COLORS[ci % len(_COLORS)]
            rgb = (int(r * 255) << 16) | (int(g * 255) << 8) | int(b * 255)
            for idx in cl:
                all_x.append(float(pts[idx][0]))
                all_y.append(float(pts[idx][1]))
                all_z.append(float(pts[idx][2]))
                all_rgb.append(rgb)

        n = len(all_x)
        data = bytearray()
        for i in range(n):
            data.extend(struct.pack('fffI', all_x[i], all_y[i], all_z[i], all_rgb[i]))

        out = PointCloud2()
        out.header = header
        out.fields = [
            PointField(name='x', offset=0, datatype=PointField.FLOAT32, count=1),
            PointField(name='y', offset=4, datatype=PointField.FLOAT32, count=1),
            PointField(name='z', offset=8, datatype=PointField.FLOAT32, count=1),
            PointField(name='rgb', offset=12, datatype=PointField.UINT32, count=1),
        ]
        out.point_step = 16
        out.row_step = out.point_step * n
        out.width = n
        out.height = 1
        out.is_dense = True
        out.is_bigendian = sys.byteorder == 'big'
        out.data = bytes(data)
        self.cloud_pub.publish(out)

    def _publish_markers(self, header, xy, clusters):
        ma = MarkerArray()
        # 先删旧标记
        for i in range(self.max_ref):
            clr = Marker()
            clr.header = header
            clr.ns = 'reflector'
            clr.id = i
            clr.action = Marker.DELETE
            ma.markers.append(clr)
        # 添加新标记
        for ci, cl in enumerate(clusters):
            cx = float(np.mean(xy[cl, 0]))
            cy = float(np.mean(xy[cl, 1]))
            r, g, b = _COLORS[ci % len(_COLORS)]

            m = Marker()
            m.header = header
            m.ns = 'reflector'
            m.id = ci
            m.type = Marker.SPHERE
            m.action = Marker.ADD
            m.pose.position = Point(x=cx, y=cy, z=0.05)
            m.pose.orientation.w = 1.0
            m.scale.x = 0.10
            m.scale.y = 0.10
            m.scale.z = 0.05
            m.color = ColorRGBA(r=r, g=g, b=b, a=0.8)
            ma.markers.append(m)
        self.marker_pub.publish(ma)


def main(args=None):
    rclpy.init(args=args)
    node = ReflectorDetectorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
