#!/usr/bin/env python3
"""
反光板检测节点：订阅 PointCloud2 → intensity 过滤 → 欧氏聚类 → 输出到 RVIZ。

零额外依赖：仅 numpy + 标准库。
"""

import math
import struct
import sys

import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import PointCloud2, PointField
from visualization_msgs.msg import Marker, MarkerArray
from geometry_msgs.msg import Point
from std_msgs.msg import ColorRGBA, Header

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
    """将 PointCloud2 解析为 numpy 结构化数组。"""
    dtype = []
    offsets = {}
    for f in cloud.fields:
        if f.name not in ('x', 'y', 'z', 'intensity', 'ring'):
            continue
        fmt, size = _DATATYPES[f.datatype]
        dtype.append((f.name, fmt))
        offsets[f.name] = f.offset
    arr = np.frombuffer(cloud.data, dtype=np.dtype(dtype, align=True)).copy()
    return arr


# ─── 欧氏聚类（零依赖 BFS）───
def euclidean_cluster(points, tolerance=0.15, min_points=3):
    """对点集做欧氏聚类，返回簇列表。"""
    if len(points) == 0:
        return []
    # 构建空间哈希网格加速邻域搜索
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


# ─── 颜色表 ───
_COLORS = [
    (1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0),
    (1.0, 1.0, 0.0), (1.0, 0.0, 1.0), (0.0, 1.0, 1.0),
    (1.0, 0.5, 0.0), (0.5, 0.0, 1.0), (0.0, 0.5, 1.0),
    (0.5, 1.0, 0.0), (1.0, 0.0, 0.5), (0.0, 1.0, 0.5),
]


class ReflectorDetectorNode(Node):
    def __init__(self):
        super().__init__('reflector_detector')

        # ── 参数 ──
        self.declare_parameter('intensity_threshold', 200.0)
        self.declare_parameter('cluster_tolerance', 0.15)
        self.declare_parameter('min_cluster_points', 3)
        self.declare_parameter('max_reflectors', 20)
        self.declare_parameter('pointcloud_topic', '/tanwaylidar_pointcloud')

        self.intensity_th = self.get_parameter('intensity_threshold').value
        self.cluster_tol = self.get_parameter('cluster_tolerance').value
        self.min_pts = self.get_parameter('min_cluster_points').value
        self.max_ref = self.get_parameter('max_reflectors').value

        # ── 订阅 ──
        self.sub = self.create_subscription(
            PointCloud2,
            self.get_parameter('pointcloud_topic').value,
            self._on_cloud,
            10,
        )

        # ── 发布 ──
        # 1) 聚类后的反光板点云（每簇一种颜色）
        self.cloud_pub = self.create_publisher(PointCloud2, '/reflector_clusters', 10)
        # 2) 反光板中心点球体标记
        self.marker_pub = self.create_publisher(MarkerArray, '/reflector_markers', 10)

        self.get_logger().info(
            f'反光板检测: int_th={self.intensity_th}, '
            f'cluster_tol={self.cluster_tol}m, min_pts={self.min_pts}')

    def _on_cloud(self, msg: PointCloud2):
        # 1. 解析点云
        raw = read_points(msg)

        # 2. intensity 过滤
        if 'intensity' not in raw.dtype.names:
            self.get_logger().warn('点云无 intensity 字段，跳过')
            return

        mask_i = raw['intensity'] > self.intensity_th
        pts = np.column_stack([raw['x'][mask_i], raw['y'][mask_i], raw['z'][mask_i]])
        intensities = raw['intensity'][mask_i]

        if len(pts) == 0:
            return

        # 3. 聚类（只用 xy 平面距离）
        xy = pts[:, :2]
        cluster_indices = euclidean_cluster(xy, self.cluster_tol, self.min_pts)

        if not cluster_indices:
            return

        # 限制数量
        cluster_indices.sort(key=lambda c: -len(c))
        cluster_indices = cluster_indices[:self.max_ref]

        # 4. 发布聚类点云
        self._publish_cluster_cloud(msg.header, pts, intensities, cluster_indices)

        # 5. 发布中心点标记
        self._publish_markers(msg.header, xy, cluster_indices)

        self.get_logger().debug(
            f'检测到 {len(cluster_indices)} 个反光板', throttle_duration_sec=1.0)

    def _publish_cluster_cloud(self, header, pts, intensities, clusters):
        """构造每簇不同颜色的 PointCloud2 发布到 RVIZ。"""
        all_x, all_y, all_z = [], [], []
        all_rgb = []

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
        """发布球体标记到 RVIZ 显示反光板中心。"""
        ma = MarkerArray()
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
            m.lifetime.sec = 1  # 1 秒后消失（新帧刷新）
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
