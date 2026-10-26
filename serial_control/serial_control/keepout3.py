import rclpy
from rclpy.node import Node
import numpy as np
from sensor_msgs.msg import PointCloud2
import sensor_msgs_py.point_cloud2 as pc2
from std_msgs.msg import Header
import yaml
import os
import sys

class MultiPolygonBoundaryPublisher(Node):
    def __init__(self, map_name, path_name):
        super().__init__('multi_polygon_boundary_publisher')
        self._ready = False

        self.pub = self.create_publisher(PointCloud2, '/keepout_points', 10)

        # 路径拼接：用 os.path.join，避免 f-string 拼接路径
        base_dir = os.path.join('/home/ztl/Share/clean_robot/src/nav2_bringup/keepoutpath', map_name)
        os.makedirs(base_dir, exist_ok=True)  # 不存在则创建
        self.path_file = os.path.join(base_dir, f'{path_name}.yaml')

        self.get_logger().info(f'Loading polygons from: {self.path_file}')
        self.polygons = self.load_polygons()

        if not self.polygons or len(self.polygons) == 0:
            self.get_logger().error('No polygons loaded or file empty.')
            return

        # 检查每个多边形至少3个点
        for i, poly in enumerate(self.polygons):
            if len(poly) < 3:
                self.get_logger().error(f'Polygon {i} has less than 3 points, invalid.')
                return

        self.timer = self.create_timer(1.0, self.publish_boundary_points)
        self._ready = True

    @property
    def ready(self) -> bool:
        return self._ready

    def load_polygons(self):
        if not os.path.isfile(self.path_file):
            self.get_logger().error(f'YAML file not found: {self.path_file}')
            return None
        try:
            with open(self.path_file, 'r', encoding='utf-8') as f:
                data = yaml.safe_load(f)
        except Exception as e:
            self.get_logger().error(f'Failed to load yaml file: {e}')
            return None

        if not isinstance(data, list):
            self.get_logger().error('YAML content is not a list')
            return None

        polygons = []
        for item in data:
            pts = item.get('polygon')
            if not pts:
                self.get_logger().warn(f'Missing polygon key in item: {item}')
                continue
            poly_points = []
            for pt in pts:
                x = pt.get('x')
                y = pt.get('y')
                if x is None or y is None:
                    self.get_logger().warn(f'Invalid point in polygon: {pt}')
                    continue
                poly_points.append([float(x), float(y)])
            if poly_points:
                polygons.append(poly_points)
        return polygons

    def publish_boundary_points(self):
        all_points = []
        for polygon in self.polygons:
            points = self.generate_boundary_points_from_polygon(polygon, density=0.05)
            all_points.extend(points)

        header = Header()
        header.stamp = self.get_clock().now().to_msg()
        header.frame_id = 'map'

        pc2_msg = pc2.create_cloud_xyz32(header, all_points)
        self.pub.publish(pc2_msg)
        self.get_logger().info(f'Published total {len(all_points)} points for {len(self.polygons)} polygons')

    def generate_boundary_points_from_polygon(self, polygon, density=0.05):
        points = []
        num_points = len(polygon)
        for i in range(num_points):
            p1 = np.array(polygon[i])
            p2 = np.array(polygon[(i + 1) % num_points])
            edge_vec = p2 - p1
            dist = np.linalg.norm(edge_vec)
            if dist == 0:
                continue
            direction = edge_vec / dist
            steps = max(int(dist / density), 1)
            for step in range(steps + 1):
                pt = p1 + direction * step * density
                points.append([float(pt[0]), float(pt[1]), 0.0])
        return points

def main(args=None):
    rclpy.init(args=args)

    if len(sys.argv) < 3:
        print("Usage: ros2 run serial_control keepout3.py <map_name> <path_name>")
        rclpy.shutdown()
        return

    map_name = sys.argv[1]
    path_name = sys.argv[2]

    node = MultiPolygonBoundaryPublisher(map_name, path_name)
    if not node.ready:
        path_file = node.path_file if hasattr(node, 'path_file') else ''
        node.get_logger().error(
            f'Keepout not started. Please check keepout yaml exists: {path_file}'
        )
        node.destroy_node()
        rclpy.shutdown()
        return

    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()