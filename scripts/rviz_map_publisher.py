#!/usr/bin/env python3
"""
Publishes the Track 1 OccupancyGrid (/map), Dijkstra Raw Path (/raw_path),
PCHIP Smoothed Path (/smoothed_path), and live Car 1 / Car 2 markers (/car_markers)
with TRANSIENT_LOCAL QoS so RViz2 immediately displays the full map & paths.
"""

import csv
import os
import yaml
import numpy as np
from PIL import Image

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from geometry_msgs.msg import Point, PoseStamped
from nav_msgs.msg import OccupancyGrid, Path
from visualization_msgs.msg import Marker, MarkerArray


def load_csv(path: str):
    with open(path, 'r') as f:
        return [(float(r['x']), float(r['y'])) for r in csv.DictReader(f)]


class RvizMapPublisher(Node):
    def __init__(self):
        super().__init__('rviz_map_publisher')
        base = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))

        latched = QoSProfile(
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE,
        )
        self.map_pub = self.create_publisher(OccupancyGrid, '/map', latched)
        self.raw_pub = self.create_publisher(Path, '/raw_path', latched)
        self.smooth_pub = self.create_publisher(Path, '/smoothed_path', latched)
        self.marker_pub = self.create_publisher(MarkerArray, '/car_markers', 10)

        self.c1 = None
        self.c2 = None
        self.create_subscription(Point, '/autodrive/f1tenth_1/ips', lambda m: setattr(self, 'c1', (m.x, m.y)), 10)
        self.create_subscription(Point, '/autodrive/f1tenth_2/ips', lambda m: setattr(self, 'c2', (m.x, m.y)), 10)

        self._publish_map(os.path.join(base, 'maps', 'Track1_Exact.yaml'))
        self.raw_pub.publish(self._make_path(load_csv(os.path.join(base, 'waypoints', 'raw_path.csv'))))
        self.smooth_pub.publish(self._make_path(load_csv(os.path.join(base, 'waypoints', 'smoothed_path.csv'))))

        self.create_timer(0.1, self._publish_markers)
        self.get_logger().info('RViz2 Map, Raw Path, Smoothed Path & Live Car Markers ready on /map, /raw_path, /smoothed_path, /car_markers')

    def _publish_map(self, yaml_path: str):
        with open(yaml_path, 'r') as f:
            meta = yaml.safe_load(f)
        pgm_path = os.path.join(os.path.dirname(yaml_path), meta['image'])
        img = np.flipud(np.array(Image.open(pgm_path).convert('L')))
        h, w = img.shape

        occ = np.full((h, w), -1, dtype=np.int8)
        occ[img >= 200] = 0
        occ[img < 128] = 100

        msg = OccupancyGrid()
        msg.header.frame_id = 'map'
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.info.resolution = float(meta['resolution'])
        msg.info.width = int(w)
        msg.info.height = int(h)
        msg.info.origin.position.x = float(meta['origin'][0])
        msg.info.origin.position.y = float(meta['origin'][1])
        msg.info.origin.orientation.w = 1.0
        msg.data = occ.flatten().tolist()
        self.map_pub.publish(msg)

    def _make_path(self, pts) -> Path:
        p = Path()
        p.header.frame_id = 'map'
        p.header.stamp = self.get_clock().now().to_msg()
        for x, y in pts:
            ps = PoseStamped()
            ps.header = p.header
            ps.pose.position.x = float(x)
            ps.pose.position.y = float(y)
            ps.pose.orientation.w = 1.0
            p.poses.append(ps)
        return p

    def _publish_markers(self):
        arr = MarkerArray()
        for idx, (pos, col) in enumerate([(self.c1, (1.0, 0.2, 0.2)), (self.c2, (0.2, 0.7, 1.0))], 1):
            if pos is None:
                continue
            m = Marker()
            m.header.frame_id = 'map'
            m.header.stamp = self.get_clock().now().to_msg()
            m.id = idx
            m.type = Marker.SPHERE
            m.action = Marker.ADD
            m.pose.position.x = float(pos[0])
            m.pose.position.y = float(pos[1])
            m.pose.position.z = 0.15
            m.pose.orientation.w = 1.0
            m.scale.x = 0.35
            m.scale.y = 0.35
            m.scale.z = 0.20
            m.color.r, m.color.g, m.color.b, m.color.a = col[0], col[1], col[2], 1.0
            arr.markers.append(m)
        if arr.markers:
            self.marker_pub.publish(arr)


def main():
    rclpy.init()
    node = RvizMapPublisher()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
