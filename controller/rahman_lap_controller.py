#!/usr/bin/env python3
"""
Individual Trajectory Tracking Controller (Pure Pursuit + LiDAR Safety + PID Speed)
Author: Rahman Muhammad Masiur
Course: Autonomous Driving Final Project (Track 1)

Supports two profiles:
  - stability : Conservative speed profile for 10 consecutive collision-free laps (Test 1)
  - fast      : Aggressive speed profile for fastest lap time (Test 2)
"""

import csv
import math
import os
import sys
import time
import numpy as np

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Point
from sensor_msgs.msg import Imu, LaserScan
from std_msgs.msg import Float32


def quat_to_yaw(x: float, y: float, z: float, w: float) -> float:
    """Convert quaternion to planar yaw angle (radians)."""
    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    return math.atan2(siny_cosp, cosy_cosp)


class RahmanLapController(Node):
    def __init__(self, mode: str = 'stability', target_laps: int = 10):
        super().__init__('rahman_lap_controller')
        self.mode = mode
        self.target_laps = target_laps
        self.done = False

        base_dir = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
        wp_file = os.path.join(base_dir, 'waypoints', 'smoothed_path.csv')
        self.waypoints = self._load_waypoints(wp_file)
        self.direction_checked = False
        self.get_logger().info(f'Loaded {len(self.waypoints)} waypoints from {wp_file}')

        if self.mode == 'fast':
            self.base_speed = 2.0
            self.min_speed = 1.0
            self.lookahead_min = 0.85
            self.lookahead_gain = 0.30
            self.max_throttle = 0.38
        else:  # stability (Test 1 - tight pure path following, 0 collisions)
            self.base_speed = 1.00
            self.min_speed = 0.65
            self.lookahead_min = 0.45
            self.lookahead_gain = 0.15
            self.max_throttle = 0.22

        self.wheelbase = 0.324
        self.max_steer = 0.5236

        # PID gains for longitudinal speed
        self.kp = 0.35
        self.ki = 0.05
        self.kd = 0.02
        self.integral_err = 0.0
        self.prev_err = 0.0
        self.prev_time = time.time()

        # Vehicle state
        self.x = None
        self.y = None
        self.yaw = None
        self.speed = 0.0
        self.front_min = 10.0
        self.left_min = 10.0
        self.right_min = 10.0

        # Stuck recovery
        self.reverse_until = 0.0
        self.reverse_steer = 0.0
        self.last_check_time = time.time()
        self.last_check_pos = None

        # Lap timing state
        self.start_x = None
        self.start_y = None
        self.lap_count = 0
        self.lap_start_time = None
        self.lap_times = []
        self.left_start_zone = False
        self.start_zone_radius = 1.8

        # Publishers
        self.steer_pub = self.create_publisher(Float32, '/autodrive/f1tenth_1/steering_command', 10)
        self.throttle_pub = self.create_publisher(Float32, '/autodrive/f1tenth_1/throttle_command', 10)

        # Subscribers
        self.create_subscription(Point, '/autodrive/f1tenth_1/ips', self._ips_cb, 10)
        self.create_subscription(Imu, '/autodrive/f1tenth_1/imu', self._imu_cb, 10)
        self.create_subscription(Float32, '/autodrive/f1tenth_1/speed', self._speed_cb, 10)
        self.create_subscription(LaserScan, '/autodrive/f1tenth_1/lidar', self._lidar_cb, 10)

        self.timer = self.create_timer(0.02, self._control_loop)
        self.get_logger().info(f'RahmanLapController started in [{self.mode}] mode (target={self.target_laps} laps)')

    def _load_waypoints(self, path: str) -> np.ndarray:
        pts = []
        with open(path, 'r') as f:
            reader = csv.DictReader(f)
            for row in reader:
                pts.append([float(row['x']), float(row['y'])])
        return np.array(pts)

    def _ips_cb(self, msg: Point):
        self.x = msg.x
        self.y = msg.y
        if self.start_x is None:
            self.start_x = msg.x
            self.start_y = msg.y
            self.last_check_pos = (msg.x, msg.y)
            self.lap_start_time = time.time()

    def _imu_cb(self, msg: Imu):
        self.yaw = quat_to_yaw(
            msg.orientation.x, msg.orientation.y,
            msg.orientation.z, msg.orientation.w
        )

    def _speed_cb(self, msg: Float32):
        self.speed = msg.data

    def _lidar_cb(self, msg: LaserScan):
        r = np.array(msg.ranges, dtype=np.float32)
        r = np.where(np.isfinite(r) & (r > msg.range_min), r, msg.range_max)
        a = msg.angle_min + np.arange(len(r)) * msg.angle_increment
        front = r[np.abs(a) < 0.35]
        left = r[(a >= 0.25) & (a <= 1.2)]
        right = r[(a <= -0.25) & (a >= -1.2)]
        if len(front):
            self.front_min = float(np.min(front))
        if len(left):
            self.left_min = float(np.min(left))
        if len(right):
            self.right_min = float(np.min(right))

    def _update_lap_timer(self):
        if self.start_x is None or self.done:
            return
        now = time.time()
        dist_to_start = math.hypot(self.x - self.start_x, self.y - self.start_y)
        if dist_to_start > 4.0:
            self.left_start_zone = True
        elif self.left_start_zone and dist_to_start < self.start_zone_radius and (now - self.lap_start_time) > 8.0:
            lap_time = now - self.lap_start_time
            self.lap_start_time = now
            self.left_start_zone = False
            self.lap_count += 1
            self.lap_times.append(lap_time)
            best = min(self.lap_times)
            self.get_logger().info(
                f'LAP {self.lap_count}/{self.target_laps} COMPLETED | '
                f'Time: {lap_time:.3f} s | Best: {best:.3f} s'
            )
            if self.lap_count >= self.target_laps:
                self.get_logger().info(
                    f'=== TARGET REACHED ({self.target_laps} LAPS) | '
                    f'FASTEST LAP: {best:.3f} s ==='
                )
                self._publish_cmd(0.0, 0.0)
                self.done = True

    def _find_lookahead_point(self, lookahead: float):
        dists = np.hypot(self.waypoints[:, 0] - self.x, self.waypoints[:, 1] - self.y)
        nearest_idx = int(np.argmin(dists))
        n = len(self.waypoints)
        for offset in range(n):
            idx = (nearest_idx + offset) % n
            if dists[idx] >= lookahead:
                return self.waypoints[idx]
        return self.waypoints[(nearest_idx + 15) % n]

    def _publish_cmd(self, steer: float, throttle: float):
        s_msg = Float32()
        s_msg.data = float(np.clip(steer, -1.0, 1.0))
        t_msg = Float32()
        t_msg.data = float(np.clip(throttle, -0.5, self.max_throttle))
        self.steer_pub.publish(s_msg)
        self.throttle_pub.publish(t_msg)

    def _control_loop(self):
        if self.x is None or self.yaw is None or self.done:
            return

        if not self.direction_checked:
            dists = np.hypot(self.waypoints[:, 0] - self.x, self.waypoints[:, 1] - self.y)
            ni = int(np.argmin(dists))
            n = len(self.waypoints)
            fwd = self.waypoints[(ni + 5) % n] - self.waypoints[ni]
            if (math.cos(self.yaw) * fwd[0] + math.sin(self.yaw) * fwd[1]) < 0.0:
                self.waypoints = self.waypoints[::-1].copy()
                self.get_logger().info('Reversed waypoint order to match vehicle forward heading')
            self.direction_checked = True

        now = time.time()
        self._update_lap_timer()
        if self.done:
            return

        # Stuck detection & auto-reverse
        if now < self.reverse_until:
            self._publish_cmd(self.reverse_steer, -0.35)
            return
        if now - self.last_check_time > 2.5:
            moved = math.hypot(self.x - self.last_check_pos[0], self.y - self.last_check_pos[1])
            self.last_check_time = now
            self.last_check_pos = (self.x, self.y)
            if moved < 0.15 or self.front_min < 0.20:
                self.reverse_steer = -0.5 if self.left_min > self.right_min else 0.5
                self.reverse_until = now + 1.2
                self._publish_cmd(self.reverse_steer, -0.35)
                return

        # Adaptive Pure Pursuit
        lookahead = self.lookahead_min + self.lookahead_gain * abs(self.speed)
        target = self._find_lookahead_point(lookahead)

        dx = target[0] - self.x
        dy = target[1] - self.y
        local_x = math.cos(-self.yaw) * dx - math.sin(-self.yaw) * dy
        local_y = math.sin(-self.yaw) * dx + math.cos(-self.yaw) * dy

        ld_sq = max(local_x * local_x + local_y * local_y, 1e-4)
        curvature = 2.0 * local_y / ld_sq
        steer_angle = math.atan(self.wheelbase * curvature)
        steer_norm = steer_angle / self.max_steer

        # Pure path following (no LiDAR repulsion pushing off the planned centerline)
        # Curvature-aware target speed
        target_speed = max(
            self.min_speed,
            self.base_speed / (1.0 + 1.5 * abs(curvature))
        )

        # PID speed control
        dt = max(now - self.prev_time, 1e-3)
        self.prev_time = now

        err = target_speed - self.speed
        self.integral_err = np.clip(self.integral_err + err * dt, -2.0, 2.0)
        deriv = (err - self.prev_err) / dt
        self.prev_err = err

        ff = 0.16 * target_speed
        throttle = ff + self.kp * err + self.ki * self.integral_err + self.kd * deriv

        self._publish_cmd(steer_norm, throttle)


def main():
    mode = sys.argv[1] if len(sys.argv) > 1 else 'stability'
    laps = int(sys.argv[2]) if len(sys.argv) > 2 else (10 if mode == 'stability' else 3)
    rclpy.init()
    node = RahmanLapController(mode=mode, target_laps=laps)
    try:
        while rclpy.ok() and not node.done:
            rclpy.spin_once(node, timeout_sec=0.05)
    except KeyboardInterrupt:
        pass
    finally:
        node._publish_cmd(0.0, 0.0)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
