#!/usr/bin/env python3
"""
Live Always-on-Top Telemetry HUD Popup (Font Size 10) for Single-Car Track 1 Tests (runtrack1).
Displays real-time:
  - Mode (stability / fast) & Active Rosbag
  - Lap Progress (e.g. 10/1), Last Lap, Best Lap
  - Current Speed, Top Speed, Average Speed (m/s)
  - Collisions (LiDAR < 0.16 m)
"""

import json
import math
import os
import sys
import threading
import time
import tkinter as tk

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Point
from sensor_msgs.msg import LaserScan


class SingleCarHudNode(Node):
    def __init__(self):
        super().__init__('single_car_hud_node')
        self.prev_xy = None
        self.prev_t = None
        self.speed = 0.0
        self.top_speed = 0.0
        self.speed_sum = 0.0
        self.speed_cnt = 0
        self.collisions = 0
        self.in_collision = False
        self.create_subscription(Point, '/autodrive/f1tenth_1/ips', self._ips_cb, 10)
        self.create_subscription(LaserScan, '/autodrive/f1tenth_1/lidar', self._lidar_cb, 10)

    def _ips_cb(self, msg: Point):
        now = time.monotonic()
        if self.prev_xy is not None and self.prev_t is not None:
            dt = now - self.prev_t
            if dt >= 0.08:
                v = math.hypot(msg.x - self.prev_xy[0], msg.y - self.prev_xy[1]) / dt
                if v < 10.0:
                    self.speed = 0.7 * v + 0.3 * self.speed
                    if self.speed > self.top_speed:
                        self.top_speed = self.speed
                    if self.speed > 0.10:
                        self.speed_sum += self.speed
                        self.speed_cnt += 1
                self.prev_xy = (msg.x, msg.y)
                self.prev_t = now
        else:
            self.prev_xy = (msg.x, msg.y)
            self.prev_t = now

    def _lidar_cb(self, msg: LaserScan):
        valid = [r for r in msg.ranges if math.isfinite(r) and r > msg.range_min]
        if not valid:
            return
        min_r = min(valid)
        if min_r < 0.16:
            if not self.in_collision:
                self.collisions += 1
                self.in_collision = True
        elif min_r > 0.24:
            self.in_collision = False

    @property
    def avg_speed(self) -> float:
        return (self.speed_sum / self.speed_cnt) if self.speed_cnt > 0 else 0.0


def main():
    summary_path = sys.argv[1] if len(sys.argv) > 1 else os.path.join(
        os.path.dirname(os.path.dirname(os.path.abspath(__file__))), 'docs', 'single_car_summary.json'
    )
    bag_name = os.path.basename(sys.argv[2]) if len(sys.argv) > 2 else 'recording...'
    mode = sys.argv[3] if len(sys.argv) > 3 else 'stability'
    target_laps = int(sys.argv[4]) if len(sys.argv) > 4 else 10

    rclpy.init()
    node = SingleCarHudNode()
    threading.Thread(target=rclpy.spin, args=(node,), daemon=True).start()

    root = tk.Tk()
    root.title('F1TENTH Track 1 — Live HUD')
    root.configure(bg='#0f172a')
    root.attributes('-topmost', True)
    root.geometry('430x460+1470+35')

    font10 = ('DejaVu Sans Mono', 10)
    font10_bold = ('DejaVu Sans Mono', 10, 'bold')

    tk.Label(
        root, text=f'F1TENTH TRACK 1 — LIVE HUD ({mode.upper()})',
        bg='#1e293b', fg='#38bdf8', font=font10_bold, anchor='w', padx=8, pady=4
    ).pack(fill='x')

    body = tk.Label(
        root, text='Waiting for telemetry...', bg='#0f172a', fg='#f8fafc',
        font=font10, justify='left', anchor='nw', padx=8, pady=6
    )
    body.pack(fill='both', expand=True)

    last_summary = {}

    def refresh():
        nonlocal last_summary
        try:
            if os.path.exists(summary_path):
                with open(summary_path) as f:
                    last_summary = json.load(f)
        except Exception:
            pass

        laps = last_summary.get('lap_times', [])
        lap_stats = last_summary.get('lap_stats', [])
        best = f"{last_summary['fastest_lap']:.3f} s" if last_summary.get('fastest_lap') else '--'
        last_lt = f"{laps[-1]:.3f} s" if laps else '--'
        tgt = last_summary.get('target_laps', target_laps)

        lines = [
            f"ROSBAG       : {bag_name}",
            f"{'-'*38}",
            f"Lap          : {tgt}/{len(laps)}",
            f"Speed        : {node.speed:6.2f} m/s",
            f"Top Speed    : {node.top_speed:6.2f} m/s",
            f"Average Spd  : {node.avg_speed:6.2f} m/s",
            f"Collisions   : {node.collisions}",
            f"Last Lap     : {last_lt}",
            f"Best Lap     : {best}",
            f"{'-'*38}",
            f"LAP-BY-LAP (Time | Top/Avg m/s):",
        ]
        if not laps:
            lines.append("  (running Lap 1...)")
        for i, lt in enumerate(laps):
            if i < len(lap_stats):
                st = lap_stats[i]
                lines.append(f"  L{i+1:<2d}: {st['time_s']:6.2f}s | {st['top_mps']:.2f}/{st['avg_mps']:.2f} m/s")
            else:
                lines.append(f"  L{i+1:<2d}: {lt:6.2f}s")
        body.config(text='\n'.join(lines))
        root.after(200, refresh)

    refresh()
    try:
        root.mainloop()
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
