#!/usr/bin/env python3
"""
Live Always-on-Top Telemetry HUD Popup (Font Size 10) for Two-Car Track 1 Race.
Displays real-time stats for both Car 1 and Car 2:
  - Collisions (close-contact / LiDAR < 0.16 m)
  - Current Speed, Top Speed, Average Speed (m/s)
  - Lap Count, Last Lap Time, Best Lap Time
  - Live Overtaking Count & Recent Overtake Log
  - Active Rosbag Recording Path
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


class CarStats:
    def __init__(self, car_id: int):
        self.car_id = car_id
        self.prev_xy = None
        self.prev_t = None
        self.speed = 0.0
        self.top_speed = 0.0
        self.speed_sum = 0.0
        self.speed_cnt = 0
        self.collisions = 0
        self.in_collision = False
        self.x = None
        self.y = None

    def update_ips(self, x: float, y: float):
        now = time.monotonic()
        self.x, self.y = x, y
        if self.prev_xy is not None and self.prev_t is not None:
            dt = now - self.prev_t
            if dt >= 0.08:
                v = math.hypot(x - self.prev_xy[0], y - self.prev_xy[1]) / dt
                if v < 10.0:
                    self.speed = 0.7 * v + 0.3 * self.speed
                    if self.speed > self.top_speed:
                        self.top_speed = self.speed
                    if self.speed > 0.10:
                        self.speed_sum += self.speed
                        self.speed_cnt += 1
                self.prev_xy = (x, y)
                self.prev_t = now
        else:
            self.prev_xy = (x, y)
            self.prev_t = now

    def update_lidar(self, msg: LaserScan):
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


class HudNode(Node):
    def __init__(self):
        super().__init__('race_hud_node')
        self.c1 = CarStats(1)
        self.c2 = CarStats(2)
        self.create_subscription(Point, '/autodrive/f1tenth_1/ips', lambda m: self.c1.update_ips(m.x, m.y), 10)
        self.create_subscription(Point, '/autodrive/f1tenth_2/ips', lambda m: self.c2.update_ips(m.x, m.y), 10)
        self.create_subscription(LaserScan, '/autodrive/f1tenth_1/lidar', self.c1.update_lidar, 10)
        self.create_subscription(LaserScan, '/autodrive/f1tenth_2/lidar', self.c2.update_lidar, 10)


def main():
    summary_path = sys.argv[1] if len(sys.argv) > 1 else os.path.join(
        os.path.dirname(os.path.dirname(os.path.abspath(__file__))), 'docs', 'two_car_race_summary.json'
    )
    bag_name = os.path.basename(sys.argv[2]) if len(sys.argv) > 2 else 'recording...'

    rclpy.init()
    node = HudNode()
    spin_thread = threading.Thread(target=rclpy.spin, args=(node,), daemon=True)
    spin_thread.start()

    root = tk.Tk()
    root.title('F1TENTH Track 1 — Live Race HUD')
    root.configure(bg='#0f172a')
    root.attributes('-topmost', True)
    root.geometry('520x520+1380+35')

    font10 = ('DejaVu Sans Mono', 10)
    font10_bold = ('DejaVu Sans Mono', 10, 'bold')

    header = tk.Label(
        root, text='F1TENTH TRACK 1 — TWO-CAR LIVE HUD',
        bg='#1e293b', fg='#38bdf8', font=font10_bold, anchor='w', padx=8, pady=4
    )
    header.pack(fill='x')

    body = tk.Label(
        root, text='Waiting for telemetry...', bg='#0f172a', fg='#f8fafc',
        font=font10, justify='left', anchor='nw', padx=8, pady=6
    )
    body.pack(fill='both', expand=True)

    def refresh():
        c1, c2 = node.c1, node.c2
        summary = {}
        try:
            if os.path.exists(summary_path):
                with open(summary_path) as f:
                    summary = json.load(f)
        except Exception:
            pass

        race = summary.get('race', {})
        c1_laps = race.get('car1_lap_times', [])
        c2_laps = race.get('car2_lap_times', [])
        c1_stats = race.get('car1_lap_stats', [])
        c2_stats = race.get('car2_lap_stats', [])
        overtakes = summary.get('overtakes', [])
        target = summary.get('race_laps_target', 10)

        c1_best = f"{race['car1_fastest_lap']:.2f}s" if race.get('car1_fastest_lap') else '--'
        c2_best = f"{race['car2_fastest_lap']:.2f}s" if race.get('car2_fastest_lap') else '--'

        lines = [
            f"ROSBAG : {bag_name}",
            f"{'METRIC':<14} {'CAR 1':>13} {'CAR 2':>13}",
            f"{'-'*44}",
            f"{'Lap':<14} {f'{target}/{len(c1_laps)}':>13} {f'{target}/{len(c2_laps)}':>13}",
            f"{'Speed (m/s)':<14} {c1.speed:>13.2f} {c2.speed:>13.2f}",
            f"{'Top Spd (m/s)':<14} {c1.top_speed:>13.2f} {c2.top_speed:>13.2f}",
            f"{'Avg Spd (m/s)':<14} {c1.avg_speed:>13.2f} {c2.avg_speed:>13.2f}",
            f"{'Collisions':<14} {c1.collisions:>13d} {c2.collisions:>13d}",
            f"{'Best Lap':<14} {c1_best:>13} {c2_best:>13}",
            f"{'-'*44}",
            f"LAP-BY-LAP (Time | Top/Avg m/s):",
        ]
        max_l = max(len(c1_laps), len(c2_laps))
        if max_l == 0:
            lines.append("  (running Lap 1...)")
        for idx in range(max_l):
            s1_str = (f"{c1_stats[idx]['time_s']:5.1f}s {c1_stats[idx]['top_mps']:.1f}/{c1_stats[idx]['avg_mps']:.1f}"
                      if idx < len(c1_stats) else (f"{c1_laps[idx]:5.1f}s" if idx < len(c1_laps) else "--"))
            s2_str = (f"{c2_stats[idx]['time_s']:5.1f}s {c2_stats[idx]['top_mps']:.1f}/{c2_stats[idx]['avg_mps']:.1f}"
                      if idx < len(c2_stats) else (f"{c2_laps[idx]:5.1f}s" if idx < len(c2_laps) else "--"))
            lines.append(f" L{idx+1:<2d}: C1 {s1_str:<15} | C2 {s2_str}")
        lines.append(f"{'-'*44}")
        lines.append(f"OVERTAKES: {len(overtakes)}")
        for ov in overtakes[-3:]:
            lines.append(
                f" #{ov['overtake_id']} L{ov['passer_lap']} {ov['overtaking_car']}>{ov['overtaken_car']} "
                f"({ov['overtaking_speed_mps']:.1f} vs {ov['overtaken_speed_mps']:.1f} m/s)"
            )
        if not overtakes:
            lines.append(" (waiting for first overtake...)")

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
