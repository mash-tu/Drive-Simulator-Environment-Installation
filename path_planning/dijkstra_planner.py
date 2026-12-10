#!/usr/bin/env python3
"""Global Path Planner using Dijkstra's Algorithm on a 2D Occupancy Grid Map."""

import csv
import heapq
import os
import yaml
import numpy as np
from PIL import Image
from scipy.ndimage import binary_dilation


def load_map(yaml_path: str):
    """Load PGM map and YAML metadata."""
    with open(yaml_path, 'r') as f:
        meta = yaml.safe_load(f)

    pgm_path = os.path.join(os.path.dirname(yaml_path), meta['image'])
    img = np.array(Image.open(pgm_path).convert('L'))
    # Flip vertically so row 0 corresponds to y_min in world coordinates
    grid = np.flipud(img)

    resolution = float(meta['resolution'])
    origin = meta['origin']  # [x0, y0, yaw]
    occupied_thresh = float(meta.get('occupied_thresh', 0.65))

    # In PGM, 0 = black (occupied), 255 = white (free)
    occ_prob = (255.0 - grid) / 255.0
    occupied = occ_prob >= occupied_thresh
    return occupied, resolution, origin


def world_to_grid(x: float, y: float, resolution: float, origin: list):
    """Convert world (x, y) meters to grid (row, col)."""
    col = int(round((x - origin[0]) / resolution))
    row = int(round((y - origin[1]) / resolution))
    return row, col


def grid_to_world(row: int, col: int, resolution: float, origin: list):
    """Convert grid (row, col) to world (x, y) meters."""
    x = origin[0] + col * resolution
    y = origin[1] + row * resolution
    return x, y


def dijkstra(inflated_grid: np.ndarray, start: tuple, goal: tuple):
    """Run 8-connected Dijkstra on binary occupancy grid (True = obstacle)."""
    rows, cols = inflated_grid.shape
    if inflated_grid[start] or inflated_grid[goal]:
        raise ValueError(f'Start {start} or Goal {goal} is inside an obstacle!')

    neighbors = [
        (-1, 0, 1.0), (1, 0, 1.0), (0, -1, 1.0), (0, 1, 1.0),
        (-1, -1, 1.4142), (-1, 1, 1.4142), (1, -1, 1.4142), (1, 1, 1.4142),
    ]

    dist = {start: 0.0}
    parent = {}
    pq = [(0.0, start)]
    visited = set()

    while pq:
        d, u = heapq.heappop(pq)
        if u in visited:
            continue
        visited.add(u)
        if u == goal:
            break

        ur, uc = u
        for dr, dc, cost in neighbors:
            vr, vc = ur + dr, uc + dc
            if 0 <= vr < rows and 0 <= vc < cols and not inflated_grid[vr, vc]:
                v = (vr, vc)
                nd = d + cost
                if nd < dist.get(v, float('inf')):
                    dist[v] = nd
                    parent[v] = u
                    heapq.heappush(pq, (nd, v))

    if goal not in parent and goal != start:
        raise RuntimeError('No collision-free path found between start and goal!')

    path = []
    curr = goal
    while curr != start:
        path.append(curr)
        curr = parent[curr]
    path.append(start)
    path.reverse()
    return path


def main():
    base_dir = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    map_yaml = os.path.join(base_dir, 'maps', 'F1tenth_Map_walled.yaml')
    out_csv = os.path.join(base_dir, 'waypoints', 'raw_path.csv')

    occupied, resolution, origin = load_map(map_yaml)

    # Inflate obstacles by ~0.25m (5 cells at 0.05m/cell) for vehicle safety margin
    inflation_cells = 5
    y_idx, x_idx = np.ogrid[-inflation_cells:inflation_cells + 1, -inflation_cells:inflation_cells + 1]
    struct = x_idx**2 + y_idx**2 <= inflation_cells**2
    inflated = binary_dilation(occupied, structure=struct)

    # Start and Goal in world coordinates (meters) matching AutoDRIVE F1TENTH track
    start_world = (0.0, 0.0)
    goal_world = (-0.5, 0.0)

    start_rc = world_to_grid(start_world[0], start_world[1], resolution, origin)
    goal_rc = world_to_grid(goal_world[0], goal_world[1], resolution, origin)

    # If exact start/goal is near a wall, snap to nearest free cell
    if inflated[start_rc]:
        free_r, free_c = np.where(~inflated)
        idx = np.argmin((free_r - start_rc[0])**2 + (free_c - start_rc[1])**2)
        start_rc = (int(free_r[idx]), int(free_c[idx]))
    if inflated[goal_rc]:
        free_r, free_c = np.where(~inflated)
        idx = np.argmin((free_r - goal_rc[0])**2 + (free_c - goal_rc[1])**2)
        goal_rc = (int(free_r[idx]), int(free_c[idx]))

    path_rc = dijkstra(inflated, start_rc, goal_rc)
    path_xy = [grid_to_world(r, c, resolution, origin) for r, c in path_rc]

    os.makedirs(os.path.dirname(out_csv), exist_ok=True)
    with open(out_csv, 'w', newline='') as f:
        writer = csv.writer(f)
        writer.writerow(['x', 'y'])
        for x, y in path_xy:
            writer.writerow([f'{x:.4f}', f'{y:.4f}'])

    print(f'Dijkstra path generated: {len(path_xy)} waypoints -> {out_csv}')


if __name__ == '__main__':
    main()
