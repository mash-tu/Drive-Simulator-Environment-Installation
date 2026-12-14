#!/bin/bash
# One-command RViz2 Map + Dijkstra Raw Path + PCHIP Smoothed Path + Live Cars viewer
# Usage: runrviz  (or ./scripts/run_rviz_map.sh)

SCRIPT_DIR="$(cd "$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")" && pwd)"
PROJECT_DIR="$(dirname "$SCRIPT_DIR")"

source /opt/ros/humble/setup.bash

pkill -9 -f "[r]viz_map_publisher.py" 2>/dev/null || true
python3 "$PROJECT_DIR/scripts/rviz_map_publisher.py" > /tmp/rviz_map_pub.log 2>&1 &
PUB_PID=$!
trap "kill $PUB_PID 2>/dev/null || true" EXIT

sleep 1
rviz2 -d "$PROJECT_DIR/scripts/path_view.rviz"
