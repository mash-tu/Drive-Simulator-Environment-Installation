#!/bin/bash
# One-command launcher for Track 1: ROS 2 Bridge + Track1_Sim + Controller & Rosbag
# Usage:
#   ./scripts/runtrack1.sh [fast|stability] [laps]
#   runtrack1 [fast|stability] [laps]
# Examples:
#   runtrack1                  -> Test 1: stability profile, 10 laps (default)
#   runtrack1 fast 1           -> Test 2: fast profile, 1 lap
#   runtrack1 fast 3           -> Test 2: fast profile, 3 laps

set -e
MODE=${1:-stability}
LAPS=${2:-$([ "$MODE" = "stability" ] && echo 10 || echo 1)}

SCRIPT_DIR="$(cd "$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")" && pwd)"
PROJECT_DIR="$(dirname "$SCRIPT_DIR")"

source /opt/ros/humble/setup.bash
if [ -f "/home/rahman/autodrive_ws/install/setup.bash" ]; then
    source /home/rahman/autodrive_ws/install/setup.bash
fi

if ! pgrep -f "[a]utodrive_incoming_bridge" > /dev/null; then
    echo "Starting ROS 2 AutoDRIVE Bridge..."
    ros2 launch autodrive_f1tenth simulator_bringup_headless.launch.py > /tmp/autodrive_bridge_t1.log 2>&1 &
    sleep 2
fi

if ! pgrep -x "Track1_Sim.x86_64" > /dev/null; then
    echo "Starting Track 1 Simulator..."
    "/home/rahman/Downloads/Track1_Sim/Track1_Sim.x86_64" > /tmp/track1_sim.log 2>&1 &
    sleep 5
fi

# Launch RViz2 Map + Dijkstra + PCHIP + Live Car Viewer alongside Simulator
pkill -9 -f "[r]viz_map_publisher.py" 2>/dev/null || true
pkill -x "rviz2" 2>/dev/null || true
python3 "$PROJECT_DIR/scripts/rviz_map_publisher.py" > /tmp/rviz_map_pub.log 2>&1 &
RVIZ_PUB_PID=$!
sleep 1
rviz2 -d "$PROJECT_DIR/scripts/path_view.rviz" > /tmp/rviz2.log 2>&1 &
RVIZ_PID=$!
trap "kill $RVIZ_PID $RVIZ_PUB_PID 2>/dev/null || true" EXIT

"$PROJECT_DIR/scripts/run_tests_and_record.sh" "$MODE" "$LAPS"
