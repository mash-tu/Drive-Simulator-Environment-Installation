#!/bin/bash
# Run Test 1 (10 laps stability) or Test 2 (Fastest lap) with rosbag2 recording
# Usage: ./run_tests_and_record.sh [stability|fast]

set -e
MODE=${1:-stability}
LAPS=$([ "$MODE" = "fast" ] && echo 3 || echo 10)
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PROJECT_DIR="$(dirname "$SCRIPT_DIR")"
BAG_DIR="$PROJECT_DIR/rosbags/${MODE}_$(date +%Y%m%d_%H%M%S)"

source /opt/ros/humble/setup.bash
if [ -f "/home/rahman/autodrive_ws/install/setup.bash" ]; then
    source /home/rahman/autodrive_ws/install/setup.bash
fi

echo "=========================================="
echo " Running Test: $MODE ($LAPS laps)"
echo " Recording rosbag to: $BAG_DIR"
echo "=========================================="

ros2 bag record -o "$BAG_DIR" \
    /autodrive/f1tenth_1/ips \
    /autodrive/f1tenth_1/imu \
    /autodrive/f1tenth_1/lidar \
    /autodrive/f1tenth_1/speed \
    /autodrive/f1tenth_1/steering_command \
    /autodrive/f1tenth_1/throttle_command &
BAG_PID=$!

trap "kill $BAG_PID 2>/dev/null || true" EXIT

python3 "$PROJECT_DIR/controller/rahman_lap_controller.py" "$MODE" "$LAPS"

kill $BAG_PID 2>/dev/null || true
echo "Done! Rosbag saved at $BAG_DIR"
