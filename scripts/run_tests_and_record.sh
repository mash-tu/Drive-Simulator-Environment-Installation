#!/bin/bash
# Run Test 1 (10 laps stability) or Test 2 (Fastest lap) with rosbag2 recording
# Usage: ./run_tests_and_record.sh [stability|fast] [laps]   (stability default: 1 lap for first test)

set -e
MODE=${1:-stability}
LAPS=${2:-$([ "$MODE" = "fast" ] && echo 3 || echo 1)}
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
    /autodrive/f1tenth_1/throttle_command \
    /planned_path &
BAG_PID=$!

python3 "$PROJECT_DIR/scripts/path_player.py" &
PLAYER_PID=$!

SUMMARY_FILE="$PROJECT_DIR/docs/single_car_summary.json"
rm -f "$SUMMARY_FILE"
pkill -9 -f "[s]ingle_car_hud.py" 2>/dev/null || true
python3 "$PROJECT_DIR/scripts/single_car_hud.py" "$SUMMARY_FILE" "$BAG_DIR" "$MODE" "$LAPS" > /tmp/single_car_hud.log 2>&1 &
HUD_PID=$!

trap "kill $HUD_PID $PLAYER_PID $BAG_PID 2>/dev/null || true" EXIT

sleep 1
python3 "$PROJECT_DIR/controller/rahman_lap_controller.py" "$MODE" "$LAPS"

kill $HUD_PID $PLAYER_PID $BAG_PID 2>/dev/null || true
echo "Done! Rosbag saved at $BAG_DIR"
