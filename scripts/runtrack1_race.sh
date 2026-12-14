#!/bin/bash
# One-command launcher: ONE AutoDRIVE simulator (Track1_TwoCar_Sim) with TWO cars on Track 1.
#   PHASE 1: Car 1 drives SOLO laps alone (Car 2 parked above the grid)
#   PHASE 2: both cars are placed side by side on the start grid
#   PHASE 3: both cars RACE laps side by side and overtake each other without collision
#
# Usage:
#   ./scripts/runtrack1_race.sh [solo_laps] [race_laps]
#   runtrack1_race            -> 10 solo laps, then 10 race laps
#   runtrack1_race 1 3        -> quick test: 1 solo lap, 3 race laps

SOLO=${1:-0}
RACE=${2:-10}
SCRIPT_DIR="$(cd "$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")" && pwd)"
PROJECT_DIR="$(dirname "$SCRIPT_DIR")"
STAMP=$(date +%Y%m%d_%H%M%S)
BAG_DIR="$PROJECT_DIR/rosbags/two_car_race_$STAMP"
SUMMARY="$PROJECT_DIR/docs/two_car_race_summary.json"

source /opt/ros/humble/setup.bash
[ -f /home/rahman/autodrive_ws/install/setup.bash ] && source /home/rahman/autodrive_ws/install/setup.bash

pkill -x "Track1_Sim.x86_64" 2>/dev/null
pkill -x "Track1_TwoCar_Sim.x86_64" 2>/dev/null
pkill -9 -f "[a]utodrive_incoming_bridge" 2>/dev/null
pkill -9 -f "[a]utodrive_outgoing_bridge" 2>/dev/null
pkill -9 -f "[t]wo_car_bridge.py" 2>/dev/null
pkill -9 -f "[t]wo_car_race_controller.py" 2>/dev/null
pkill -9 -f "[r]ace_hud.py" 2>/dev/null
sleep 1

PIDS=()
cleanup() {
    for p in "${PIDS[@]}"; do kill "$p" 2>/dev/null; done
    pkill -x "Track1_TwoCar_Sim.x86_64" 2>/dev/null
    pkill -x "rviz2" 2>/dev/null
    pkill -9 -f "[r]viz_map_publisher.py" 2>/dev/null
    pkill -f "[t]wo_car_bridge.py" 2>/dev/null
}
trap cleanup EXIT

echo "=============================================================="
echo " ONE simulator, TWO cars | solo laps: $SOLO | race laps: $RACE"
echo " Rosbag: $BAG_DIR"
echo "=============================================================="

/home/rahman/autodrive_ws/venv/bin/python "$PROJECT_DIR/bridge/two_car_bridge.py" > /tmp/two_car_bridge.log 2>&1 &
PIDS+=($!)
sleep 3

/home/rahman/Downloads/Track1_TwoCar_Sim/Track1_TwoCar_Sim.x86_64 > /tmp/track1_twocar_sim.log 2>&1 &
PIDS+=($!)
sleep 6

# 3. Record rosbag for both cars
ros2 bag record -o "$BAG_DIR" \
    /autodrive/f1tenth_1/ips /autodrive/f1tenth_1/imu \
    /autodrive/f1tenth_1/steering_command /autodrive/f1tenth_1/throttle_command \
    /autodrive/f1tenth_2/ips /autodrive/f1tenth_2/imu \
    /autodrive/f1tenth_2/steering_command /autodrive/f1tenth_2/throttle_command &
PIDS+=($!)
sleep 1

# 4. Reset previous summary & launch Always-on-Top Live HUD Popup (Font Size 10) + RViz2 Map Viewer
rm -f "$SUMMARY"
python3 "$PROJECT_DIR/scripts/race_hud.py" "$SUMMARY" "$BAG_DIR" > /tmp/race_hud.log 2>&1 &
PIDS+=($!)

pkill -9 -f "[r]viz_map_publisher.py" 2>/dev/null || true
pkill -x "rviz2" 2>/dev/null || true
python3 "$PROJECT_DIR/scripts/rviz_map_publisher.py" > /tmp/rviz_map_pub.log 2>&1 &
PIDS+=($!)
sleep 1
rviz2 -d "$PROJECT_DIR/scripts/path_view.rviz" > /tmp/rviz2.log 2>&1 &
PIDS+=($!)

python3 "$PROJECT_DIR/controller/two_car_race_controller.py" --solo-laps "$SOLO" --race-laps "$RACE" --out "$SUMMARY"
echo "Done! Rosbag: $BAG_DIR | Summary: $SUMMARY"
