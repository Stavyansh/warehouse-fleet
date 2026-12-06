#!/usr/bin/env bash
# v1 test: odometry vs Gazebo truth over a fixed loop, N runs, headless.
# Usage: scripts/run_v1.sh [runs=3] [laps=3] [speed=0.8] [controllers=controllers.yaml] [tag=real]
set +u
cd "$(dirname "$0")/.."
RUNS=${1:-3}; LAPS=${2:-3}; SPEED=${3:-0.8}; CTRL=${4:-controllers.yaml}; TAG=${5:-real}
source /opt/ros/jazzy/setup.bash
source install/setup.bash
mkdir -p data/logs

for i in $(seq 1 "$RUNS"); do
  echo "== run $i/$RUNS"
  setsid ros2 launch wh_world sim.launch.py gui:=false controllers:="$CTRL" > "data/logs/v1_${TAG}_sim_$i.log" 2>&1 &
  SIM=$!
  # Wait for the drive controller to be active.
  for _ in $(seq 60); do
    ros2 control list_controllers 2>/dev/null | grep -q "diff_drive_controller.*active" && break
    sleep 1
  done
  timeout 900 ros2 run wh_bench odom_loop --ros-args -p use_sim_time:=true \
    -p laps:="$LAPS" -p speed:="$SPEED" -p out:="data/logs/v1_${TAG}_run_$i" \
    2>&1 | tail -1
  kill -INT -- -"$SIM" 2>/dev/null; sleep 5; kill -9 -- -"$SIM" 2>/dev/null
  sleep 2
done
python3 scripts/summarise_v1.py "$TAG ($CTRL)" data/logs/v1_${TAG}_run_*.json
