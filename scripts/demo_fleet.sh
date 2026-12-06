#!/usr/bin/env bash
# Watch the fleet: Gazebo window, N robots, each driving random goals.
# Usage: scripts/demo_fleet.sh [N robots, default 6] [goals per robot, default 20]
# Closing the Gazebo window ends the demo; scripts/stop_sim.sh also stops it.
set +u
cd "$(dirname "$0")/.."
N=${1:-6}; GOALS=${2:-20}
source /opt/ros/jazzy/setup.bash
export GZ_IP=127.0.0.1 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
source install/setup.bash
scripts/stop_sim.sh
LOG=$(mktemp -d)
echo "logs: $LOG"
# Detached sessions, so the demo survives the terminal that started it.
setsid ros2 launch wh_nav fleet.launch.py robots:="$N" gui:=true > "$LOG/sim.log" 2>&1 &
for K in $(seq 1 "$N"); do
  setsid ros2 run wh_bench nav_goals --ros-args -r __ns:=/robot$K \
    -r /tf:=tf -r /tf_static:=tf_static -p use_sim_time:=true \
    -p seed:=$((7000 + K)) -p goals:="$GOALS" -p robot_name:=robot$K \
    -p out:="$LOG/robot$K" > "$LOG/robot$K.log" 2>&1 &
done
echo "started $N robots; progress: grep -h 'goal ' $LOG/robot*.log"
