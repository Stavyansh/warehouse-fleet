#!/usr/bin/env bash
# Tuning aid: run a subset of goals (0-based, comma list) for one seed.
# Usage: scripts/tune_nav.sh <params file> <tag> <seed> <i,j,k>
set +u
cd "$(dirname "$0")/.."
source /opt/ros/jazzy/setup.bash
source install/setup.bash
scripts/stop_sim.sh
setsid ros2 launch wh_nav nav.launch.py gui:=false params:="$1" > "data/logs/$2_sim.log" 2>&1 &
SIM=$!
timeout 1800 ros2 run wh_bench nav_goals --ros-args -p use_sim_time:=true -p seed:="$3" \
  -p "subset:=[$4]" -p out:="data/logs/$2" 2>&1 | grep -E "goal [0-9]+/" | sed 's/.*\]: //'
kill -INT -- -"$SIM" 2>/dev/null; sleep 8; kill -9 -- -"$SIM" 2>/dev/null
scripts/stop_sim.sh
