#!/usr/bin/env bash
# Nav2 goal benchmark: one fresh simulator per seed, 20 goals per seed, headless.
# Usage: scripts/run_nav.sh <params file in wh_nav/config> <tag> <seed> [seed...]
set +u
cd "$(dirname "$0")/.."
PARAMS=$1; TAG=$2; shift 2
source /opt/ros/jazzy/setup.bash
source install/setup.bash
mkdir -p data/logs
scripts/stop_sim.sh
for SEED in "$@"; do
  echo "== $TAG seed $SEED"
  setsid ros2 launch wh_nav nav.launch.py gui:=false params:="$PARAMS" \
    > "data/logs/${TAG}_seed${SEED}_sim.log" 2>&1 &
  SIM=$!
  timeout 3600 ros2 run wh_bench nav_goals --ros-args -p use_sim_time:=true \
    -p seed:="$SEED" -p out:="data/logs/${TAG}_seed${SEED}" 2>&1 \
    | grep -E "goal [0-9]+/" | sed 's/.*\]: //'
  kill -INT -- -"$SIM" 2>/dev/null; sleep 8; kill -9 -- -"$SIM" 2>/dev/null
  scripts/stop_sim.sh
done
