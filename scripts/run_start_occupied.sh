#!/usr/bin/env bash
# One robot, placed where v7 dev runs wedged ("Start occupied" at the narrow
# passage), asked to drive through it. Usage:
#   scripts/run_start_occupied.sh <nav2 params> <label> [out.txt]
# e.g. nav2_v6.yaml (Nav2's default tree) vs nav2_v7.yaml (start-occupied back-up).
set +u
cd "$(dirname "$0")/.."
PARAMS=$1; LABEL=$2; OUT=${3:-data/v7_start_occupied.txt}
source /opt/ros/jazzy/setup.bash
export GZ_IP=127.0.0.1 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
source install/setup.bash
mkdir -p data/logs
LOG="data/logs/startocc_${LABEL}_sim.log"
scripts/stop_sim.sh
for ATTEMPT in 1 2 3; do
  setsid ros2 launch wh_nav fleet.launch.py robots:=1 gui:=false params:="$PARAMS" \
    > "$LOG" 2>&1 &
  SIM=$!
  READY=0
  for _ in $(seq 1 90); do
    [ "$(grep -c 'Managed nodes are active' "$LOG")" -ge 2 ] && { READY=1; break; }
    sleep 2
  done
  [ "$READY" = 1 ] && break
  echo "start-up failed (attempt $ATTEMPT)"
  kill -INT -- -"$SIM" 2>/dev/null; sleep 8; kill -9 -- -"$SIM" 2>/dev/null
  scripts/stop_sim.sh
done
[ "$READY" = 1 ] || { echo "$LABEL: sim never came up" | tee -a "$OUT"; exit 1; }
sleep 5
timeout 300 python3 scripts/start_occupied_test.py "$OUT" "$LABEL ($PARAMS)"
kill -INT -- -"$SIM" 2>/dev/null; sleep 8; kill -9 -- -"$SIM" 2>/dev/null
scripts/stop_sim.sh
grep -cE "Start occupied" "$LOG" | sed "s/^/   'Start occupied' planner warnings: /"
grep -cE "Running backup|backup.*Running|BackUp" "$LOG" | sed "s/^/   back-up log lines: /"
