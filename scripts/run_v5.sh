#!/usr/bin/env bash
# v5 benchmark: one scenario with Open-RMF or with plain Nav2, fresh sim per run.
# Usage: scripts/run_v5.sh <rmf|nav2|orders> <N robots> <scenario.yaml> <tag> <rep> [rep...]
#   orders (v6): order stream through RMF's dispatcher (wh_fleet harness), fleet_v6.yaml
# Env: PARAMS=nav2_v6.yaml (Nav2 params, default nav2_v4.yaml);
#      LOC=1 turns on the adapter's localisation check (v6).
set +u
cd "$(dirname "$0")/.."
MODE=$1; N=$2; SCEN=$3; TAG=$4; shift 4
source /opt/ros/jazzy/setup.bash
# Keep Gazebo and ROS traffic on this machine (see v4).
export GZ_IP=127.0.0.1 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
source install/setup.bash
mkdir -p data/logs
scripts/stop_sim.sh
for REP in "$@"; do
  OUT="data/logs/${TAG}_${MODE}_n${N}_rep${REP}"
  echo "== $TAG $MODE N=$N rep $REP"
  rm -f "${OUT}_events.jsonl"
  READY=0
  for ATTEMPT in 1 2 3; do
    python3 scripts/sample_resources.py "${OUT}_res.csv" 2 &
    RES=$!
    sleep 6
    setsid ros2 launch wh_nav fleet.launch.py robots:="$N" gui:=false \
      params:="${PARAMS:-nav2_v4.yaml}" \
      > "${OUT}_sim.log" 2>&1 &
    SIM=$!
    for _ in $(seq 1 120); do
      [ "$(grep -c 'Managed nodes are active' "${OUT}_sim.log")" -ge $((2 * N)) ] \
        && { READY=1; break; }
      sleep 2
    done
    echo "startup attempt $ATTEMPT ready=$READY" >> "${OUT}_startup.txt"
    [ "$READY" = 1 ] && break
    echo "   start-up failed (attempt $ATTEMPT), restarting"
    kill -INT -- -"$SIM" 2>/dev/null; sleep 8; kill -9 -- -"$SIM" 2>/dev/null
    kill "$RES"; wait "$RES" 2>/dev/null
    scripts/stop_sim.sh
  done
  [ "$READY" = 1 ] || { echo "   giving up on rep $REP"; continue; }
  RMF=""
  if [ "$MODE" != nav2 ]; then
    CFG=fleet.yaml; [ "$MODE" = orders ] && CFG=fleet_v6.yaml
    MAP=""; [ "${LOC:-0}" = 1 ] && MAP="$PWD/install/wh_nav/share/wh_nav/maps/warehouse.yaml"
    setsid ros2 launch wh_fleet rmf.launch.py robots:="$N" fleet_config:="$CFG" map:="$MAP" \
      server_uri:=ws://localhost:7878 event_log:="$PWD/${OUT}_events.jsonl" \
      > "${OUT}_rmf.log" 2>&1 &
    RMF=$!
  fi
  if [ "$MODE" = orders ]; then
    timeout 5400 ros2 run wh_fleet harness --ros-args -p use_sim_time:=true \
      -p robots:="$N" -p scenario:="$SCEN" -p out:="$OUT" 2>&1 \
      | grep -E "finished|refused" | sed 's/.*\]: //'
  else
    timeout 5400 ros2 run wh_fleet bench --ros-args -p use_sim_time:=true \
      -p mode:="$MODE" -p scenario:="$SCEN" -p out:="$OUT" 2>&1 \
      | grep -E "round [0-9]+/|finished|refused" | sed 's/.*\]: //'
  fi
  [ -n "$RMF" ] && { kill -INT -- -"$RMF" 2>/dev/null; sleep 3; kill -9 -- -"$RMF" 2>/dev/null; }
  kill -INT -- -"$SIM" 2>/dev/null; sleep 8; kill -9 -- -"$SIM" 2>/dev/null
  kill "$RES"; wait "$RES" 2>/dev/null
  scripts/stop_sim.sh
done
