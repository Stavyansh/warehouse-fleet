#!/usr/bin/env bash
# Fleet benchmark: N robots in one world, each with its own Nav2, all driving
# seeded random goals at the same time. Records CPU/RAM throughout.
# Usage: scripts/run_fleet.sh <N robots> <tag> <goals per robot> <seed> [seed...]
# Robot k on seed s draws goals from seed 1000*s + k.
set +u
cd "$(dirname "$0")/.."
N=$1; TAG=$2; GOALS=$3; shift 3
source /opt/ros/jazzy/setup.bash
# Keep Gazebo and ROS traffic on this machine: a Wi-Fi drop otherwise stalls
# Gazebo's multicast discovery and the sim clock (seen in v4).
export GZ_IP=127.0.0.1 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
source install/setup.bash
mkdir -p data/logs
scripts/stop_sim.sh
for SEED in "$@"; do
  OUT="data/logs/${TAG}_n${N}_seed${SEED}"
  echo "== $TAG N=$N seed $SEED"
  # Start-up check: every robot's two lifecycle managers (localisation and
  # navigation) must report active within 240 s, else restart the sim. Seen in
  # v4: a Nav2 container that never answered the launcher's load requests.
  READY=0
  for ATTEMPT in 1 2 3; do
    python3 scripts/sample_resources.py "${OUT}_res.csv" 2 &
    RES=$!
    sleep 6                                 # idle baseline
    setsid ros2 launch wh_nav fleet.launch.py robots:="$N" gui:=false \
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
  [ "$READY" = 1 ] || { echo "   giving up on seed $SEED"; continue; }
  PIDS=()
  for K in $(seq 1 "$N"); do
    timeout 2400 ros2 run wh_bench nav_goals --ros-args -r __ns:=/robot$K \
      -r /tf:=tf -r /tf_static:=tf_static -p use_sim_time:=true \
      -p seed:=$((1000 * SEED + K)) -p goals:="$GOALS" -p robot_name:=robot$K \
      -p out:="${OUT}_robot$K" 2>&1 | grep -E "goal [0-9]+/|reset" \
      | sed "s/.*\]: /robot$K /" &
    PIDS+=($!)
  done
  wait "${PIDS[@]}"
  kill -INT -- -"$SIM" 2>/dev/null; sleep 8; kill -9 -- -"$SIM" 2>/dev/null
  kill "$RES"; wait "$RES" 2>/dev/null
  scripts/stop_sim.sh
  python3 scripts/summarise_fleet.py "$OUT" "$N" > "${OUT}_summary.txt"
  cat "${OUT}_summary.txt"
done
