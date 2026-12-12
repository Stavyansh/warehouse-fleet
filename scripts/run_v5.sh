#!/usr/bin/env bash
# v5 benchmark: one scenario with Open-RMF or with plain Nav2, fresh sim per run.
# Usage: scripts/run_v5.sh <rmf|nav2|orders> <N robots> <scenario.yaml> <tag> <rep> [rep...]
#   orders (v6): order stream through RMF's dispatcher (wh_fleet harness), fleet_v6.yaml
# Env: PARAMS=nav2_v6.yaml (Nav2 params, default nav2_v4.yaml);
#      LOC=1 turns on the adapter's localisation check (v6);
#      FLEET=fleet_v7.yaml (orders mode fleet config: battery on, v7);
#      POLICY=mine (orders mode: my dispatcher instead of RMF's bidding, v7).
#      GRAPH=v10q uses nav_graph_v10q.yaml (adapter) and the same variant in the
#      dispatcher (WH_GRAPH), v10. Default: nav_graph.yaml (v1).
#      SEEN=1 makes the monitor judge 'lost' on the scan fit that ignores
#      beams hitting unmapped things (v10). Needs MONITOR=1.
#      CHECK=1: before reporting 'lost', the monitor checks with a whole-map
#      search whether the robot is lost or its scan is just blocked (v10).
#      PEOPLE=<n> adds n people walking in the rack area (v10; seed = the
#      scenario's seed, or PEOPLE_SEED). Default 0.
#      MONITOR=1 turns on the failure monitor (adapter) and order reassignment (harness), v8.
# The starting battery per robot comes from the scenario's initial_soc.
# A run whose harness never hears from the robots (exit 3) is started again,
# up to 2 times.
set +u
cd "$(dirname "$0")/.."
MODE=$1; N=$2; SCEN=$3; TAG=$4; shift 4
source /opt/ros/jazzy/setup.bash
# Keep Gazebo and ROS traffic on this machine (see v4).
export GZ_IP=127.0.0.1 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export WH_GRAPH="${GRAPH:-v1}"   # dispatcher and adapter read the same graph variant
source install/setup.bash
mkdir -p data/logs
scripts/stop_sim.sh

run_rep() {   # one run; returns 3 if the harness heard nothing from the robots
  OUT="data/logs/${TAG}_${MODE}_n${N}_rep${REP}"
  rm -f "${OUT}_events.jsonl"
  READY=0
  for ATTEMPT in 1 2 3 4 5; do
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
  [ "$READY" = 1 ] || { echo "   giving up on rep $REP"; return 0; }
  RMF=""
  CFG=fleet.yaml; [ "$MODE" = orders ] && CFG="${FLEET:-fleet_v6.yaml}"
  if [ "$MODE" != nav2 ]; then
    # optional launch args: an empty "name:=" is refused by ros2 launch
    EXTRA=()
    [ "${LOC:-0}" = 1 ] && EXTRA+=("map:=$PWD/install/wh_nav/share/wh_nav/maps/warehouse.yaml")
    SOC=$(python3 -c "import yaml,sys; print(','.join(str(v) for v in (yaml.safe_load(open(sys.argv[1])) or {}).get('initial_soc', [])))" "$SCEN")
    [ -n "$SOC" ] && EXTRA+=("initial_soc:=$SOC")
    [ "${MONITOR:-0}" = 1 ] && EXTRA+=("monitor:=true")
    [ "${SEEN:-0}" = 1 ] && EXTRA+=("monitor_seen_score:=true")
    [ "${CHECK:-0}" = 1 ] && EXTRA+=("monitor_check_first:=true")
    [ -n "${GRAPH:-}" ] && [ "$GRAPH" != v1 ] && EXTRA+=("nav_graph:=nav_graph_${GRAPH}.yaml")
    # Ready once the adapter has added every robot. It can die at start if it
    # starts before RMF's traffic schedule is reachable; then restart RMF only.
    for RA in 1 2 3; do
      rm -f "${OUT}_events.jsonl"
      setsid ros2 launch wh_fleet rmf.launch.py robots:="$N" fleet_config:="$CFG" "${EXTRA[@]}" \
        server_uri:=ws://localhost:7878 event_log:="$PWD/${OUT}_events.jsonl" \
        > "${OUT}_rmf.log" 2>&1 &
      RMF=$!
      RREADY=0
      for _ in $(seq 1 45); do
        grep -q "process has died" "${OUT}_rmf.log" && break
        [ "$(grep -c '"robot_added"' "${OUT}_rmf.log")" -ge "$N" ] && { RREADY=1; break; }
        sleep 2
      done
      [ "$RREADY" = 1 ] && break
      cp "${OUT}_rmf.log" "${OUT}_rmf_fail${RA}.log"
      echo "   RMF start-up failed (attempt $RA): $(grep -m1 -E 'AssertionError|died' "${OUT}_rmf.log" | head -c 160)"
      kill -INT -- -"$RMF" 2>/dev/null; sleep 3; kill -9 -- -"$RMF" 2>/dev/null; sleep 2
    done
  fi
  PPL=""
  if [ "${PEOPLE:-0}" -gt 0 ]; then
    PSEED=${PEOPLE_SEED:-$(python3 -c "import yaml,sys; print((yaml.safe_load(open(sys.argv[1])) or {}).get('seed', 1))" "$SCEN")}
    setsid ros2 launch wh_fleet people.launch.py count:="$PEOPLE" seed:="$PSEED" robots:="$N" \
      out:="$PWD/$OUT" > "${OUT}_people.log" 2>&1 &
    PPL=$!
    sleep $((PEOPLE + 6))
    echo "   people: $PEOPLE (seed $PSEED), spawned $(grep -c 'Entity creation successful' "${OUT}_people.log")"
  fi
  if [ "$MODE" = orders ]; then
    timeout 5400 ros2 run wh_fleet harness --ros-args -p use_sim_time:=true \
      -p robots:="$N" -p scenario:="$SCEN" -p out:="$OUT" \
      -p policy:="${POLICY:-rmf}" -p fleet_config:="$CFG" \
      -p monitor:="$([ "${MONITOR:-0}" = 1 ] && echo true || echo false)" 2>&1 \
      | tee "${OUT}_harness.log" \
      | grep -E "finished|refused|not started|bad websocket|injected|cleared|re-queued" | sed 's/.*\]: //'
  else
    timeout 5400 ros2 run wh_fleet bench --ros-args -p use_sim_time:=true \
      -p mode:="$MODE" -p scenario:="$SCEN" -p out:="$OUT" 2>&1 \
      | grep -E "round [0-9]+/|finished|refused" | sed 's/.*\]: //'
  fi
  local HS=${PIPESTATUS[0]}
  [ -n "$PPL" ] && { kill -INT -- -"$PPL" 2>/dev/null; sleep 3; kill -9 -- -"$PPL" 2>/dev/null; }
  [ -n "$RMF" ] && { kill -INT -- -"$RMF" 2>/dev/null; sleep 3; kill -9 -- -"$RMF" 2>/dev/null; }
  kill -INT -- -"$SIM" 2>/dev/null; sleep 8; kill -9 -- -"$SIM" 2>/dev/null
  kill "$RES"; wait "$RES" 2>/dev/null
  scripts/stop_sim.sh
  [ "$HS" = 3 ] && return 3
  return 0
}

for REP in "$@"; do
  echo "== $TAG $MODE N=$N rep $REP"
  for TRY in 1 2 3; do
    run_rep && break
    echo "   no data from the robots (try $TRY), starting the run again"
  done
done
