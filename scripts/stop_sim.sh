#!/usr/bin/env bash
# Kill any leftover simulator / Nav2 processes from earlier runs.
# Skips processes whose command line mentions this script (e.g. the shell
# that called it), so it never kills its caller.
kill_matching() {
  local sig=$1 pat=$2 pid
  for pid in $(pgrep -f "$pat"); do
    [ "$pid" = "$$" ] && continue
    grep -qa "stop_sim" "/proc/$pid/cmdline" 2>/dev/null && continue
    kill "$sig" "$pid" 2>/dev/null
  done
}
PATTERNS=("gz sim" component_container parameter_bridge robot_state_publisher
          "ros2 launch wh_" nav_goals rmf_traffic rmf_task_dispatcher
          "lib/wh_fleet/" "controller_manager/spawner" "ros_gz_sim/create")
for p in "${PATTERNS[@]}"; do kill_matching -TERM "$p"; done
sleep 3
# Anything still alive is hung: kill it. A leftover Nav2 container keeps its
# name (robotN/nav2_container), and the next launch would load Nav2 into it.
for p in "${PATTERNS[@]}"; do kill_matching -KILL "$p"; done
sleep 1
# Fast DDS shared-memory ports of killed processes. A port whose lock was
# held by a killed process makes every new ROS process wait for that lock
# forever (Nav2 then loads into one robot only). Delete the files no live
# process has open. (`fastdds shm clean` did not catch these.)
for f in /dev/shm/fastrtps_* /dev/shm/sem.fastrtps_*; do
  [ -e "$f" ] || continue
  fuser -s "$f" 2>/dev/null || rm -f "$f"
done
exit 0
