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
for p in "gz sim" component_container parameter_bridge robot_state_publisher \
         "ros2 launch wh_" nav_goals rmf_traffic rmf_task_dispatcher \
         "lib/wh_fleet/"; do
  kill_matching -TERM "$p"
done
sleep 3
kill_matching -KILL "gz sim"
exit 0
