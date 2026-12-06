#!/usr/bin/env bash
# v2 step 1: build the warehouse map once with slam_toolbox.
# Robot uses the realistic (miscalibrated) odometry; the drive is steered by
# sim truth (data collection only). Output: src/wh_nav/maps/warehouse.{pgm,yaml}
set +u
cd "$(dirname "$0")/.."
source /opt/ros/jazzy/setup.bash
source install/setup.bash
mkdir -p data/logs
setsid ros2 launch wh_world sim.launch.py gui:=false > data/logs/v2_map_sim.log 2>&1 &
SIM=$!
for _ in $(seq 60); do
  ros2 control list_controllers 2>/dev/null | grep -q "diff_drive_controller.*active" && break
  sleep 1
done
setsid ros2 launch slam_toolbox online_async_launch.py use_sim_time:=true \
  slam_params_file:="$PWD/src/wh_nav/config/slam_mapping.yaml" > data/logs/v2_map_slam.log 2>&1 &
SLAM=$!
sleep 5
timeout 900 ros2 run wh_bench map_drive --ros-args -p use_sim_time:=true 2>&1 | tail -2
sleep 5   # let the last scans in
ros2 run nav2_map_server map_saver_cli -f src/wh_nav/maps/warehouse \
  --ros-args -p use_sim_time:=true 2>&1 | tail -2
kill -INT -- -"$SLAM" -"$SIM" 2>/dev/null; sleep 5; kill -9 -- -"$SLAM" -"$SIM" 2>/dev/null
# SLAM's map frame starts at the robot's spawn pose (4.0, 7.5, yaw 0).
# Shift the origin so map coordinates equal world coordinates.
python3 - <<'PY'
import yaml
p = 'src/wh_nav/maps/warehouse.yaml'
m = yaml.safe_load(open(p))
m['origin'] = [round(m['origin'][0] + 4.0, 4), round(m['origin'][1] + 7.5, 4), m['origin'][2]]
yaml.safe_dump(m, open(p, 'w'), default_flow_style=None)
print('map origin now', m['origin'])
PY
