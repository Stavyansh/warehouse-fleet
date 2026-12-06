#!/usr/bin/env bash
# Drive the robot with the keyboard (run in its own terminal while the sim is up).
# i = forward, , = back, j/l = turn, k = stop, q/z = faster/slower.
source /opt/ros/jazzy/setup.bash
NS=${1:-}
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args \
  -p stamped:=true -p frame_id:=base_footprint \
  -r cmd_vel:=${NS:+/$NS}/diff_drive_controller/cmd_vel
