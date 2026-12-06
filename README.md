# warehouse-fleet

A simulated warehouse in which a fleet of autonomous mobile robots takes orders, drives the aisles with Nav2, shares space through Open-RMF, recharges, and recovers when a robot fails.

**Status:** v1 of 12 done. Everything here is **simulated** (Gazebo Harmonic, ROS 2 Jazzy); nothing has run on hardware.

![v1 layout and odometry loop](docs/img/v1_loop.png)

## What is off the shelf and what is mine

| Off the shelf (configured) | Mine (written and measured) |
|---|---|
| Gazebo Harmonic, gz_ros2_control, diff_drive_controller | Warehouse world generator (layout file → SDF) |
| ros_gz_bridge, robot_state_publisher, teleop_twist_keyboard | Robot model (URDF), controller config, launch files |
| | Odometry test: loop follower, error metrics, run scripts |

## Results

| Version | Test | Result | Label |
|---|---|---|---|
| v1 | Wheel odometry vs Gazebo truth, 10 m × 3 m loop (25.8 m), 3 runs | Ideal calibration: 0.001 m final error. With a deliberate 1 % track / 0.1 % wheel-radius error: 0.57 m and 5.5° after one lap (2.2 % of distance) | simulated |

Full numbers: [`data/v1_odom.txt`](data/v1_odom.txt).

**Limits.** Simulated wheels do not slip, so ideal odometry is almost perfect; the "realistic" case uses a calibration error that I chose, not one measured on a real robot. Runs are deterministic, so the three runs agree to within 1 mm; spread here says nothing about real-world variation.

## Run it

```bash
source /opt/ros/jazzy/setup.bash
colcon build && source install/setup.bash
ros2 launch wh_world sim.launch.py            # Gazebo window
scripts/teleop.sh                             # keyboard driving, second terminal
scripts/run_v1.sh 3 1 0.8 controllers.yaml realistic   # odometry test, headless
```

## Layout

    src/wh_world   world generator (config/layout.yaml → warehouse.sdf), sim launch
    src/wh_robot   AMR URDF, ros2_control and bridge config, spawn launch
    src/wh_bench   test drivers and metrics (plain Python + thin ROS nodes, pytest)
    scripts/       run, summarise and plot scripts
    data/          result summaries (*.txt); raw logs in data/logs (not committed)

Plan and decisions: [`docs/PLAN.md`](docs/PLAN.md).

## Credits

- Sensor, bridge and spawn syntax for Gazebo Harmonic follows `nav2_minimal_tb3_sim` from the Nav2 project (Apache-2.0).
- `gz_ros2_control` and `ros2_controllers` (Apache-2.0) drive the wheels.
