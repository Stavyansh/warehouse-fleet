# warehouse-fleet

A simulated warehouse in which a fleet of autonomous mobile robots takes orders, drives the aisles with Nav2, shares space through Open-RMF, recharges, and recovers when a robot fails.

**Status:** v2 of 12 done. Everything here is **simulated** (Gazebo Harmonic, ROS 2 Jazzy); nothing has run on hardware.

![v1 layout and odometry loop](docs/img/v1_loop.png)

## What is off the shelf and what is mine

| Off the shelf (configured) | Mine (written and measured) |
|---|---|
| Nav2 (AMCL, NavFn, DWB, behaviour trees), slam_toolbox | Nav2 parameter set derived from the defaults (every change listed in `make_params.py`) |
| | Map check against the true layout; 20-goal benchmark with reset-after-failure |
| Gazebo Harmonic, gz_ros2_control, diff_drive_controller | Warehouse world generator (layout file → SDF) |
| ros_gz_bridge, robot_state_publisher, teleop_twist_keyboard | Robot model (URDF), controller config, launch files |
| | Odometry test: loop follower, error metrics, run scripts |

## Results

| Version | Test | Result | Label |
|---|---|---|---|
| v1 | Wheel odometry vs Gazebo truth, 10 m × 3 m loop (25.8 m), 3 runs | Ideal calibration: 0.001 m final error. With a deliberate 1 % track / 0.1 % wheel-radius error: 0.57 m and 5.5° after one lap (2.2 % of distance) | simulated |
| v2 | SLAM map vs true layout | Median wall error 0.019 m, 82 % within 0.10 m, worst 0.32 m | simulated |
| v2 | Nav2 (NavFn + DWB) + AMCL, 3 seeds × 20 random goals | 88 % success (53/60), 30 s per goal, 0.63 m/s; localisation error 0.20 m mean, 0.37 m 95th pct, 0.79 m max | simulated |

Full numbers: [`data/v1_odom.txt`](data/v1_odom.txt), [`data/v2_map.txt`](data/v2_map.txt), [`data/v2_nav.txt`](data/v2_nav.txt).

![v2 goals](docs/img/v2_goals.png)

**Limits.** v2 failures are almost all at rack corners; after a failure the benchmark teleports the robot onto the goal, so failures do not cascade. v2 numbers use development seeds; the v2 vs v3 comparison will use new seeds created after v3 is frozen. Simulated wheels do not slip, so ideal odometry is almost perfect; the "realistic" case uses a calibration error that I chose, not one measured on a real robot. Runs are deterministic, so the three runs agree to within 1 mm; spread here says nothing about real-world variation.

## Run it

```bash
source /opt/ros/jazzy/setup.bash
colcon build && source install/setup.bash
ros2 launch wh_world sim.launch.py            # Gazebo window
scripts/teleop.sh                             # keyboard driving, second terminal
scripts/run_v1.sh 3 1 0.8 controllers.yaml realistic   # odometry test, headless
ros2 launch wh_nav nav.launch.py              # sim + Nav2 + AMCL
scripts/run_nav.sh nav2_v2.yaml v2 1 2 3      # 20-goal benchmark per seed, headless
```

## Layout

    src/wh_world   world generator (config/layout.yaml → warehouse.sdf), sim launch
    src/wh_robot   AMR URDF, ros2_control and bridge config, spawn launch
    src/wh_nav     map, Nav2 params (generated from Nav2 defaults), slam config, launch
    src/wh_bench   test drivers and metrics (plain Python + thin ROS nodes, pytest)
    scripts/       run, summarise and plot scripts
    data/          result summaries (*.txt); raw logs in data/logs (not committed)

Plan and decisions: [`docs/PLAN.md`](docs/PLAN.md).

## Credits

- Sensor, bridge and spawn syntax for Gazebo Harmonic follows `nav2_minimal_tb3_sim` from the Nav2 project (Apache-2.0).
- Nav2 (Apache-2.0): our params are generated from its `nav2_params.yaml`; DWB settings follow its earlier default configuration.
- slam_toolbox (LGPL): mapping config copied from its `mapper_params_online_async.yaml`.
- `gz_ros2_control` and `ros2_controllers` (Apache-2.0) drive the wheels.
