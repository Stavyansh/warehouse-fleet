# warehouse-fleet

A simulated warehouse in which a fleet of autonomous mobile robots takes orders, drives the aisles with Nav2, shares space through Open-RMF, recharges, and recovers when a robot fails.

**Status:** v4 of 12 done. Everything here is **simulated** (Gazebo Harmonic, ROS 2 Jazzy); nothing has run on hardware.

![v1 layout and odometry loop](docs/img/v1_loop.png)

## What is off the shelf and what is mine

| Off the shelf (configured) | Mine (written and measured) |
|---|---|
| Nav2 (AMCL, NavFn, DWB, Smac, MPPI, behaviour trees), slam_toolbox | Nav2 parameter set derived from the defaults (every change listed in `make_params.py`) |
| | Map check against the true layout; 20-goal benchmark with reset-after-failure; clearance and smoothness metrics |
| | Fleet launch (N namespaced robots, own TF/AMCL/Nav2 each); fleet benchmark with robot-robot gaps, CPU and RAM sampling |
| Gazebo Harmonic, gz_ros2_control, diff_drive_controller | Warehouse world generator (layout file → SDF) |
| ros_gz_bridge, robot_state_publisher, teleop_twist_keyboard | Robot model (URDF), controller config, launch files |
| | Odometry test: loop follower, error metrics, run scripts |

## Results

| Version | Test | Result | Label |
|---|---|---|---|
| v1 | Wheel odometry vs Gazebo truth, 10 m × 3 m loop (25.8 m), 3 runs | Ideal calibration: 0.001 m final error. With a deliberate 1 % track / 0.1 % wheel-radius error: 0.57 m and 5.5° after one lap (2.2 % of distance) | simulated |
| v2 | SLAM map vs true layout | Median wall error 0.019 m, 82 % within 0.10 m, worst 0.32 m | simulated |
| v2 | Nav2 (NavFn + DWB) + AMCL, 3 seeds × 20 random goals | 88 % success (53/60), 30 s per goal, 0.63 m/s; localisation error 0.20 m mean, 0.37 m 95th pct, 0.79 m max | simulated |
| v3 | v2 (NavFn + DWB) vs v3 (Smac 2D + MPPI), new seeds 101–103 × 20 goals, written after v3 was frozen | Success 92 % → 98 % (55 → 59 of 60); closest gap to an obstacle 0.01 → 0.10 m; RMS angular acceleration 0.70 → 0.26 rad/s²; but 4–13 s slower per goal (longer paths) | simulated |
| v4 | 1–6 robots at once (3 seeds each, plus one 8-robot run), 10 random goals per robot, no traffic control | 6 robots run at real time on the laptop: 8.5 CPU cores, +2.1 GB RAM, Nav2 ~270 MB per robot. Goals reached 98 % (2 robots) → 87 % (6) → 62 % (8). Robot-robot contacts per run: 0 (2) → 18 (6) → 59 (8); 47 of 51 large localisation errors followed a contact | simulated |

Full numbers: [`data/v1_odom.txt`](data/v1_odom.txt), [`data/v2_map.txt`](data/v2_map.txt), [`data/v2_nav.txt`](data/v2_nav.txt), [`data/v3_compare.txt`](data/v3_compare.txt), [`data/v4_fleet.txt`](data/v4_fleet.txt), [`data/v4_loc_vs_contact.txt`](data/v4_loc_vs_contact.txt).

![v2 goals](docs/img/v2_goals.png)

![v3 goals](docs/img/v3final_goals.png)

![v4 fleet scaling](docs/img/v4_fleet.png)

**Limits.** v4 has no traffic control, so robots bump into each other and the bumped robot can lose its position; that is what Open-RMF (v5) is for. The 8-robot result is one run. v3's wide inflation makes the 1 m east opening in the partition too costly, so it detours up to 40 m through the west opening (2 of 60 goals had paths 3–4× the straight line). v2 failures are almost all at rack corners or walls; after a failure the benchmark teleports the robot onto the goal, so failures do not cascade. The v2 row uses development seeds; the v3 comparison uses seeds created after v3 was frozen. Simulated wheels do not slip, so ideal odometry is almost perfect; the "realistic" case uses a calibration error that I chose, not one measured on a real robot. Runs are deterministic, so the three runs agree to within 1 mm; spread here says nothing about real-world variation.

## Run it

```bash
source /opt/ros/jazzy/setup.bash
colcon build && source install/setup.bash
ros2 launch wh_world sim.launch.py            # Gazebo window
scripts/teleop.sh                             # keyboard driving, second terminal
scripts/run_v1.sh 3 1 0.8 controllers.yaml realistic   # odometry test, headless
ros2 launch wh_nav nav.launch.py              # sim + Nav2 + AMCL
scripts/run_nav.sh nav2_v2.yaml v2 1 2 3      # 20-goal benchmark per seed, headless
scripts/run_nav.sh nav2_v3.yaml v3final 101 102 103   # v3 params on the final seeds
ros2 launch wh_nav fleet.launch.py robots:=6  # 6 robots, own Nav2 each, Gazebo window
scripts/demo_fleet.sh 6                       # same, plus random goals for every robot
scripts/run_fleet.sh 6 v4 10 1 2 3            # fleet benchmark, headless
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
- Nav2 (Apache-2.0): our params are generated from its `nav2_params.yaml`; DWB settings follow its earlier default configuration; MPPI and Smac settings start from its defaults and docs.
- slam_toolbox (LGPL): mapping config copied from its `mapper_params_online_async.yaml`.
- `gz_ros2_control` and `ros2_controllers` (Apache-2.0) drive the wheels.
- Multi-robot bringup uses Nav2's `bringup_launch.py` namespacing (`<robot_namespace>` substitution, `/tf` remapping) as in its `cloned_multi_tb3_simulation_launch.py` example.
