# warehouse-fleet

A simulated warehouse in which a fleet of autonomous mobile robots takes orders, drives the aisles with Nav2, shares space through Open-RMF, recharges, and recovers when a robot fails.

**Status:** v9 of 12 done. Everything here is **simulated** (Gazebo Harmonic, ROS 2 Jazzy); nothing has run on hardware.

![v1 layout and odometry loop](docs/img/v1_loop.png)

## What is off the shelf and what is mine

| Off the shelf (configured) | Mine (written and measured) |
|---|---|
| Nav2 (AMCL, NavFn, DWB, Smac, MPPI, behaviour trees), slam_toolbox | Nav2 parameter set derived from the defaults (every change listed in `make_params.py`) |
| | Map check against the true layout; 20-goal benchmark with reset-after-failure; clearance and smoothness metrics |
| | Fleet launch (N namespaced robots, own TF/AMCL/Nav2 each); fleet benchmark with robot-robot gaps, CPU and RAM sampling |
| Open-RMF (traffic schedule, task dispatcher, EasyFullControl) | Nav graph (40 waypoints, 102 lanes) from a waypoint list, with clearance tests; Python fleet adapter (RMF ↔ each robot's Nav2); RMF vs plain-Nav2 benchmark with head-on and 6-robot scenarios |
| Open-RMF dispatcher bidding (baseline allocation), Nav2 AMCL beam skipping (switched on) | Order generator (seeded Poisson stream, frozen scenario files); metrics harness (releases orders, records task states, true tracks, AMCL); fleet metrics (orders/h, order time, wait, idle, stuck, lost, contacts); localisation check in the adapter (scan-to-map score, local pose search, AMCL re-seed) |
| Open-RMF charging logic and named-robot task requests; SciPy `linear_sum_assignment`; Nav2's default behaviour tree (copied, one change) | My dispatcher (central queue, late binding, Hungarian matching, congestion and age costs, battery feasibility, lookahead over busy robots, at most 3 robots on orders); simulated battery in the fleet adapter; behaviour-tree change so "Start occupied" triggers a back-up |
| ros2_control controller switching, Gazebo `set_pose` service, RMF `cancel_task_request` | Failure monitor in the adapter (stuck, lost, flat battery; escape move, whole-map scan search with a uniqueness test, nudge-and-retry); order reassignment; failure injection (drive fault, kidnap, battery fault) and per-failure scoring against Gazebo truth |
| Gazebo Harmonic, gz_ros2_control, diff_drive_controller | Warehouse world generator (layout file → SDF) |
| ros_gz_bridge, robot_state_publisher, teleop_twist_keyboard | Robot model (URDF), controller config, launch files |
| Nav2 costmap plugin API (`CostmapLayer`, pluginlib), GoogleTest | Costmap layer `wh_costmap_layer::RobotPathLayer` in C++: other robots' plans → cost along the next 3 m, rebuilt every cycle, stale plans dropped; ROS-free cost maths with 10 unit tests |
| | Odometry test: loop follower, error metrics, run scripts |

## Results

| Version | Test | Result | Label |
|---|---|---|---|
| v1 | Wheel odometry vs Gazebo truth, 10 m × 3 m loop (25.8 m), 3 runs | Ideal calibration: 0.001 m final error. With a deliberate 1 % track / 0.1 % wheel-radius error: 0.57 m and 5.5° after one lap (2.2 % of distance) | simulated |
| v2 | SLAM map vs true layout | Median wall error 0.019 m, 82 % within 0.10 m, worst 0.32 m | simulated |
| v2 | Nav2 (NavFn + DWB) + AMCL, 3 seeds × 20 random goals | 88 % success (53/60), 30 s per goal, 0.63 m/s; localisation error 0.20 m mean, 0.37 m 95th pct, 0.79 m max | simulated |
| v3 | v2 (NavFn + DWB) vs v3 (Smac 2D + MPPI), new seeds 101–103 × 20 goals, written after v3 was frozen | Success 92 % → 98 % (55 → 59 of 60); closest gap to an obstacle 0.01 → 0.10 m; RMS angular acceleration 0.70 → 0.26 rad/s²; but 4–13 s slower per goal (longer paths) | simulated |
| v4 | 1–6 robots at once (3 seeds each, plus one 8-robot run), 10 random goals per robot, no traffic control | 6 robots run at real time on the laptop: 8.5 CPU cores, +2.1 GB RAM, Nav2 ~270 MB per robot. Goals reached 98 % (2 robots) → 87 % (6) → 62 % (8). Robot-robot contacts per run: 0 (2) → 18 (6) → 59 (8); 47 of 51 large localisation errors followed a contact | simulated |
| v5 | Open-RMF vs plain Nav2 (v4), 3 runs each: 2 robots swapping through the 1 m passage ×6; 6 robots × 10 tasks, seeds 1–3 | Head-on: 0 vs 1 contacts, 0 vs 9 near misses, closest gap 1.12 vs 0.14 m, 2 vs 13 long detours, 89 vs 83 s per swap. 6 robots: 53 vs 31 of 60 tasks done, 1.0 vs 3.7 robots stuck, but 88 vs 41 s per task and 18.9 vs 8.5 contacts per km driven; RMF + adapter 1.3 CPU cores | simulated |
| v6 | 6 robots, orders through RMF's default allocation, 1 order/min for 20 min + 10 min to finish, seeds 1–3 (53 orders), one run each | No fixes: 31–32 of 53 done, 4.7 lost robots and 24 stuck episodes per run. With the localisation check + AMCL beam skipping: 47 of 53 done (34.5 orders/h), 0 lost robots, 3.3 stuck episodes, re-seeds within 0.16 m of truth. Contacts 28 → 20 per run | simulated |
| v7 | My dispatcher vs RMF's bidding, 6 robots, battery on, held-out seeds 101–103 (58 orders), one run each; dispatcher frozen before the seeds were made | Orders done level: 54 vs 52 of 58 (RMF lost 4 on one seed to bids slower than its 10 s window). Mine waits longer (192 vs 130 s) and orders take a little longer (437 vs 416 s), but robot-robot contacts 19 vs 41 per run (fewer on 2 of 3 seeds), near misses 18 vs 41, 15 % less driving, lowest battery 0.36 vs 0.25; no flat batteries | simulated |
| v8 | Failure monitor off vs on, 6 robots, my dispatcher, one drive fault, one kidnap and one battery fault injected per run; held-out seeds 201–205 (99 orders), one run each; monitor frozen before the seeds were made | Orders done 79 vs 49 of 99 (more on 4 of 5 seeds; seed 205: 11 vs 13). Robots stuck >120 s on an order 1.4 vs 9.8 per run, lost robot-time 10 vs 26 min, flat batteries 1 vs 4 in 5 runs. Detection: drive fault 38 s, kidnap 12 s median (one missed, one at 299 s), battery at once; orders reassigned 55–73 s after a fault. 24 of 25 alarms no injection caused were real (robots really lost); orders take longer (494 vs 319 s) because more of the hard ones finish | simulated |
| v9 (lidar) | Lidar lowered from 0.30 m (above the robot bodies) to 0.20 m (through them), v8 with the monitor on, seeds 201–205, one run each | Robot-robot contacts 12 vs 26 per run (fewer on all 5 seeds); lost robot-time 2 vs 10 min; adapter re-localisations 2 vs 32 per run; alarms no injection caused 4 vs 25; kidnaps flagged in 10–11 s on all 5 (one missed and one at 299 s before). Orders done the same (79 vs 79 of 99); near misses 29 vs 25 per run (robots now stop close instead of touching) | simulated |
| v9 | My C++ Nav2 costmap layer (other robots' planned paths, next 3 m, cost 180→60, below the lethal band) in the global costmap, off vs on; 6 robots, monitor on, no injected failures; held-out seeds 301–305 (98 orders), one run each; layer frozen (design 1 of 2) before the seeds were made | No clear effect. Orders done 93 vs 93; contacts 37 vs 39 in total (fewer on 3 of 5 seeds, more on 2); near misses 65 vs 81 (fewer on 3 of 5); failed RMF negotiations 171 vs 196. Single jams dominate the counts (seed 303 with the layer: one pair pressed together near the dock = 10 of 16 contacts). Contacts are at the narrow-passage ends and the dock strip, where robots wait with no plan, so a path layer cannot reach them. Layer loads in Nav2 and passes 10 GoogleTests | simulated (tests: measured) |
| v9 passage fix (v10q) | Nav graph: the two waypoints at the narrow passage's ends moved 0.5 m further from its mouths (`nav_graph_v10q.yaml`), so a robot waiting for the passage stands clear of the robot leaving it; v8 setup with the monitor on, lidar 0.20 m, path layer off; held-out seeds 401–405 (103 orders), one run each; graph frozen (7831a4c) before the seeds were made | Worse overall; kept the old graph. Orders done 86 vs 92; contacts 32 vs 25; near misses 91 vs 65; robots really lost 4 vs 0 (3 on seed 404, 2 of them in the first 4 min). Time with two or more robots in the passage fell 0.108 → 0.029 and passage contacts 8 → 6, but jams moved to the moved north end (y 6.8), which sits just below the east end of the one-way aisle: on seed 404, 6 contacts were at the north end and 3 at the aisle end next to it, and the lost robots were in that area | simulated |

Full numbers: [`data/v1_odom.txt`](data/v1_odom.txt), [`data/v2_map.txt`](data/v2_map.txt), [`data/v2_nav.txt`](data/v2_nav.txt), [`data/v3_compare.txt`](data/v3_compare.txt), [`data/v4_fleet.txt`](data/v4_fleet.txt), [`data/v4_loc_vs_contact.txt`](data/v4_loc_vs_contact.txt), [`data/v5_rmf_vs_nav2.txt`](data/v5_rmf_vs_nav2.txt), [`data/v6_orders.txt`](data/v6_orders.txt), [`data/v7_final.txt`](data/v7_final.txt), [`data/v7_dev.txt`](data/v7_dev.txt), [`data/v8_final.txt`](data/v8_final.txt), [`data/v8_dev.txt`](data/v8_dev.txt), [`data/v9_lidar_baseline.txt`](data/v9_lidar_baseline.txt), [`data/v9_final.txt`](data/v9_final.txt), [`data/v9_dev.txt`](data/v9_dev.txt), [`data/v10q_final.txt`](data/v10q_final.txt), [`data/v10q_dev.txt`](data/v10q_dev.txt).

![v2 goals](docs/img/v2_goals.png)

![v3 goals](docs/img/v3final_goals.png)

![v4 fleet scaling](docs/img/v4_fleet.png)

![v5 nav graph](docs/img/v5_graph.png)

![v5 RMF vs Nav2](docs/img/v5_compare.png)

![v6 orders](docs/img/v6_orders.png)

![v7 held-out seeds](docs/img/v7_final.png)

![v8 held-out seeds](docs/img/v8_final.png)

![lidar 0.30 vs 0.20 m](docs/img/v9_lidar_baseline.png)

![v9 path layer off vs on, held-out seeds](docs/img/v9_final.png)

![passage fix: old vs moved passage ends, held-out seeds](docs/img/v10q_final.png)

**Limits.** Passage fix (v10q): one run per seed; seed 404 alone accounts for the whole 6-order gap (the other seeds net to zero) and 3 of the 4 lost robots, so the result rests on one bad seed as much as on the change. Only one placement (0.5 m out at both ends) was tried; moving only the south end, or the north end away from the one-way aisle, was not. Tuned on dev seeds 1–3, where passage contacts fell 16 → 7 but total contacts rose 21 → 26. v9 path layer: one run per seed, and one jam (a pair pressed together for a minute or more) adds up to 10 contacts, so contact counts are noisy. Most contacts are at the narrow-passage ends and the dock/charger strip, where robots queue with no active plan; the layer only marks robots that are moving on a plan. On dev seeds the layer raised failed RMF negotiations five-fold (likely by bending Nav2's paths off RMF's lanes); on the held-out seeds it did not, so that effect is unresolved. The layer reads plans, not positions or speeds, and only in the global costmap. Two designs were tried (dev seeds 1–3), both with a 3 m or 2 m lookahead; other shapes were not. Lidar at 0.20 m: each robot's own body is hidden from its own lidar with Gazebo visibility flags, a simulation shortcut for a lidar in a slot all round the body plus a self-filter; one run per seed; seeds 201–205 have now been seen, so v9's final comparison uses new seeds. v8: one run per seed and setting, and repeat runs of the same seed differ by about as much as monitor off vs on (dev seeds: 16/11/12 then 12/8/15 orders done). The lidar plane (0.30 m) is just above the robot bodies (0.275 m), so robots saw each other only as a 4 cm post; this was true from v1 to v8, and every alarm no injection caused came with two robots pressed together (fixed after v8: lidar at 0.20 m). A robot given 5 % battery can go flat before it reaches its charger when traffic makes it give way (1 of 5 held-out runs). One kidnap was not flagged: the adapter's local check re-seeded a partly right pose whose scan fit hovered at 0.5–0.65, just above the 0.5 alarm line, and the robot stayed lost about 5 min. Look-alike rack aisles make the whole-map search ambiguous; the robot nudges along the aisle until one match is clear (one kidnap took 299 s to resolve). Reassignment waits for the v7 dispatcher's cap of 3 robots on orders, so a freed order can wait minutes. Failed RMF negotiations rise with the monitor on (71 vs 19 per run), mostly on one seed. Failures are injected, not organic: one of each type per run. v7: one run per seed and policy; the spread between seeds is larger than most differences, and only the contact difference shows on most seeds. The dispatcher was designed on dev seeds 1–3 (three designs); its faster order times there did not hold on the held-out seeds. The cap of 3 robots on orders is the only value tried. RMF's lost orders on seed 101 come partly from my 10 s bid window. Robots pushed against a wall cannot get off it (MPPI finds no path, the back-up refuses); that stalled 3 dev orders. The battery is scaled down (1 Ah) so charging happens within a 30-min run. v6: one run per seed, and runs vary a lot: the same no-fixes setup did 7 and then 14 orders on seed 3. The mean order time rises with the fixes because orders that used to time out now finish (only finished orders count). The localisation check searches 3 m around AMCL's estimate; a robot already 25 m off (seed 1, check without beam skipping) was re-seeded to wrong look-alike places, so far-off robots need a whole-map search (v8). With both fixes, two robots still wedged together in the east aisles on seed 3 (traffic, not localisation). v5: Open-RMF fixes the narrow-passage head-on and stops robots wedging, but in the open 6-robot fleet robots still touch, more per km than without RMF. RMF's schedule assumes robots follow the lane on time; Nav2 drifts up to 0.58 m off the lane (95th pct) against a ~0.4 m margin. A larger RMF vicinity (1.2 m) cut contacts on one seed but deadlocked on others, so it was reverted. One run per seed; tasks done ranged 43–60 between seeds. v4 has no traffic control, so robots bump into each other and the bumped robot can lose its position; that is what Open-RMF (v5) is for. The 8-robot result is one run. v3's wide inflation makes the 1 m east opening in the partition too costly, so it detours up to 40 m through the west opening (2 of 60 goals had paths 3–4× the straight line). v2 failures are almost all at rack corners or walls; after a failure the benchmark teleports the robot onto the goal, so failures do not cascade. The v2 row uses development seeds; the v3 comparison uses seeds created after v3 was frozen. Simulated wheels do not slip, so ideal odometry is almost perfect; the "realistic" case uses a calibration error that I chose, not one measured on a real robot. Runs are deterministic, so the three runs agree to within 1 mm; spread here says nothing about real-world variation.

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
ros2 launch wh_fleet rmf.launch.py robots:=6  # RMF schedule, dispatcher, fleet adapter (start the fleet first)
ros2 run wh_fleet dispatch robot3 pick_2 dropoff   # send one patrol task
scripts/run_v5.sh rmf 6 scenarios/v5_fleet_n6_seed1.yaml v5fleet_s1 1   # RMF benchmark (or: nav2)
python3 scripts/summarise_v5_all.py data/v5_rmf_vs_nav2.txt docs/img/v5_compare.png
ros2 run wh_fleet make_orders scenarios/my_orders.yaml 7 1.0 1200   # new order stream: seed 7, 1/min, 20 min
PARAMS=nav2_v6.yaml LOC=1 scripts/run_v5.sh orders 6 scenarios/dev_orders_s1.yaml v6locbs_s1 1   # orders through RMF
python3 scripts/summarise_v6_all.py data/v6_orders.txt docs/img/v6_orders.png
PARAMS=nav2_v7.yaml LOC=1 FLEET=fleet_v7.yaml POLICY=mine scripts/run_v5.sh orders 6 scenarios/final_v7_s101.yaml v7fmine_s101 1   # my dispatcher (POLICY=rmf: RMF bidding)
python3 scripts/summarise_v7.py data/v7_final.txt docs/img/v7_final.png v7fmine v7frmf
PARAMS=nav2_v7.yaml LOC=1 FLEET=fleet_v7.yaml POLICY=mine MONITOR=1 scripts/run_v5.sh orders 6 scenarios/final_v8_s201.yaml v8fon_s201 1   # failures injected, monitor on (MONITOR=0: off)
python3 scripts/summarise_v8.py data/v8_final.txt docs/img/v8_final.png v8foff v8fon
colcon test --packages-select wh_costmap_layer && colcon test-result --verbose   # layer unit tests
PARAMS=nav2_v9.yaml LOC=1 FLEET=fleet_v7.yaml POLICY=mine MONITOR=1 scripts/run_v5.sh orders 6 scenarios/final_v9_s301.yaml v9fon_s301 1   # path layer on (PARAMS=nav2_v7.yaml: off)
python3 scripts/summarise_v8.py data/v9_final.txt docs/img/v9_final.png v9foff v9fon "layer off" "layer on" "v9: other-robot path layer off vs on, monitor on (held-out)"
GRAPH=v10q PARAMS=nav2_v7.yaml LOC=1 FLEET=fleet_v7.yaml POLICY=mine MONITOR=1 scripts/run_v5.sh orders 6 scenarios/final_v10q_s401.yaml v10qfon_s401 1   # moved passage ends (GRAPH=v1: old graph)
python3 scripts/summarise_v8.py data/v10q_final.txt docs/img/v10q_final.png v10qfoff v10qfon "old graph" "v10q graph" "passage fix: old vs moved passage ends, monitor on (held-out)"
```

## Layout

    src/wh_world   world generator (config/layout.yaml → warehouse.sdf), sim launch
    src/wh_robot   AMR URDF, ros2_control and bridge config, spawn launch
    src/wh_nav     map, Nav2 params (generated from Nav2 defaults), behaviour tree, slam config, launch
    src/wh_fleet   nav graph, Open-RMF fleet adapter, localisation check, task requests,
                   RMF/Nav2 benchmark, order generator, metrics harness,
                   dispatcher (allocate.py), battery model (battery.py),
                   failure monitor (health.py), failure injection (inject.py)
    scenarios/     v5 task lists (head-on, 6-robot seeds), v6 order streams,
                   v7 order streams with start battery (dev_v7_*, held-out final_v7_*),
                   v8 order streams with injected failures (dev_v8_*, held-out final_v8_*),
                   v9 held-out order streams (final_v9_*)
    src/wh_costmap_layer  C++ Nav2 costmap layer (other robots' paths) and its GoogleTests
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
- Open-RMF (Apache-2.0): traffic schedule, task dispatcher and the EasyFullControl fleet adapter API. The adapter's structure and the `fleet.yaml` format follow `rmf_demos_fleet_adapter` (`fleet_adapter.py`, `tinyRobot_config.yaml`); the patrol request follows `rmf_demos_tasks` `dispatch_patrol` (Apache-2.0).
- The harness listens on the fleet adapter's and dispatcher's `server_uri` websocket, in the place of rmf-web's API server; message formats from the `rmf_api_msgs` JSON schemas (Apache-2.0).
- `nav_to_pose_v7.xml` is Nav2's default `navigate_to_pose_w_replanning_and_recovery.xml` (Jazzy, Apache-2.0) with one marked change.
- The dispatcher's matching uses SciPy's `linear_sum_assignment` (BSD-3-Clause). The battery terms follow RMF's fleet config (`battery_system`, `mechanical_system`, `ambient_system`), so RMF's drain predictions use the same model.
- The costmap layer follows Nav2's "Writing a New Costmap2D Plugin" tutorial and the `nav2_costmap_2d` `CostmapLayer` API (`updateBounds`/`updateCosts`, `updateWithMax`; Apache-2.0).
- AMCL beam skipping is Nav2 AMCL's own feature (`do_beamskip`, its default thresholds; nav2_amcl is LGPL-2.1, ported from ROS 1 `amcl`).
