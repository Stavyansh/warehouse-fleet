# warehouse-fleet: plan

Simulated warehouse with 5–6 AMRs on Nav2 + Open-RMF. My work: allocation policy, failure handling, C++ Nav2 costmap layer, benchmark harness, dashboard.
Full brief: `PROJECT_BRIEF.md`.

## Versions

| # | Build | Done when (measured) | Status |
|---|---|---|---|
| v1 | Warehouse world + one robot (lidar, IMU, ros2_control diff drive) | Keyboard drive; odometry vs Gazebo truth error over a fixed loop | done 2026-12-06 (simulated) |
| v2 | Map once with slam_toolbox; Nav2 + AMCL, one robot | 20 random goals: success, time, path length, localisation error | done 2026-12-06 (simulated) |
| v3 | Nav2 tuning: Smac planner, MPPI controller | Same 20 goals before/after: time, smoothness, clearance to shelves | done 2026-12-06 (simulated) |
| v4 | 5–6 namespaced robots, own AMCL + Nav2 each | All reach random goals; RAM/CPU; max robot count | done 2026-12-06 (simulated) |
| v5 | Open-RMF: nav graph, fleet adapter, traffic schedule | RMF tasks run; narrow-passage head-on conflicts resolved (count) | done 2026-12-07 (simulated) |
| v6 | Order generator + metrics harness; RMF default = baseline | Orders/h, wait, idle, conflicts, deadlocks for 1–6 robots | done 2026-12-08 (simulated; 6 robots only, see Decisions) |
| v7 | My allocation policy + battery-aware charging | Policy vs default on frozen scenarios, ≥3 seeds, mean and spread | done 2026-12-08 (simulated; held-out seeds 101–103, one run each) |
| v8 | Failure monitor: stuck, lost, flat battery; reassign | Tasks completed under failures, time to detect, time to reassign | done 2026-12-09 (simulated; held-out seeds 201–205, one run each) |
| v9 | Custom C++ Nav2 costmap layer + GoogleTest | Loads in Nav2; conflicts/near-misses with vs without | done 2026-12-09 (simulated; held-out seeds 301–305, one run each: no clear effect) |
| v10 | People as moving obstacles | Near-miss distance; success with 0, 5, 10 people | |
| v11 | Dashboard (FastAPI + web page), Foxglove layout | Live fleet view: states, battery, queue, orders/h | |
| v12 | Docker, GitHub Actions CI, README, explainer, demo | CI green: build, unit tests, short headless scenario | |

## Decisions

- **Fleet adapter: my own Python adapter on RMF EasyFullControl, not free_fleet** (2026-12-06).
  free_fleet does support Jazzy (`jazzy` branch, README lists Ubuntu 24.04 + Jazzy), but it needs a zenoh router, one `zenoh-bridge-ros2dds` per robot, CycloneDDS and non-namespaced robots on separate domain IDs. On one 16 GB laptop that is extra processes and RAM for no gain, and the namespaced-robot layout planned for v4 would have to change. My own adapter keeps one DDS domain, talks to each robot's Nav2 action server directly, and counts as written work. free_fleet stays a reference for how to map RMF commands onto Nav2.
- **Robot topics are `cmd_vel` (TwistStamped) and `odom`** (v2), remapped inside the robot's control plugin; Nav2 runs with `enable_stamped_cmd_vel: true`.
- **Map frame = world frame** (v2). SLAM's map starts at the spawn pose (4, 7.5, yaw 0); `make_map.sh` shifts the saved origin by that amount, so AMCL poses compare directly with Gazebo truth.
- **The mapping drive is steered by sim truth** (v2), as a data-collection tool only; slam_toolbox itself sees only lidar and (miscalibrated) odometry.
- **v2 baseline = NavFn + DWB**, generated from Nav2's installed defaults by `wh_nav/config/make_params.py`, so every change from the defaults is explicit. v3 compares Smac + MPPI against it.
- **Goal seeds:** v2 uses dev seeds 1–3. Final seeds for the v2 vs v3 comparison are created only after v3's parameters are frozen, and the v2 baseline is re-run on them.

- **v3 = Smac 2D + MPPI, inflation 1.0 m / scaling 4.0** (frozen in f3b6795). Chosen on dev seeds for clearance and fewer corner failures; costs time and the east-gap detours. MPPI GoalAngleCritic starts at 0.25 m and progress radius is 0.2 m, otherwise it stalls 0.5 m short.
- **velocity_smoother re-stamps commands** (both configs): diff_drive_controller dropped stale TwistStamped messages (67–124 per run).
- **Fleet = one TF tree per robot** (v4): every robot runs in namespace `robot<k>` with `/tf` remapped to `robot<k>/tf`, so frames keep plain names (`map`, `odom`, `base_footprint`). This is nav2_bringup's convention. diff_drive_controller's frame prefix is off.
- **v4 params = v3 + per-robot topics** (`<robot_namespace>/scan`, `/odom`, footprint), substituted by nav2_bringup. No tuning change, so v4 measures the fleet, not new settings.
- **Run scripts force localhost traffic** (`GZ_IP=127.0.0.1`, `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`): a Wi-Fi drop froze Gazebo's discovery and the sim clock mid-run.
- **run_fleet restarts a run whose Nav2 stacks do not all come up in 240 s** (up to 3 tries, logged).
- **Main fleet = 6 robots** (v5 on). Scaling sweeps only where a version asks for them.
- **Nav graph is code** (`wh_fleet/graph.py`, v5): waypoints and lanes written as a list, tested for clearance and connectivity, exported to RMF's YAML. Robots spawn on waypoints. Passage waypoints sit on the map's passage centre (x = 24.72). Aisle 1 is one-way east.
- **RMF plans at Nav2's real limits** (0.8 m/s, 1.2 rad/s; v5). 0.55 m/s made robots run ahead of schedule. Vicinity stays 0.65 m: 1.2 m deadlocked (up to 1,921 failed negotiations per run).
- **RMF bench waits for each task to finish before sending the next**, so RMF and plain Nav2 see the same order. Completion comes from RMF's websocket task states.
- **Battery drain off until v7.**
- **v6 order load = 1.0 order/min** (2026-12-07): 1.5/min was above the fleet's capacity (~57/h), so the queue only grew and every number measured the backlog. 20-min release window, 10-min drain, 15-min limit per order. Orders are frozen in scenario files (`dev_orders_s1..3`).
- **v6 measures 6 robots only** (the main fleet), not 1–6 as first planned: the scaling question was answered in v4.
- **RMF bidding window 10 s** (v6): at 2 s some bids arrived late and orders went unassigned.
- **Localisation check pulled forward from v8 into v6** (2026-12-07): lost robots dominated the first baseline (7–17 orders done), so the baseline would have measured localisation, not allocation. The adapter scores the lidar scan against the map once a second and re-seeds AMCL when a clearly better pose is found within 3 m (6 m after repeated Nav2 failures); among near-equal fits the smallest move wins (look-alike charger row).
- **AMCL beam skipping on** (`nav2_v6.yaml`, Nav2's default thresholds): other robots in the scan no longer drag AMCL away. Check + beam skip is the setup from v7 on.
- **Start-up hygiene** (v6): `stop_sim.sh` SIGKILLs processes that survive SIGTERM (hung Nav2 containers keep their names and the next launch loads into them) and deletes Fast DDS shared-memory files no process has open (stale locks made new ROS processes wait forever).
- **v7 battery: a scaled-down simulated battery in the adapter** (1 Ah at 24 V; 20 W ambient + friction × m × g × v; 240 W charging on the robot's own charger). RMF predicts drain from the same terms in `fleet_v7.yaml`. RMF's own charging logic is used unchanged: charge below 20 %, to 90 %, and idle robots park on their charger.
- **v7 dispatcher sends each order to a named robot** (`robot_task_request`), so RMF's bidding is bypassed but its traffic control, charging and task execution are the same for both policies.
- **v7 dispatcher design 3 frozen at `ad8d171`** (2026-12-08): late binding, Hungarian matching, congestion and age costs, battery feasibility, lookahead over busy robots, and at most 3 robots on orders at once (CONWIP). Designs 1 (free robots only, 7/20 on seed 1) and 2 (+ lookahead, 38/53) put 4–5 robots on the road at once and jammed the passage. The cap of 3 came from RMF's 2.4–3.5 robots at work and is the only value tried. Held-out seeds 101–103 were made after the freeze (`6e50ef5`).
- **Nav2 behaviour tree v7** (`nav2_v7.yaml`, both policies): "Start occupied" (planner error 205) also triggers recoveries, starting with a slow 0.3 m back-up. A robot whose centre sat inside the map's inscribed zone near the passage (map wall ~0.2 m off) used to fail every goal forever.
- **Run start-up waits for the fleet adapter** (v7): `run_v5.sh` waits for every robot to be added to RMF and restarts RMF (up to 3 tries) if the adapter died; the harness waits for fleet states. One run was lost to the adapter starting before the RMF schedule was reachable.
- **Harness output is always kept in full** (`<run>_harness.log`) and queues stop on a run with 0 orders done: one night's runs were lost to a harness bug whose errors the output filter hid.
- **v8 failure monitor lives in the fleet adapter** (`health.py` logic, no ROS): stuck = moved < 0.2 m in 30 s (then one escape move; failed 20 s later); lost = scan fit < 0.5 for 10 s (hold, whole-map search every 15 s; released only by a unique match ≥ 0.75 with a 0.05 margin over any pose ≥ 1.5 m away, then 5 s of fit ≥ 0.75); battery < 0.10. A failed robot's order is cancelled in RMF and goes back into my dispatcher's queue.
- **v8 failures are injected one of each per run** (`inject.py`): drive controller switched off (fault clears after a while), kidnap via Gazebo `set_pose`, battery dropped to 5 %. The robot is picked at random among those on an order.
- **v8 alarms are scored against the monitor's own pose** (adapter `loc` events), not `amcl.csv`: AMCL does not publish while a robot stands still, so its pose was up to 12 s stale and made 5 real alarms look false. A beam mask built to fix those "false" alarms (9051e86) was removed (71e8935).
- **A lost robot keeps nudging the same way** while there is room (71e8935): alternating directions in a look-alike aisle kept it lost for 14 min.
- **v8 frozen at `71e8935`** (2026-12-09); held-out seeds 201–205 made after it. 5 seeds, not 3, because repeat runs differ about as much as off vs on.
- **Lidar lowered to 0.20 m** (2026-12-09, user's decision; 54e84f9). Before, the lidar plane (0.30 m) sat above the robot bodies (0.275 m), so robots saw each other only as their 4 cm lidar post. Each robot's own body is hidden from its own lidar with Gazebo visibility flags (robot k owns bit k+1), the same as a lidar in a slot all round the body plus a self-filter. That is a simulation shortcut. The world is solid from the floor up, so the map is unchanged. Result on seeds 201–205, v8 monitor on, one run each (simulated): contacts 12 vs 26 per run (fewer on all 5), lost robot-time 2 vs 10 min, re-localisations 2 vs 32, orders done equal (79 of 99), near misses 29 vs 25. This is the v9 baseline (`data/v9_lidar_baseline.txt`); v9's final comparison uses new seeds (301+).
- **v9 layer = other robots' planned paths** (user's choice): `wh_costmap_layer::RobotPathLayer` subscribes to `/robot<k>/plan` for the other robots and stamps cost along the first 3 m: 180 at the start → 60 at 3 m, flat across to 0.45 m then 0 over 0.35 m; always below 253 so a passage is never closed. Rebuilt every cycle, plans older than 2 s dropped, global costmap only (after inflation), merged with `updateWithMax`. Cost maths kept free of ROS and unit tested (10 GoogleTests).
- **v9 design 1 frozen at `08e0c2f`** (2026-12-09) over design 2 (peak 100 → tail 30 over 2 m), which had more contacts (23 vs 17) and near misses (92 vs 38) on dev seeds 1–3; layer off had 21 and 43. Held-out seeds 301–305 made after the freeze (b1c0de9). No injected failures in v9 runs, so the comparison is about traffic only.

- **Passage fix (v10q) tried and not adopted** (2026-12-10, user chose to fix queues before v10). Graph variant `WH_GRAPH=v10q` moves passage_s to (24.72, 1.0) and passage_n to (24.72, 6.8), frozen at 7831a4c; held-out seeds 401–405 made after it. Worse on held-out seeds (orders 86 vs 92 of 103, contacts 32 vs 25, near misses 91 vs 65, 4 robots lost vs 0), so `nav_graph.yaml` (v1) stays the default. The variant stays in the code for reference.

## Rules
- Algorithms in plain C++/Python, no ROS inside; nodes are thin wrappers.
- Gazebo truth used for scoring only; robots localise with AMCL.
- `dev_*` scenarios for tuning; `final_*` written after code freeze. ≥3 seeds per comparison.
- Runs headless; real-time factor recorded with every result.
- Every result labelled: simulated, built-only or measured.

- **Wheel collision is a sphere, not a cylinder** (v1). In ODE a cylinder touches at its edges, which made odometry under-read turns by ~5 %.
- **Default controller config carries a deliberate calibration error** (v1): track ×1.01, left wheel radius ×1.001, so odometry drifts like a real robot (2.2 % over one 25.8 m lap) and AMCL has something to correct. `controllers_ideal.yaml` has none.

## Known limits
- v1: simulated wheels never slip; the calibration error is chosen, not measured. Runs are deterministic (3 runs agree to 1 mm). Keyboard teleop checked to connect (right topic and type), keys not pressed by me.
- v2: 88 % success (53/60, dev seeds 1–3); failures at rack corners (NavFn cannot plan from inside inflation after DWB stalls). Localisation error includes map error (up to 0.32 m). Controller loop sometimes ran at ~7 Hz instead of 20 Hz (CPU). The benchmark teleports the robot onto a failed goal and re-seeds AMCL, so failures don't cascade.
- v3: final seeds, 98 % vs v2 92 %; v3 slower (paired: +4 to +13 s per goal) and avoids the 1 m east partition gap (detours to 3–4× the straight line). Possible fix later: a smaller inflation radius or a lower cost_travel_multiplier, re-checked on new seeds.
- v4: no traffic control yet, so robots touch from 3 robots up (3 per run at N=3, 18 at N=6, 59 at N=8). 47 of the 51 goals with localisation error > 1 m had a robot-robot contact. N=1 had 3 localisation misses (Nav2 said done, truth 0.6–1.2 m off) in open areas. The teleport after a failed goal can put a robot near another one. Start-up: a Nav2 container occasionally never answers the launcher (retry fixes it).
- v6: one run per seed with large run-to-run spread (same setup, seed 3: 7 then 14 orders done). The local check cannot fix a robot already far off (25 m on one run); whole-map search planned for v8. With both fixes, robots still wedge together in busy aisles (traffic, not localisation). Order time rises with the fixes because orders that used to time out now finish.
- v7: held-out seeds, one run each: orders done level (54 vs 52 of 58; RMF lost 4 on seed 101 to bids slower than the 10 s window). Mine waits longer (192 vs 130 s) and orders take a little longer (437 vs 416 s); contacts 19 vs 41 per run (fewer on 2 of 3 seeds). The dev-seed speed-up did not hold. Cap of 3 is the only value tried. Robots pushed against a wall cannot escape (MPPI no path, back-up refuses): 3 dev orders lost. Candidates: an escape behaviour or collision-monitor tuning (v8), a longer bid window for RMF.
- v8: held-out seeds, one run each: 79 vs 49 of 99 orders done (more on 4 of 5 seeds), stuck >120 s 1.4 vs 9.8 per run, lost robot-time 10 vs 26 min, flat batteries 1 vs 4 in 5 runs. Detect: drive 38 s, kidnap 12 s median (1 of 5 missed: partly right pose with fit 0.5–0.65; 1 took 299 s in look-alike aisles), battery at once. 24 of 25 other alarms real. Repeat-run spread ≈ off/on gap. Robots barely see each other (lidar over bodies). 5 % battery can go flat under traffic before the charger. Reassignment waits on the cap of 3. Failed negotiations 71 vs 19 per run.
- v9: held-out seeds, one run each: no clear effect. Orders 93 vs 93 of 98; contacts 37 vs 39 (fewer on 3 of 5), near misses 65 vs 81, failed negotiations 171 vs 196. One jam = up to 10 contacts. Contacts sit at the passage ends (waypoints passage_s (24.72, 1.5), passage_n (24.72, 6.3)) and the dock strip, where robots queue with no plan. Dev showed a five-fold rise in failed negotiations with the layer; held-out did not. Candidate: move the passage queue points off the passage mouth (nav graph), or count jam time instead of contact episodes.
- v10q passage fix: fewer robots in the passage at once (0.108 → 0.029 of the time) but jams moved to the north end, now at the east end of the one-way aisle; 3 robots lost there on seed 404. One placement tried, one run per seed. Separate issue seen in v9 and v10q runs: RMF sends a robot into an occupied charger dead-end (charger_5/6), causing repeat jams. Candidates: forbid entering an occupied charger spur, or move only the south passage end.
- v5: RMF solves the head-on (0 contacts, 1.12 m gap vs 0.14 m) and stops robots wedging (53 vs 31 of 60 tasks), but in the 6-robot fleet robots still touch: 18.9 vs 8.5 contacts per km. Nav2 drifts ≤0.58 m off lanes (95th pct) against RMF's ~0.4 m margin; robots run early or late. Candidates: lane-keeping costmap layer (v9), Nav2 collision monitor. One run per seed, large spread (43–60 tasks done).
