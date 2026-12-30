# Step 10: SLAM and Mapping (`lolo_slam`)

| Item | Value |
|---|---|
| Date | 2026-12-04 |
| Status | **Implemented; tested in headless Gazebo only** (simulated LiDAR, no hardware). Single-robot mapping and a two-robot namespaced start-up were run. Localization in a saved map (AMCL) is **not** part of this step |
| Package | `src/lolo_slam` (`ament_cmake`, configuration and launch only; no new node code) |
| Tool | `slam_toolbox` 2.8.5 [V `dpkg`], ROS 2 Jazzy, Gazebo Harmonic 8.15.0 |
| Related | [Localization (EKF)](06_LOCALIZATION.md), [Sensors](02_SENSORS.md), [Warehouse](03_GAZEBO.md), [Multi-robot namespaces](MULTI_ROBOT_NAMESPACE_ARCHITECTURE.md), [Architecture](SYSTEM_ARCHITECTURE.md) |

## 1. Design [R, approved by the user on 2026-12-04]

```mermaid
flowchart LR
  LIDAR["/scan (navigation LiDAR, lidar_nav_frame)"] --> SLAM[slam_toolbox, online async]
  EKF["ekf_filter_node: odom -> base_footprint"] --> SLAM
  SLAM -->|"map -> odom"| TF[TF]
  SLAM -->|/map| MAP[(occupancy grid)]
  MAP --> SAVER[map_saver_cli: pgm + yaml]
```

- **Input:** `/scan` of the navigation LiDAR only. The corner LiDARs are blocked by the body and the fork end is a blind spot (SR-02 in [Sensors](02_SENSORS.md)).
- **TF ownership (AD-9, recommended in [PROJECT_OVERVIEW](PROJECT_OVERVIEW.md), not otherwise approved):** `slam_toolbox` publishes `map -> odom` only. `odom -> base_footprint` comes from the EKF, so mapping runs with `ekf:=true`.
- **Forks lowered.** The raised mast enters the scan plane at about 0.10 to 0.14 m of lift (SR-04) and would be mapped as a wall. This step maps with the forks at zero lift.
- **Mode:** online asynchronous (`async_slam_toolbox_node`): it keeps up with live scans by dropping some. Alternatives not used: synchronous mode (slower, no benefit for a first map) and Cartographer (not in the roadmap, more tuning).

## 2. Files

| File | Purpose |
|---|---|
| `config/mapping.yaml` | `slam_toolbox` parameters, node key `/**` (any namespace), relative topics |
| `launch/slam.launch.py` | Lifecycle node: configures and activates itself, and starts RViz. Arguments `robot_id`, `use_sim_time`, `params_file`, `rviz` (default true) |
| `config/slam.rviz` | RViz view: map, scan, robot model, TF (Fixed Frame `map`) |
| `maps/warehouse_dev_sim.{pgm,yaml}` | The map from test run 1 in `lolo_warehouse_dev` (see §5). **A simulation result, not a survey** |
| `maps/warehouse_full_sim.{pgm,yaml}` | The map from the full world `lolo_warehouse.sdf` (see §5.1) |

## 3. Configuration [chosen unless stated]

| Parameter | Value | Note |
|---|---|---|
| `resolution` | 0.05 m | chosen |
| `min_laser_range` / `max_laser_range` | 0.30 / 25 m | min drops self-hits [A]; the simulated sensor reaches 30 m (real value TBD) |
| `minimum_travel_distance` / `heading` | 0.3 m / 0.3 rad | chosen |
| `map_update_interval` | 2.0 s | chosen |
| `transform_publish_period` | 0.05 s | `map -> odom` rate |
| `enable_interactive_mode` | false | no RViz editing plugin needed |
| Everything else | `slam_toolbox` defaults | loop closing on |

**All values are provisional and tuned for a clean simulated scan, not for a real LiDAR.**

## 4. Run

```bash
# terminal 1: robot with EKF, sensors and the safety path
ros2 launch lolo_gazebo robot_sim.launch.py sensors:=light ekf:=true safety_gate:=true lift_supervisor:=true
# terminal 2: SLAM and RViz (config/slam.rviz); add rviz:=false when headless
ros2 launch lolo_slam slam.launch.py
```

**Full world:** add `world:=lolo_warehouse.sdf` to the `robot_sim.launch.py` line. That world runs at only **0.17 to 0.20 of real time** (§5.1), so driving is five times slower than the clock suggests; the dev world runs at 0.7 to 0.9. Drive with teleop (keep the forks lowered; arm with Options on the PS4). Multi-robot: `slam.launch.py robot_id:=lolo_01` (RViz topics are remapped to `/lolo_01/...`; set the Fixed Frame to `lolo_01/map` by hand) puts the node in `/lolo_01`, with frames `lolo_01/map`, `lolo_01/odom`, `lolo_01/base_footprint`, scan `/lolo_01/scan`, map `/lolo_01/map` and TF on `/lolo_01/tf`.

## 5. Tests and results [T]

Test kit (outside the workspace): `~/lolo_tests/slam/` (`run_slam.sh`, `run_slam_ns.sh`, `drive_route.py`, `analyze_map.py`, `tfcheck.py`). Conditions: headless Gazebo, `lolo_warehouse_dev`, `sensors:=light` (720 rays, 10 Hz), `ekf:=true`, `safety_gate:=true`, forks lowered, domain 91, partition `lolo_slam_test`, one robot.

**Route:** a closed-loop waypoint follower through the safety gate drives the aisle loop x -8 to 6 m, y -7.5 to -3.5 m (world) twice around the staging pallet, then home: 10 waypoints, all reached; 285 s of simulation in 400 s of wall time (**real-time factor 0.71**).

| Check | Result |
|---|---|
| Lifecycle | `slam_toolbox` reaches `active` |
| TF publishers | `ekf_filter_node` (odom to base), `robot_state_publisher`, `slam_toolbox` (map to odom); one publisher per transform |
| Scan self-hits | nearest return 2.23 m over 20 scans at rest, so nothing from the body inside the 0.30 m cut-off (robot parked in the open) |
| `map -> odom` correction | 0.000 m at start; **-0.068 m, -0.035 m, +0.28 deg after two laps** (small: the EKF odometry was already good) |
| Wall lines against the world interior (x -12..12, y -9..9 [R]) | west -11.91 m (+0.09), east 12.04 (+0.04), south -9.06 (-0.06), north 8.99 (-0.01) |
| Stray cells outside the interior by more than 0.3 m | 5 of 3768 occupied cells (0.1 %) |
| Repeatability, run 1 against run 2 | nearest-occupied-cell distance: median 0.0 cm, 95th percentile 10 cm, maximum 97 cm |
| Pose-graph save | `serialize_map` returns 0; file 36 MB (kept outside the workspace) |
| Map save | `map_saver_cli` writes `.pgm` and `.yaml` (669 x 766 cells, 426 m2 free) |

**Frame offset.** The map origin is the robot's spawn pose, so **`map` is the world shifted by (-9.75, -6.75) m with no rotation** for the default spawn. The wall-line check applies this offset. Any later use of the saved map (AMCL, Nav2) must start the robot at the same pose or give an initial pose.

**Namespaced start (two robots, `robot_id:=lolo_01` and `lolo_02`, no driving):** both nodes `active`; maps published on `/lolo_01/map` (482 x 631 cells) and `/lolo_02/map` (535 x 362); per-robot TF on `/lolo_0N/tf` with publishers `ekf_filter_node`, `robot_state_publisher`, `slam_toolbox`; `map -> odom` exists with prefixed frames; no un-namespaced topic and no global `/tf`. **Bug found and fixed:** `slam_toolbox` publishes `/map` and `/map_metadata` with absolute names, so both robots wrote to one `/map`; `slam.launch.py` now remaps them into the namespace.

### 5.1 Full world `lolo_warehouse.sdf` [T, 2026-12-04]

Same stack and settings as §5 (headless, `sensors:=light`, `ekf:=true`, `safety_gate:=true`, forks lowered, domain 91). The route is a snake through the three 3.5 m aisles with turns only in the junctions and the west turning area (the robot is 0.91 m wide with 2.37 m of forks); a LiDAR guard stops the run at a return closer than 0.35 m (it never fired).

| Check | Result |
|---|---|
| Real-time factor | **0.17**: 526 s of simulation took 3121 s of wall time (the dev world gave 0.71 with the same stack) |
| Route | 12 waypoints reached; **one timed out** (see below) |
| Wall lines against the world interior | west -12.00 m (+0.00), east 12.00 (+0.00), south -8.97 (+0.03), north 9.03 (+0.03) |
| Stray occupied cells outside the interior by more than 0.3 m | 4 of 4997 |
| Rack rows | all three rows (y = -1, 3.6, 8.2) appear in the map (447, 633, 470 occupied cells inside their footprints) |
| `map -> odom` correction after 526 s | -0.072 m, -0.261 m, +0.20 deg |
| Pose graph and map save | both succeed; map 760 x 903 cells, 419 m2 free |

**Why the full world is slow (measured, no world file changed):** the real-time factor is 0.20 without sensors against 0.86 in the dev world. Removing the 34 pallets (each 16 to 17 box collisions) gives 1.00; removing racks, clutter, or making the pallets static does not help. The racks alone cost nothing. The cause is the number of pallet collision shapes, not their dynamics. Options (not done): map in the dev world, or reduce the pallet collision count in the generator.

**Open: one stall.** At waypoint 5, (-8.8, 5.9), the robot stopped 0.93 m short at world (-8.8, 5.0) for 150 s of simulation, then moved on to the next waypoint. The map shows no obstacle there and the log has only the routine steering-velocity-limit message (also present in the dev run). Cause **not found**; the run does not show whether it is physical or caused by the test driver.

## 6. Saving and reusing a map

A saved map is used for localization by AMCL: see [06_LOCALIZATION.md §15](06_LOCALIZATION.md#15-update-2026-12-04-step-11-amcl-localization-in-a-saved-map).

```bash
# occupancy grid (single robot)
ros2 run nav2_map_server map_saver_cli -f ~/work_ros2/lolo_amr_forklift/src/lolo_slam/maps/<name>
# pose graph, to continue mapping later
ros2 service call /slam_toolbox/serialize_map slam_toolbox/srv/SerializePoseGraph "{filename: '/path/<name>'}"
```

The pose graph is large (36 MB after two laps); keep it outside version control. Namespaced saving (`__ns:=/lolo_01`) is **not tested**.

## 7. Limits and open items

- **Not tested:** the real LiDAR; `sensors:=full` (1440 rays); more than one lap in the full world (§5.1 has one pass); driving with more than one robot at once; namespaced map saving; loading a saved map; a mapped area beyond the aisle loop (the racks' interior and the north rows were seen only through gaps).
- **No loop-closure log.** Debug logging was off. The evidence is the small `map -> odom` correction and the wall lines after two laps, not a count of closures.
- **TF timing for navigation.** `slam_toolbox` stamps `map -> odom` slightly ahead of the scan and publishes one sample when the robot is still, so a TF lookup at the latest common time can fail by about 0.15 s (observed as an extrapolation error, the tree is connected). `lolo_navigation` must set a `transform_tolerance` of at least the 0.05 s publish period, with margin.
- **Simulation speed.** Real-time factor 0.71 for one robot with the EKF, sensors and SLAM. Two robots were slower; not measured.
- **Mast masking, fork-end blind spot and the real sensor mounts** remain as in [Sensors](02_SENSORS.md).
- **Process note.** Another project (an arm) also uses the test domains 22, 32 and 77 on this computer; these tests use domain 91 and abort if the domain is not empty.

## 8. Documents that should mention this step
`SYSTEM_ARCHITECTURE.md` (section on `lolo_slam`), `PROJECT_OVERVIEW.md` (roadmap stage 4 status) and `MULTI_ROBOT_NAMESPACE_ARCHITECTURE.md` (status table). Only the last one was updated.
