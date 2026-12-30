# Multi-Robot Namespace Architecture

| Item | Value |
|---|---|
| Date | 2026-12-03, updated 2026-12-23 |
| Status | Namespace approach approved. Phases 1a to 5 done (see Implementation status). **Two robots in warehouse v2 set up (section 13): driving works; navigation, docking and missions are not fully verified.** Known issue: the two-robot simulation pauses (section 13.5). Sections 1 to 12 are the earlier record and are kept as written |
| Environment | Ubuntu 24.04, ROS 2 Jazzy, Gazebo Harmonic 8.15.0; `controller_manager` 4.48.1, `tricycle_controller` 4.42.1, `gz_ros2_control` 1.2.20 |
| Related | [Teleoperation](05_TELEOPERATION.md), [Localization](06_LOCALIZATION.md), [ROS 2 control](04_ROS2_CONTROL.md), [System architecture](SYSTEM_ARCHITECTURE.md) |

Tags: **[S]** read in LOLO source · **[R]** read in a reference repository (not run) · **[T]** confirmed by a test run in this document · **[P]** proposal · **[?]** unknown.

## 1. Test objective and environment
Objective of Phase 1a: show that two LOLO controller stacks can run side by side in ROS namespaces, with isolated topics, per-robot TF topics and no cross-talk, before any file in the workspace is changed. Mock hardware only, no Gazebo, so `gz_ros2_control` namespacing is **not** covered.

Environment [T]: workspace `~/work_ros2/lolo_amr_forklift`, `ROS_DOMAIN_ID=77` (22 and 32 belong to other projects), `ROS_LOCALHOST_ONLY=1`, `ros2 node list` empty before each run, other projects untouched. Each launch ran in its own process group, so only test processes were stopped.

## 2. Test setup and commands
Kit (outside the workspace): `~/lolo_tests/ns_feasibility/` (`two_robots_mock.launch.py`, `check.sh`, `xcheck.py`, `run_all.sh`, `run_x.sh`, `results/`). The launch reads the installed `lolo_description` and `lolo_controller` files read-only, writes only temporary YAMLs under `/tmp`, and starts per robot `robot_state_publisher` (`frame_prefix: <robot>/`, `/tf` remapped to `tf`), `ros2_control_node` (same remap) and a spawner for `joint_state_broadcaster`, `tricycle_controller`, `fork_controller`. The `keys` argument rewrites the controller YAML node keys: `plain` unchanged, `ns` to `/<robot>/<node>`, `wild` to `/**/<node>`.

`check.sh` was used as approved. Its cross-talk step was **inconclusive** (it stopped the command before sampling odometry, so no values were printed). A separate script, `xcheck.py`, was added (kit files unchanged): it commands `lolo_01` at 0.2 m/s for 5 s while sampling both robots' odometry and TF at the same time, after a 3 s baseline.

## 3. Results for all three configurations

| Test | Controller startup | Topics isolated | TF isolated | Cross-talk test | Result |
|---|---|---|---|---|---|
| `ns` | Both robots: 3 of 3 controllers active | Yes, 20 topics per robot under `/lolo_0N/` | Yes: per-robot `/lolo_0N/tf`, nothing on global `/tf`. **Controller frames are not prefixed** (section 7) | PASS | **Works** (frame-prefix gap open) |
| `wild` | Same as `ns` | Same | Same | PASS | **Works** (same gap) |
| `plain` | **Failed**: `The 'type' param was not defined for 'joint_state_broadcaster'`, both spawners exit 1 | Only controller-manager and `robot_state_publisher` topics, no controller topics | `/lolo_0N/tf` exists but carries nothing | Not possible (no controllers, no odometry) | **Fails**, as predicted |

## 4. Controller startup [T]
- `ns` and `wild`: `ros2 control list_controllers -c /lolo_0N/controller_manager` shows `fork_controller`, `tricycle_controller` and `joint_state_broadcaster` **active** on both robots. Spawner log: "Configured and activated" for all three on each robot, both spawners "finished cleanly".
- Both `robot_state_publisher` and both `controller_manager` nodes started in all three runs. Nodes under namespaces (12 per run in `ns`/`wild`): `controller_manager`, `fork_controller`, `joint_state_broadcaster`, `lolo_mock_system`, `robot_state_publisher`, `tricycle_controller`.
- `plain`: parameter keys without a namespace are not applied to a namespaced controller manager, so the controller `type` parameters are missing. **Both** `ns` and `wild` key formats work; `plain` (today's `controllers.yaml` unchanged) does not.

## 5. Topic isolation [T]
In `ns` and `wild` every robot topic is under its namespace, for example `/lolo_01/tricycle_controller/cmd_vel`, `/lolo_01/tricycle_controller/odom`, `/lolo_01/joint_states`, `/lolo_01/dynamic_joint_states`, `/lolo_01/robot_description`, `/lolo_01/fork_controller/joint_trajectory`, `/lolo_01/tf`, `/lolo_01/tf_static`, and the same for `lolo_02`. No shared topic appeared. The existing relative interface names are kept under the namespace, which supports the approved convention.

## 6. TF isolation [T]
- `/lolo_0N/tf` publishers: `robot_state_publisher` and **`tricycle_controller`** (both in the robot's namespace). This confirms the `/tf` remap on `ros2_control_node` redirects the controller's odometry TF. This was the main open risk from the first report, resolved for mock hardware.
- `robot_state_publisher` frames are prefixed: `lolo_01/base_link`, `lolo_01/steering_link`, `lolo_01/drive_wheel_link`, `lolo_01/mast_inner_link`, `lolo_01/fork_carriage_link` and so on.
- `tf_static` content (fixed joints such as `base_footprint` to `base_link`) was not sampled [?].

## 7. Global `/tf` and the frame-prefix finding [T]
- **Global `/tf` had no publishers and received no transforms from either robot** in `ns` and `wild`.
- **Finding:** the controller's odometry transform is `odom` to `base_footprint`, **unprefixed, on both robots** (odometry header `odom`, child `base_footprint`). With `frame_prefix`, the description tree uses `lolo_01/...`, so the controller transform is not connected to the robot tree, and two robots both publish the same unprefixed pair on separate topics. A fleet merge of TF would then collide on `odom` and `base_footprint`.
- **Follow-up test [T]** (`two_robots_mock_frames.launch.py`, `xcheck2.py`, `keys:=ns` and `keys:=wild`): setting `odom_frame_id: <robot>/odom` and `base_frame_id: <robot>/base_footprint` on each `tricycle_controller` through a per-robot node-keyed YAML file makes the odometry header read `lolo_0N/odom` to `lolo_0N/base_footprint`. Merging `/lolo_0N/tf` and `/lolo_0N/tf_static`, each robot has 22 edges and 23 frames, **one root (`lolo_0N/odom`), no unprefixed frame, and all frames reachable from the root**. Nothing appeared on global `/tf` or `/tf_static`. Cross-talk again passed (lolo_02 vx 0.0 while lolo_01 reached 0.2).
- First attempt, recorded for honesty: passing the override as an inline dict in `Node(parameters=[...])` had **no effect** (frames stayed unprefixed, result FAIL), because launch turns a nested dict into parameter names, not a node-keyed section. The override must be a YAML file keyed by node name, or an equivalent mechanism.
- Open: the EKF, sensor `frame_id`s and Gazebo-side frames are not covered; `lolo_01/odom` to `map` linking is a later design item.

## 8. Cross-talk [T]
`xcheck.py`, `lolo_01` commanded at 0.2 m/s for 5 s:

| | lolo_01 | lolo_02 |
|---|---|---|
| Baseline (3 s, no command), max abs vx | 0.0 (300 samples) | 0.0 (300 samples) |
| During command, max vx | **0.2000** | **0.0000** |
| Distance travelled in odometry | 0.9324 m | 0.0000 m |

Identical in `ns` and `wild`. Result: PASS. Mock hardware echoes commands, so this tests command and odometry routing, not physics.

## 9. Errors and limitations
- **Not a Gazebo test.** The `gz_ros2_control` plugin, its controller manager name, spawn and bridge namespacing are untested [?].
- `plain` fails (expected).
- Log noise, all runs: "remapping arguments to the controller_manager node is deprecated, use `--controller-ros-args` of the spawner" (warning, works today); "Could not enable FIFO RT scheduling" (no real-time permission); "Received TwistStamped with zero timestamp" (stamp 0 is replaced by now, as in Step 08). At shutdown: `pal_statistics ... context cannot be slept with because it's invalid` (error text during teardown, in all three runs, including `plain`; not investigated, appears shutdown-related).
- `ROS_LOCALHOST_ONLY` is reported as deprecated in Jazzy but honoured.
- Only `tricycle_controller` odometry and `/lolo_0N/tf` were examined for TF content. `lift_supervisor`, `motion_gate`, EKF and teleop were **not** run under namespaces.
- The original `check.sh` cross-talk step gave no result; `xcheck.py` replaced it.

## 10. Recommended namespace configuration
- Namespace per robot, relative interface names, `/tf` remapped to `tf` on `ros2_control_node`, `robot_state_publisher` and spawners [T].
- Controller YAML node keys must be namespace-aware. Prefer **`/**/<node>`** ([T] works; one file serves every robot and the single-robot case), over `/<robot>/<node>` ([T] works but needs a rewritten file per robot).
- Controller frame parameters set per robot (`odom_frame_id`, `base_frame_id`) through a node-keyed per-robot YAML file [T, section 7].
- The earlier approved convention stands: `robot_id` = namespace = Gazebo model name = frame prefix, empty by default so the current single-robot names do not change.

## 11. Phase 1a verdict
**PASSED** for namespace, topic isolation, per-robot TF topics, frame prefixes and cross-talk, with mock hardware. The follow-up closed the frame-prefix gap: per-robot trees are single, connected and fully prefixed. This says nothing about Gazebo, the EKF or sensor frames.

## 12. Recommendation for Phase 1b (not approved, not started)
1. Phase 1b: scratch copy of the xacro with `gz_ros2_control` namespaced, two entities in one world, check the controller manager name, the `/tf` remap in the plugin, per-robot sensor bridge and a shared `/clock`.
2. Then the phased implementation in the earlier plan: description and Gazebo, controller and safety, localization and teleop, validation.

## Reproduce
```bash
cd ~/work_ros2/lolo_amr_forklift && source install/setup.bash
ros2 node list                      # use a domain where this is empty
export ROS_DOMAIN_ID=77 ROS_LOCALHOST_ONLY=1
T=~/lolo_tests/ns_feasibility
ros2 launch $T/two_robots_mock.launch.py keys:=ns      # terminal 1 (also try wild, plain)
python3 $T/xcheck.py                                    # terminal 2, after about 25 s
$T/check.sh                                             # terminal 2, controllers and topics
# frame-prefix follow-up (replace the launch line above with the _frames launch):
#   ros2 launch $T/two_robots_mock_frames.launch.py keys:=ns   then   python3 $T/xcheck2.py
# stop terminal 1 with Ctrl-C, then:
ros2 node list; ros2 daemon stop
```

## Documentation update plan
Updates to existing documents, once a phase is approved: `01_ROBOT_DESCRIPTION.md` (`robot_id` argument), `03_GAZEBO.md` and `02_SENSORS.md` (per-robot spawn, bridge, frames), `04_ROS2_CONTROL.md` (namespaced controller manager, YAML keys), `05_TELEOPERATION.md` (per-robot mux, robot selection), `06_LOCALIZATION.md` (namespaced EKF and frames), `SYSTEM_ARCHITECTURE.md` (pointer to this file).

## Phase 1b result: `gz_ros2_control` in Gazebo [T]
Scratch test (`~/lolo_tests/ns_feasibility_gz/`, headless Gazebo, own `GZ_PARTITION`, two robots in one world, sensors off). With `<ros><namespace>/lolo_0N</namespace><remapping>/tf:=tf</remapping></ros>` in the plugin: both controller managers live at `/lolo_0N/controller_manager`, 3 of 3 controllers active on each, 20 topics per robot under its namespace, one connected prefixed TF tree per robot on `/lolo_0N/tf`, nothing on global `/tf`, cross-talk 4.6e-19 m/s. **Control case** without the tags: one global `/controller_manager` and `/gz_ros_control`, namespaced spawners fail. So the tags are required; they are generated by `gazebo.xacro` from `robot_id`. Unknowns: more than two robots, real-time factor.

## Implementation status

| Phase | Package | State |
|---|---|---|
| 1a | Mock-hardware test | Passed (sections 3 to 11) |
| 1b | `gz_ros2_control` in Gazebo | **Passed** (above) |
| 2a | `lolo_description` | **Done 2026-12-03**: `robot_id` argument, sensor topics and frame ids, plugin namespace tags. Empty `robot_id` is byte-identical to before ([01_ROBOT_DESCRIPTION.md](01_ROBOT_DESCRIPTION.md)) |
| 2b | `lolo_gazebo` | **Done 2026-12-03**: `spawn_robot.launch.py`, `multi_robot_sim.launch.py`, `config/robots.yaml`. Tested with two robots, sensors `off` and `light`; `full` and the Gazebo window not tested ([03_GAZEBO.md](03_GAZEBO.md)) |
| 3 | `lolo_controller`, `lolo_safety` | **Done 2026-12-03**: relative names, `/**` parameter keys, `robot_id` launch argument. Single robot 9/9 and two robots 14/14 checks passed in headless Gazebo, including independent simulated stops ([04_ROS2_CONTROL.md](04_ROS2_CONTROL.md)). `safe_stop` under a namespace not run |
| 4 | `lolo_localization`, `lolo_teleop` | **Done 2026-12-03**: namespaced EKF with prefixed frames, per-robot teleop mux, PS4 robot selection (D-pad), keyboard per namespace. 20/20 two-robot and 8/8 single-robot checks passed with a simulated `/joy`. **Found and fixed a Step 08 bug: `keyboard_teleop` could not start.** Not tested with the real PS4 ([05_TELEOPERATION.md](05_TELEOPERATION.md), [06_LOCALIZATION.md](06_LOCALIZATION.md)) |
| 5 | Validation scripts (`validate_*.py`, `ekf_check.py`) take a namespace | **Done 2026-12-03**: `--robot-id` for all three; P4, D1, T1 to T4, I1 and the EKF straight-line checks passed for two robots and for one. **Found and fixed a Step 09 bug: `imu_covariance_relay` QoS, so the EKF never received the IMU.** Link-based tests need one robot per world ([03_GAZEBO.md](03_GAZEBO.md), [06_LOCALIZATION.md](06_LOCALIZATION.md)) |
| later | `lolo_slam` | **Namespace-ready from the start (2026-12-04):** `slam.launch.py robot_id:=...`; two-robot start-up tested (no driving). Found: `/map` is absolute in `slam_toolbox`, remapped ([07_SLAM.md](07_SLAM.md)) |
| later | AMCL in `lolo_localization` | **Namespace-ready from the start (2026-12-04):** `localization.launch.py robot_id:=...`; two-robot start-up tested, no driving ([06_LOCALIZATION.md](06_LOCALIZATION.md)) |
| later | `lolo_navigation` | **Namespace-ready from the start (2026-12-04):** `navigation.launch.py robot_id:=...`; two robots each reached one goal; needs a higher Cyclone participant limit ([08_NAVIGATION.md](08_NAVIGATION.md)) |

## 13. Two robots in warehouse v2 (2026-12-22 to 2026-12-23)

Simulation only. This is stage W6 of [13_WAREHOUSE_V2.md](13_WAREHOUSE_V2.md), split into M1 (spawn and drive), M2 (navigation), M3 (markers and docking), M4 (task manager) and M5 (coordination). Tags as above; **[U]** = reported by the user, no log reviewed.

### 13.1 Setup

| Item | Value |
|---|---|
| Robots | `lolo_01` at (0, 0, yaw 0), home at charger 1; `lolo_02` at (0, -3.2, yaw 0), at charger 2. World poses, ESTIMATED [S] |
| Fleet file | `lolo_bringup/config/robots_v2.yaml` |
| World and map | `lolo_warehouse_v2.sdf`; every robot loads `warehouse_v2_sim.yaml`. The AMCL start pose is the spawn pose, valid only while the map frame equals the world frame |
| Per robot | Controllers, motion gate (simulated stop), lift supervisor, EKF, sensor bridge, teleop mux, AMCL, Nav2, ArUco node, docking servers, `docking_manager`, `charge_manager`, simulated charger, RViz |

```bash
source ~/work_ros2/lolo_amr_forklift/lolo_env.sh        # every terminal
ros2 node list                                          # must be empty before launching
ros2 launch lolo_bringup multi_robot_bringup.launch.py
# keyboard, one terminal per robot (lolo_01, lolo_02):
ros2 run lolo_teleop keyboard_teleop --ros-args -r __ns:=/lolo_01 \
  --params-file $(ros2 pkg prefix lolo_teleop)/share/lolo_teleop/config/teleop.yaml
```

Do not start `teleop.launch.py` separately: the bringup starts one mux per robot.

| Argument | Default | Meaning |
|---|---|---|
| `robots_file` | `robots_v2.yaml` | File name in `lolo_bringup/config`, or a path |
| `navigation`, `docking`, `rviz` | `true` | AMCL and Nav2; markers and docking; one RViz per robot |
| `docking_drive` | `true` | `false`: docking commands go to a preview topic |
| `sensors` | empty | `vision` with docking, else `light` |
| `nav_timeout` | empty | Mux timeout for Nav2 commands (wall s); empty = 0.3 s of `teleop.yaml` |
| `gui`, `controller_type`, `map` | `true`, `rpp`, v2 map | |
| `nav_delay`, `nav_gap` | 60, 10 | Seconds before the first robot's Nav2, then between robots |

`lolo_gazebo/multi_robot_sim.launch.py` stays the simulation-only launch; its default fleet file `config/robots.yaml` holds **dev-world** poses, so pass `robots_file:=` for v2.

### 13.2 Changes

| File | Change |
|---|---|
| `lolo_bringup` | New `launch/multi_robot_bringup.launch.py`, `config/robots_v2.yaml`; `CMakeLists.txt` installs `config` |
| `lolo_gazebo/launch/multi_robot_sim.launch.py` | Sets `GZ_SIM_RESOURCE_PATH` for the robot meshes (without it the robots' meshes did not load [U]); accepts `sensors:=vision` |
| `lolo_teleop/launch/teleop.launch.py` | New `nav_timeout` argument |
| `lolo_docking/launch/docking.launch.py` | New `robot_id`: namespace, TF, frames, and a temporary copy of the dock database in `<robot_id>/map` |
| `lolo_docking/scripts/docking_manager.py`, `charge_manager.py` | Step programs get the robot's namespace, TF remaps and frame names |
| `lolo_docking/scripts/sim_charger.py` | New `front_poses` parameter; with `robot_id` both v2 chargers give the simulated signal |

With an empty `robot_id`, docking keeps the single-robot names.

### 13.3 Verification

| Stage | State | Evidence |
|---|---|---|
| M1 spawn and drive | **Works** [U] | User confirmed both robots operate in Gazebo. The numbered cross-talk and fork checks were not reported |
| M2 navigation | **Partly verified** [T] | Both `bt_navigator` active; each robot was seen driving a goal with a steady 0.60 m/s command. Goal arrival, localisation accuracy and whether the robots see each other were not checked |
| M3 markers and docking | **Not verified** | Launch and unit tests only: 207 tests of `lolo_docking` and `lolo_perception` passed; launch files load. The user started testing docking; no pick, drop or charge result recorded |
| M4 task manager | Not started | Its launch has no namespace argument |
| M5 coordination | Not started | |

### 13.4 Limitations

- No coordination: nothing reserves docks or aisles, and there is no task allocation.
- Docking bypasses the Nav2 collision monitor, and there is no rear obstacle sensing.
- The v2 dock poses are recorded as estimated and untested ([10_DOCKING.md](10_DOCKING.md)).
- Docking and charging time limits are wall time, so a slow simulation can exceed them (estimate: the long drive to `pick_IN1` is close to the 350 s navigation limit).
- `lolo_env.sh` sets a Cyclone participant limit of 120; no participant error was reported with this setup.

### 13.5 Known issue: the simulation pauses (accepted 2026-12-23)

**Symptom.** A robot appears to stop briefly, about once a second, then moves on.

**Cause of what is seen.** The whole simulation pauses. While driving, the speed command stayed constant at every stage from Nav2 to the drive controller, and odometry dipped to 0.50 m/s but not to zero [T].

Measurements on an i7-12700KF with an RTX 4080 SUPER, pauses longer than 0.15 s in a 30 s window of `/clock` [T]. Single runs; the settings differ in more than one item.

| Run | Real-time factor | Pauses | Longest |
|---|---|---|---|
| `light` sensors, Gazebo window, no RViz | 0.19 | 29 | 0.31 s |
| `light` sensors, no window, two RViz | 0.16 | 24 | 0.52 s |
| **Sensors off**, no window, no RViz, no navigation | 0.36 | **0** | 0.01 s |
| `vision` sensors (docking on), no RViz | 0.17 | 25 | 0.43 s |

- Sensor rendering is the likely source of the pauses. Which sensor, and whether the GPU or the Gazebo server processing is the limit, is **not known**. The user's view is that the GPU is not enough for two robots; this was not shown by measurement.
- The simulation stayed slow (0.36) even with sensors off.
- **Second effect.** Pauses can exceed the mux's 0.3 s `nav_timeout`, so a real zero command can be sent. Measured earlier: 43 command gaps over 0.3 s in 45 s, longest 0.39 s [T]. `nav_timeout:=1.0` covers this; it also delays the stop when Nav2 goes silent, so it is for simulation only. It does not remove the pauses.
- **Decision (user, 2026-12-23):** keep the issue; use the same sensor and timeout settings as the single robot. A reduced multi-robot sensor profile was added, then removed without a measured result.

### 13.6 Documents still to update

`05_TELEOPERATION.md` (`nav_timeout`), `10_DOCKING.md` (`robot_id`, charger 2 signal), `11_BRINGUP.md` (multi-robot bringup, it still says there is none), `13_WAREHOUSE_V2.md` (W6 state).
