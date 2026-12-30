# Step 09: Localization and Odometry

| Item | Value |
|---|---|
| Date | 2026-12-03 |
| Status | **Design approved (Option A, 2026-12-03). Implemented and run in headless Gazebo only.** Straight-line and stationary EKF checks are reported in section 14, and AMCL in section 15. Turns, pivots, arcs, IMU dropout and hardware are not tested. Sections 1 to 12 are the earlier record and keep their original statuses |
| Package | `lolo_localization` (new). Edits: `lolo_controller/config/controllers_sim_ekf.yaml` (new file), `lolo_gazebo/launch/robot_sim.launch.py` (`ekf` argument) |
| Consolidates | The five earlier Step 09 files (odometry, IMU, EKF, TF, validation plan). They are superseded by this file |
| Related | [Step 07 ROS 2 control](04_ROS2_CONTROL.md), [Step 06 sensors](02_SENSORS.md), [Step 06 simulation](03_GAZEBO.md), [System architecture](SYSTEM_ARCHITECTURE.md) |

**Not a safety function.** All values are simulation values. Tags: [V] read from a cited file or report · [D] derived · [R] proposed · [E] estimated, to be tuned · TBD unknown. No accuracy is claimed anywhere until section 9 holds measured results.

## 1. Overview and objectives

Provide a continuous local pose (`odom → base_footprint`) and a system odometry topic (`/odom`) from drivetrain feedback and IMU measurements, ready for later global localization. Scope: local odometry only. SLAM, AMCL and Navigation2 are **not** part of this step.

| Objective | State |
|---|---|
| Inspect the real tricycle odometry | Done (section 3) |
| Fuse wheel odometry and IMU yaw rate in one EKF | Implemented, not validated |
| One owner for `odom → base_footprint`, no duplicates | Implemented (Option A) |
| Measure drift and error against Gazebo ground truth | Not run |

**Prerequisites (inspected 2026-12-03):** Step 06B drivetrain physics done and accepted; Step 06C sensors done with one failure (IMU forward acceleration); **Step 06D does not exist** [V, [Step 07](04_ROS2_CONTROL.md)]; Step 07 phases 1 to 4 implemented and tested; Step 08 teleoperation implemented, not validated (section 9 uses teleop only for Test D). The workspace is `~/work_ros2/lolo_amr_forklift`: `lolo_arm_forklift` in the brief does not exist.

## 2. Localization architecture

```mermaid
flowchart LR
  TC[tricycle_controller] -->|/tricycle_controller/odom| EKF
  IMU[/imu/data/] --> R[imu_covariance_relay] -->|/imu/data_cov| EKF[ekf_filter_node]
  EKF -->|/odom + TF odom to base_footprint| NAV[future Nav2]
  GL[future AMCL or SLAM] -->|TF map to odom| NAV
```

| Layer | Owner | Status |
|---|---|---|
| Local odometry (`odom → base_footprint`, `/odom`) | `lolo_localization` EKF | Implemented, not validated |
| Global localization (`map → odom`) | Future AMCL or `slam_toolbox`, never both | Not implemented. The EKF never publishes it |

Local odometry and global localization stay separate. `robot_localization` 3.8.3 is installed for Jazzy [V]. `nav2_amcl` and `slam_toolbox` are installed but unused.

## 3. Wheel odometry design

| Item | Value | Source |
|---|---|---|
| Controller | `tricycle_controller` (ros2_controllers 4.42.1) | [V] `controllers.yaml` |
| Joints | `drive_wheel_joint` (velocity), `steering_joint` (position, ±1.5708 rad) | [V] |
| Geometry | wheelbase 0.804 m (PROVISIONAL, CAD), drive wheel radius 0.105 m (CAD diameter, loaded radius TBD), load wheels radius 0.100 m at y ±0.390 m | [V] `properties.xacro` |
| Feedback | closed loop (`open_loop: false`): drive velocity and steering angle from joint state | [V] |
| Topic and frames | `/tricycle_controller/odom`, `nav_msgs/Odometry`, `odom` to `base_footprint` | [V] |
| Reference point | The unsteered load-wheel axle (`base_link` origin) | [V] [system architecture](SYSTEM_ARCHITECTURE.md) F1 |
| Kinematics | Tricycle: `angle = atan(angular.z · wheelbase / linear.x)`; spin case when `linear.x == 0` | [V] controller source, jazzy branch, read not run |

**Measured behaviour (Step 06B, before Steps 07 to 09)** [V, [Step 06 simulation](03_GAZEBO.md)]:

| Test | Result |
|---|---|
| D3, D4 straight 2 m | 2.001 m forward, 1.998 m reverse, lateral under 0.5 mm, slip 0.00 % |
| D5 curve R 2 m | 2.080 m left, 2.045 m right, slip about 1.1 % |
| D6 pivot | 87° turn, yaw rate 0.189 of 0.200 rad/s (about 5 % slow) |
| D10 square, four pivots | **Odometry error 383 mm and 21.4°**; cause not isolated |

**Assessment:** suitable for straight and curved motion; **heading after pivots is not reliable**, so the gyro corrects yaw. Teleoperation never pivots (the mux spin guard). The loaded wheel radius is TBD, so the odometry scale on a real robot is unknown.

**Covariances.** The controller's defaults are all zero [V, `tricycle_controller_parameters.hpp`], which would tell the EKF the odometry is perfect. Option A sets them in the overlay `controllers_sim_ekf.yaml`:

| Quantity | Value | Rationale |
|---|---|---|
| Twist vx variance | 0.0004 | [E] stddev 0.02 m/s; straight-line error under 0.1 % |
| Twist wz variance | 0.0025 | [E] stddev 0.05 rad/s; pivot yaw about 5 % slow, so the gyro dominates |
| Pose x, y, yaw variance | 0.01, 0.01, 0.05 | [E] not fused; placeholder for other consumers |
| Unmeasured quantities | 1 000 000, or 0.01 for vy | Marks "not measured" |

## 4. IMU integration

The IMU is **virtual**: no IMU exists in the CAD, so its existence, mounting and calibration on the real robot are UNKNOWN. All values are simulation choices. No real calibration is claimed.

| Item | Value | Source |
|---|---|---|
| Frame | `imu_link`, fixed to `base_link` at its origin, X forward, Y left, Z up (PROVISIONAL) | [V] `imu.xacro` |
| Topic | Gazebo `/lolo/imu` bridged to `/imu/data`, `sensor_msgs/Imu` | [V] `bridge_sensors_*.yaml` |
| Rate | 100 Hz (measured 100.0 per simulation second) | [V] sensor validation T2 |
| Noise | Gaussian, gyro stddev 0.002 rad/s, accelerometer 0.02 m/s². Measured at rest: gyro about 0.0020, accelerometer 0.0201 | [V] `sim_sensors.yaml`, I1 |
| Verified against ground truth | Yaw rate, orientation, turning acceleration | [V] [Step 06 sensors](02_SENSORS.md) §3 |
| **Failed** | Forward acceleration reads 0.000 while the robot speeds up (+0.3 m/s²) or brakes. A free box with an IMU reads +3.060 m/s² when pushed (true +3.060) | [V] I2 |
| Unknown | Covariance fields and orientation validity in the bridged message (not echoed yet) | TBD |

**Cause of the acceleration failure: not found.** The only hypothesis on record is the velocity-commanded wheel joints, untested. Nothing was patched or computed from ground truth. Proposed Gazebo tests, to run only with your approval: (1) a box with an IMU and a velocity-driven joint; (2) LOLO moved by an applied force instead of the controller; (3) the same IMU on another link. Until the cause is known, **acceleration stays excluded**.

**Covariance relay.** `imu_covariance_relay` republishes `/imu/data` as `/imu/data_cov` and fills **only** an all-zero angular-velocity covariance with 0.002² = 4e-6 (the simulation noise). A covariance that is already set passes through. The EKF reads `/imu/data_cov`.

## 5. EKF sensor fusion using `robot_localization`

One node, `ekf_filter_node` (`lolo_localization/config/ekf.yaml`). All numbers PROVISIONAL.

| Parameter | Value | Reason |
|---|---|---|
| `two_d_mode` | true | Flat floor |
| `frequency`, `sensor_timeout` | 50 Hz, 0.1 s | Chosen; the controller odometry rate is not measured yet |
| `world_frame`, `odom_frame` | `odom` | Local filter, no `map` |
| `base_link_frame` | `base_footprint` | Same child frame as the controller odometry |
| `publish_tf` | true | Option A: this filter owns `odom → base_footprint` |
| `use_sim_time` | true | Gazebo; false only on hardware |
| Output | `/odom` (remapped from `odometry/filtered`) | One system odometry topic [V, system architecture] |
| Process and initial covariance | robot_localization example values | To be tuned |

| Source | Variable | Fused | Rationale |
|---|---|---|---|
| `/tricycle_controller/odom` | vx | **Yes** | Wheel-derived forward speed; good in 06B straight and curve tests |
| | vyaw | **Yes** (high variance) | Fine for arcs; about 5 % slow in pivots, so the gyro dominates |
| | x, y, yaw (pose) | No | Integral of vx and vyaw: fusing both counts one measurement twice |
| | vy | No | Non-holonomic base |
| `/imu/data_cov` | vyaw | **Yes** | Validated against ground truth |
| | orientation | No | Covariance unchecked; world heading differs from odom heading. Reconsider as relative yaw later |
| | ax, ay, az | **No** | Forward acceleration fails in simulation; double integration also drifts |
| | z, roll, pitch and rates | No | 2D mode |

Differential and relative modes are off: with velocity-only inputs there is nothing to difference.

## 6. TF tree architecture

```mermaid
flowchart LR
  map -->|"future AMCL or SLAM"| odom
  odom -->|"ekf_filter_node"| base_footprint
  base_footprint -->|"robot_state_publisher, fixed"| base_link
  base_link -->|"fixed"| imu_link
  base_link -->|"fixed"| sensors[laser, bumper, camera]
  base_link -->|"joint states"| links[steering, wheels, mast, forks]
```

| Transform | Publisher |
|---|---|
| `map → odom` | **None today.** Future AMCL or SLAM. The EKF never publishes it |
| `odom → base_footprint` | **With `ekf:=true`: `ekf_filter_node` only.** Without it: `tricycle_controller` (`enable_odom_tf: true` in `controllers.yaml`) |
| `base_footprint → base_link`, sensor frames, joint links | `robot_state_publisher` (URDF fixed joints, `/joint_states`) |
| Gazebo bridge | Carries no TF [V] |

**Duplicate protection.** `robot_sim.launch.py ekf:=true` selects the overlay `controllers_sim_ekf.yaml` (`enable_odom_tf: false`) and starts the relay and EKF. `controllers.yaml` and `controllers_sim.yaml` are unchanged, so without `ekf:=true` nothing changes. Never start `ekf.launch.py` against a simulation started without `ekf:=true`: both would publish `odom → base_footprint`. Frame names match: controller `odom` and `base_footprint`, EKF `odom` and `base_footprint`. `base_link` is at the load-wheel axle with +X toward the drive wheel; the forks point toward −X [V, [Step 05](01_ROBOT_DESCRIPTION.md)].

## 7. ROS 2 topics, frames and parameters

| Name | Type | From → to | Notes |
|---|---|---|---|
| `/tricycle_controller/odom` | `nav_msgs/Odometry` | controller → EKF | Wheel odometry, covariances from the overlay |
| `/imu/data` | `sensor_msgs/Imu` | bridge → relay | `imu_link`, 100 Hz |
| `/imu/data_cov` | `sensor_msgs/Imu` | relay → EKF | Gyro covariance filled if zero |
| `/odom` | `nav_msgs/Odometry` | EKF → consumers | `odom` → `base_footprint` |
| `/tf` | `tf2_msgs/TFMessage` | EKF | `odom → base_footprint`, 50 Hz expected |
| `/clock` | `rosgraph_msgs/Clock` | bridge | All Step 09 nodes use sim time |

| Parameter file | Content |
|---|---|
| `lolo_localization/config/ekf.yaml` | EKF settings (section 5) |
| `lolo_controller/config/controllers_sim_ekf.yaml` | `controllers_sim.yaml` plus `enable_odom_tf: false` and the covariances (section 3) |
| `robot_sim.launch.py ekf:=true` | Selects the overlay and starts `ekf.launch.py` |

## 8. Gazebo ground-truth comparison

Ground truth is the Gazebo pose of the model `lolo` (the `base_footprint` frame, [D]) from `/world/<world>/dynamic_pose/info` through the Gazebo Transport Python API, never the controller odometry. The same method is used by `lolo_gazebo/tools/validate_physics.py` [V]. The world name is `lolo_warehouse` for the dev and demo worlds [V]. `lolo_localization/test/ekf_check.py` takes poses at the start and end of each segment, expresses the motion in the start frame (forward, left, yaw) and prints the error of the raw and the filtered odometry against truth. Gazebo Transport is separated by `GZ_PARTITION`, not by the ROS domain: use the same value in every terminal.

## 9. Validation and testing plan

**Status: NOTHING RUN.** Static checks by Claude (no ROS run): syntax of the new and edited Python files pass; `ekf.yaml` configs have 15 entries and covariance matrices 225; the overlay equals `controllers_sim.yaml` plus three `tricycle_controller` keys.

Setup (simulation only; check the ROS domain is empty first):
```bash
cd ~/work_ros2/lolo_amr_forklift
colcon build --packages-select lolo_localization lolo_controller lolo_gazebo lolo_teleop
source install/setup.bash
export ROS_DOMAIN_ID=<N> ROS_LOCALHOST_ONLY=1 GZ_PARTITION=<unique>
ros2 node list --no-daemon                   # must be empty
ros2 launch lolo_gazebo robot_sim.launch.py sensors:=light ekf:=true gui:=false
# second terminal, same exports
python3 src/lolo_localization/test/ekf_check.py lolo_warehouse --tests stationary,straight,arc
# optional ,pivot ; add --cmd-topic /lolo_safety/cmd_vel_in when safety_gate:=true
```
`sensors:=light` (or `full`) provides the IMU.

| Test | How | Expected | Result |
|---|---|---|---|
| A stationary | `--tests stationary` (30 s) | Small drift; gyro mean near 0, noise near 0.002; non-zero `/imu/data_cov` covariance | NOT RUN |
| B straight | `--tests straight` | Forward then reverse; raw and filtered against truth | NOT RUN |
| C turning | `--tests arc` (and `pivot`) | Left and right; heading against truth | NOT RUN |
| D combined | Teleop (keyboard or PS4) while echoing `/odom` position | Continuous, no jumps | NOT RUN |
| E EKF | Compare `raw` and `filt` error lines; `/odom` covariance | Filtered yaw not worse than raw; covariance finite | NOT RUN |
| F TF | `ros2 run tf2_tools view_frames`; the stationary test prints the `odom → base_footprint` rate and the `/tf` publishers | Complete tree, one publisher at about 50 Hz, no `map → odom` | NOT RUN |
| G IMU dropout | `pkill -f imu_covariance_relay` (check with `pgrep -af` that it is yours) while driving an arc | Filter continues on wheel odometry; heading degrades; no crash | NOT RUN |
| G odometry dropout | Not possible cleanly: deactivating `tricycle_controller` crashes Gazebo (Step 07 Phase 3, open) | – | NOT PLANNED |

Extra checks before the tests: echo `/imu/data` and `/imu/data_cov` once and record the covariance fields; `ros2 topic hz /tricycle_controller/odom`; `ros2 topic info /tf -v` (one publisher of `odom → base_footprint`); repeat Step 06B D3 to D6 with `validate_physics.py` to see whether Step 07 changed those results. Paste each output and Claude will fill the table with measured numbers only.

## 10. Known limitations and risks

| Item | State |
|---|---|
| IMU forward acceleration | Fails in simulation; cause unknown; not fused |
| Bridged IMU covariance | Not checked; the relay covers a zero gyro covariance only |
| Pivot slip (D10: 383 mm and 21.4°) | Cause not isolated; sets how much wheel yaw is trusted |
| Loaded drive wheel radius | TBD; odometry scale on hardware unknown |
| Real IMU: existence, position, calibration | UNKNOWN. Everything is simulated |
| Odometry dropout test | Not possible without the Step 07 re-activation crash |
| All covariances, process noise, 50 Hz | [E] untuned |
| Step 08 teleop | Not validated; Test D depends on it |
| No hardware | No real robot, no real emergency stop, no drive watchdog |

## 11. Implementation roadmap

| Phase | Work | State |
|---|---|---|
| 1 | Raw odometry tests A to D against ground truth; recheck Step 06B results | Not run |
| 2 | Echo `/imu/data` covariances; investigate the acceleration failure | Not run |
| 3 | `lolo_localization` package, EKF config and launch, controller overlay, `ekf` launch argument | **Implemented** (not built) |
| 4 | Tests E to G | Not run |
| 5 | Tune covariances from measured results; update this document | Pending |
| Later | AMCL or SLAM (`map → odom`), Navigation2 | Out of scope |

Backups of edited files: `~/lolo_backups/step09/` (`robot_sim.launch.py`, `lolo_gazebo/package.xml`).

## 12. References

- [robot_localization](https://github.com/cra-ros-pkg/robot_localization) (3.8.3 installed here)
- [REP-105 Coordinate Frames for Mobile Platforms](https://www.ros.org/reps/rep-0105.html), [REP-103 Standard Units and Coordinate Conventions](https://www.ros.org/reps/rep-0103.html)
- [ros2_controllers `tricycle_controller`, jazzy branch](https://github.com/ros-controls/ros2_controllers/tree/jazzy/tricycle_controller)
- Project: [Step 05 robot description](01_ROBOT_DESCRIPTION.md), [Step 06 simulation](03_GAZEBO.md), [Step 06 sensors](02_SENSORS.md), [Step 07 ROS 2 control](04_ROS2_CONTROL.md), [Step 08 teleoperation](05_TELEOPERATION.md), [System architecture](SYSTEM_ARCHITECTURE.md)


## 13. Update 2026-12-03: namespaced EKF (multi-robot)

| Item | Value |
|---|---|
| Status | **Implemented; the namespaced and single-robot starts were run in headless Gazebo.** The EKF accuracy tests of section 9 are still NOT RUN |
| Backup | `~/lolo_backups/phase4_ns/` |

`launch/ekf.launch.py` takes `robot_id` (default empty = single robot, unchanged). With `robot_id:=lolo_01`: namespace `/lolo_01`; frames `lolo_01/map`, `lolo_01/odom`, `lolo_01/base_footprint` (the same names the drive controller uses, set by `spawn_robot.launch.py`); the EKF publishes `/lolo_01/odom` and TF on `/lolo_01/tf` (`/tf` remapped to `tf`). `config/ekf.yaml` uses the node key `/**` and relative inputs `tricycle_controller/odom` and `imu/data_cov`; the IMU covariance relay uses relative `imu/data` and `imu/data_cov`. The yaml still holds the single-robot frame names; the launch overrides them. `spawn_robot.launch.py` and `multi_robot_sim.launch.py` take `ekf:=true`, which selects `controllers_sim_ekf.yaml` (the controller stops publishing `odom -> base_footprint`) and starts the EKF for each robot.

Results [T, same run as [Step 08 update](05_TELEOPERATION.md#13-update-2026-12-03-multi-robot-namespaces-and-a-keyboard-bug-fix), `sensors:=light` because the EKF needs the IMU]: per robot the publishers on `/lolo_0N/tf` are `robot_state_publisher` and `ekf_filter_node` only; the filtered odometry header is `lolo_0N/odom` to `lolo_0N/base_footprint`; each robot has one connected TF tree rooted at `lolo_0N/odom` (23 frames, all prefixed); nothing on global `/tf`. While driving at 0.100 m/s the EKF vx is 0.100, equal to the controller vx 0.100. Single robot (`robot_sim.launch.py ekf:=true`): `/tf` publishers `robot_state_publisher` and `ekf_filter_node`, frames `odom` and `base_footprint` unchanged, one tree rooted at `odom`.

Not tested: pose accuracy against Gazebo ground truth with the new names (`test/ekf_check.py` still has absolute names and frames; next phase), turns and pivots, `map` frame linking, more than two robots.


## 14. Update 2026-12-03 (Phase 5): `ekf_check.py` per robot and an IMU relay bug

`ekf_check.py <world> --robot-id lolo_01 [--cmd-topic T]` (default command topic `/<id>/tricycle_controller/cmd_vel`). Two fixes to the script: it now waits for the first `/clock` before computing its 30 s deadline (it reported everything MISSING when started after sim time 30 s), and `--cmd-topic` defaults per robot.

**Bug found and fixed: the IMU never reached the EKF.** `imu_covariance_relay` subscribed with the default reliable QoS, but the Gazebo bridge publishes the IMU best-effort, so the relay logged `New publisher ... offering incompatible QoS` and received nothing; `ekf_check` printed `IMU: NO DATA on /imu/data_cov`. The relay now subscribes with `qos_profile_sensor_data`. The bug was in Step 09 as built (not caused by namespaces), so the Phase 4 results above fused wheel odometry only. After the fix, 3000 samples in 30 s, covariance 4e-06.

Results [T, 2026-12-03, headless, two robots, `ekf:=true`, `sensors:=light`, robots at rest on flat ground, 10 s at 0.2 m/s then reverse]:

| Robot | Stationary 30 s (filtered) | Forward 1.98 m | Reverse 1.98 m | `/tf` publishers |
|---|---|---|---|---|
| `lolo_01` | 0.0 mm, yaw -0.06 deg | error 0.7 mm, yaw +0.06 deg | 0.3 mm, +0.02 deg | `ekf_filter_node`, `robot_state_publisher`; 50.0 msg/s |
| `lolo_02` | 0.0 mm, yaw +0.02 deg | 1.3 mm, -0.11 deg | 2.4 mm, -0.12 deg | same |
| single robot | 0.0 mm, yaw +0.04 deg | 0.4 mm, -0.04 deg | 0.1 mm, -0.07 deg | same |

These are straight-line and stationary results only: **turns, pivots and arcs, IMU dropout and the real-time factor are not tested.** One earlier run showed a wild reverse leg (raw +27 m against a truth of -1.7 m) and EKF nodes that had disappeared; its launch had been interrupted (SIGINT to `robot_state_publisher` and EKF in the log, cause unknown, another project was also active on the test domain). It did not reproduce in two clean runs.


## 15. Update 2026-12-04 (Step 11): AMCL localization in a saved map

| Item | Value |
|---|---|
| Status | **Implemented; tested in headless Gazebo only** (simulated clean scan, one robot for the accuracy tests). Nothing tested on hardware or with a real LiDAR |
| Tool | `nav2_amcl`, `nav2_map_server`, `nav2_lifecycle_manager` 1.3.13 (Jazzy) [V `dpkg`] |
| Files | `config/amcl.yaml`, `launch/localization.launch.py`, `config/localization.rviz` in `lolo_localization`; backups of `package.xml` and `setup.py` in `~/lolo_backups/amcl/` |
| Map | default `lolo_slam/maps/warehouse_dev_sim.yaml` (see [07_SLAM.md](07_SLAM.md)); `package.xml` gained a dependency on `lolo_slam` and Nav2 |

**Design [R, approved by the user on 2026-12-04].** AMCL publishes `map -> odom` only; the EKF keeps `odom -> base_footprint` (AD-9). **Never run it together with `lolo_slam`** (both publish `map -> odom`). Motion model `nav2_amcl::DifferentialMotionModel` as an approximation for the tricycle [A]; likelihood-field laser model on `/scan` with the mapping cut-offs (0.30 to 25 m); 500 to 2000 particles; `transform_tolerance` 0.3 s (AMCL stamps `map -> odom` ahead by this; `lolo_navigation` needs at least the same); recovery particles on (`recovery_alpha_fast` 0.1, `recovery_alpha_slow` 0.001). Node keys `/**/amcl` and `/**/map_server`; `robot_id` namespaces the nodes and prefixes the frames like the other packages. All numbers are provisional.

```bash
ros2 launch lolo_gazebo robot_sim.launch.py sensors:=light ekf:=true safety_gate:=true lift_supervisor:=true
ros2 launch lolo_localization localization.launch.py     # map_server + amcl + lifecycle manager + RViz
# start pose in the MAP frame (default 0 0 0 = the spawn pose of the mapping run):
#   localization.launch.py initial_x:=0.0 initial_y:=3.0 initial_yaw:=0.0  |  RViz "2D Pose Estimate"
# lost robot:  ros2 service call /reinitialize_global_localization std_srvs/srv/Empty
```

**Frame note.** The saved maps use the spawn pose (-9.75, -6.75, yaw 0 in the world) as the map origin, so a robot at the default spawn starts at (0, 0, 0) in the map.

**Results [T, 2026-12-04, headless, `lolo_warehouse_dev`, `sensors:=light`, `ekf:=true`, domain 91; evaluator `~/lolo_tests/amcl/amcl_eval.py`; error against Gazebo ground truth]. Provisional target [R]: 0.10 m and 2 deg median.**

| Test | Result |
|---|---|
| Start-up | `map_server` and `amcl` reach `active`; AMCL is the only `map -> odom` publisher |
| A. Aisle loop (35 m, 346 poses), correct initial pose | position error **median 3.9 cm**, 95 % 8.1 cm, max 9.9 cm; heading median 0.29 deg, 95 % 0.72 deg, max 1.10 deg (target met) |
| B. Wrong initial pose (+2.24 m, +46 deg) then driving | recovery **off:** heading recovered, **position stayed about 2 m off** for the whole lap (median 192 cm). Recovery **on:** converged (below 0.30 m and 5 deg, staying) **88 sim s** after the injection, then median 1.9 cm, max 6.9 cm. The first lap with recovery on: median 3.9 cm (unchanged) |
| C. Lost robot: spawn at (-2.0, -3.5), AMCL told (0, 0, 0), then global localization while driving | converged **10.5 sim s** after the request; afterwards median 3.7 cm, 95 % 9.8 cm, max 29.8 cm |
| D. Two robots, `robot_id:=lolo_01` / `lolo_02` (initial poses (0,0,0) and (0,3,0)) | both stacks `active`; TF publishers per robot `amcl`, `ekf_filter_node`, `robot_state_publisher`; no un-namespaced topic. The pose check only confirms the given initial poses match the spawn poses; **no driving, so not a quality test** |

**Not tested:** a real LiDAR (the simulated scan is clean, so these errors are optimistic); the full world `lolo_warehouse.sdf` (real-time factor 0.17); more than one start pose for global localization (the three rack rows look alike, so ambiguity in other places is possible and unmeasured); a moving pallet or other change in the world after mapping; kidnapping while driving; more than two robots; the `sensors:=full` profile; the real PS4/teleop with AMCL running; behaviour when the EKF is off (`ekf:=false`).

**Notes.** AMCL publishes `amcl_pose` only after a pose is set or the robot has moved by `update_min_d`/`update_min_a` (0.10 m / 0.10 rad), so a standing robot shows one latched pose. A saved map must match the world: remapping after the world changes (pallets moved) needs a new map from `lolo_slam`.
