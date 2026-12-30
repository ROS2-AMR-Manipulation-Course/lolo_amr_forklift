# 10 — Docking (`lolo_docking`)

Status 2026-12-15: docking is built and tested **in simulation only**; all values are provisional and nothing has run on hardware. Pick (D4b), drop-off by map pose (D6) and navigation to the staging pose (D5) were tested on 2026-12-10 to 2026-12-14; the charging station (section 11) on 2026-12-15, with one full run including navigation on 2026-12-16; the Nav2 fallback and hardware are still unverified. Docking software is not a safety function.

### At a glance (current state)

| Entry point | What it does | Needs |
|---|---|---|
| `/dock_pallet` (`DockPallet`, `docking_manager.py`) | Pick a pallet, or drop the carried one at a dock of `operation: drop`; optional navigation to the staging pose | `dock_database.yaml`, lift supervisor |
| `/charge_dock` (`ChargeDock`, `charge_manager.py`) | Go to a charging station, dock, confirm a steady charging current, back out and retry | `dock_database.yaml`, `sim_charger.py` in simulation |
| `/dock_robot`, `/undock_robot` | Nav2 docking server: pallet docks, rack drop, tail-first charging dock | `docking_server.yaml` |
| `/dock_robot_front`, `/undock_robot_front` | Second docking server, nose-first charging dock by map pose, simulation only | `docking_server_front.yaml` |

| File | Role |
|---|---|
| `scripts/dock_verified.py` | Dock with the camera check and retries (used by the pick) |
| `scripts/insert_forks.py` | Straight insertion into, and pull-out of, a pallet |
| `scripts/correct_pose.py`, `check_placement.py` | Localisation correction at the pick; placement check after a drop |
| `scripts/localisation_gate.py` | Refuses docking when AMCL is too uncertain |
| `scripts/docking_manager.py`, `charge_manager.py` | The two workflow action servers |
| `scripts/sim_charger.py` | SIMULATED charging signal, never for hardware |
| `tools/dock_check.py` | Gazebo test helper (teleports the model); not installed, run it from the source tree |
| `config/` | `docking_server.yaml`, `docking_server_front.yaml`, `dock_database.yaml` |

### How to read this document

| Sections | Kind |
|---|---|
| 1 to 3, 7, 11 | Current design and configuration |
| 4 to 6 | Test log of stages D1 and D2 (history) |
| 8, 9, 10 | The original plan, then the test logs of each stage; 8.10, 10.13 to 10.16 describe what was built |
| 11.5 | Latest test results (charging) |

## 1. Design

`opennav_docking` (Nav2 1.3.13) `docking_server`, plugin `SimpleNonChargingDock`, docking **backwards**; `aruco_dock_pose` of [lolo_perception](09_PERCEPTION.md) corrects the dock pose. The pick-up sequence (dock, lift, leave) belongs to `lolo_task_manager` later.

Reference: [autonomous-mini-forklift `forklift_docking`](https://github.com/ROS2-AMR-Manipulation-Course/autonomous-mini-forklift/tree/main/src/forklift_docking) (Apache-2.0, `main`, commit not pinned). Taken: server + lifecycle manager, dock database, `detected_dock_pose` remap. Changed: backwards, non-charging plugin, stamped commands, no workflow node, no charging manoeuvre.

## 2. Stages

| Stage | Content | Status |
|---|---|---|
| D1 | Package, server, dock database (pallet 8); drive output disconnected | passed (pose), 2026-12-08 |
| D2 | Reverse and stop with tips about 0.2 m short; measure error | tested 2026-12-08: not passed |
| D3 | Insert, forks down ([plan](#8-d3-fork-insertion-plan-and-results)) | D3a, D3b, D3c done 2026-12-08; D3d not approved |
| D4a | Lift and carry out, test only (no new program) | done 2026-12-10, see 8.9 |
| D4b | `docking_manager.py`, `DockPallet` action, `lift:` in the dock database, bringup starts the lift supervisor | built and tested in simulation 2026-12-10, see 8.10 (3 full picks, not the 10 planned) |
| D6 | Drop-off ([plan](#10-drop-off-design-dock-with-the-pallet--lower--leave--check-built-as-d6)) | built and tested in simulation 2026-12-14 by map pose, no slot board (10.13): 6 of 6 round trips; margin 139 of 150 mm; 10-round batch not run |
| D7 | Charging station at home: tail-first marker dock, nose-first dock by map pose, simulated charger, `/charge_dock` (section 11) | built; dock, undock and retry run in simulation 2026-12-15 (11.5); full workflow with navigation passed once (user, 2026-12-16); Nav2 fallback and hardware not verified |
| D5 | Staging by navigation, other and rack pallets | staging by navigation for the pick built and tested in simulation 2026-12-14 (10.15); other and rack pallets not approved |

## 3. Dock pose

From the plugin source: dock position = detected marker position + `external_detection_translation_x` along the dock X axis; dock yaw = yaw of (marker orientation × extra rotation); base_footprint is driven to that position, and with `dock_backwards` faces the opposite way.

| Parameter | Value | Reason |
|---|---|---|
| `external_detection_rotation_pitch` / `roll` | 1.5708 / 0 | LOLO marker frame (Z out of face) gives dock X into the pallet |
| `external_detection_translation_x` | −1.46 m | fork tips 1.264 m behind base_footprint [D, from URDF], about 0.2 m short of the face |

Offline check: `pytest src/lolo_docking/test` (replicates the maths; not a run of the server).

## 4. D1 test

```bash
colcon build --symlink-install --packages-select lolo_docking
ros2 launch lolo_gazebo robot_sim.launch.py world:=lolo_warehouse_dev.sdf sensors:=vision ekf:=true safety_gate:=true x:=7.2 y:=-1.0 yaw:=3.14159
ros2 launch lolo_localization localization.launch.py initial_x:=16.95 initial_y:=5.75 initial_yaw:=3.14159
ros2 launch lolo_perception aruco.launch.py target_marker_id:=8
ros2 launch lolo_docking docking.launch.py
ros2 topic echo /dock_pose --once
ros2 topic echo /lolo_docking/cmd_vel_preview --once
ros2 action send_goal /dock_robot nav2_msgs/action/DockRobot "{use_dock_id: true, dock_id: pallet_8, navigate_to_staging_pose: false}" --feedback
```

(The two `echo` commands run in their own terminals, started before the goal.)

| Check | Expected |
|---|---|
| Server | `Managed nodes are active` |
| `/dock_pose` (frame `odom`) | x ≈ −0.74, y ≈ 0, orientation z ≈ ±1, w ≈ 0 |
| `cmd_vel_preview` | `linear.x` negative (reverse) |
| Robot | does not move |
| Goal end | aborts after about 30 s with error 905 (expected: nothing drives the robot) |

## 5. D1 result (2026-12-08, user-reported `/dock_pose`)

| Value | Expected | Got |
|---|---|---|
| x (odom) | −0.74 | −0.762 |
| y (odom) | 0 | **+0.197** |
| heading | 180° | **−172.1° (7.9° off)** |

[D] The y error equals 1.46 m × sin 7.9°: the marker position is right (within millimetres sideways), its measured angle is not. One sample. The preview command and goal result were not reported.

Offline study (rendered images with pixel noise, 40 poses per distance; not Gazebo):

| Distance | One 60 mm marker: heading error typical / worst | Three markers (centre and ±0.35 m): typical / worst |
|---|---|---|
| 2.0 m | 7.0° / 16.8° | 0.1° / 0.4° |
| 1.5 m | 1.4° / 12.9° | 0.1° / 0.2° |
| 1.2 m | 0.4° / 1.6° | 0.0° / 0.1° |

The earlier perception test checked position only, not angle. A second reading gave y = +0.410 and 16.4° error. Three markers per face and one joint pose were approved and implemented 2026-12-08 ([09_PERCEPTION.md](09_PERCEPTION.md) §6); D1 has to be repeated.

### Repeat with three markers (2026-12-08, user-reported)

| Value | Expected | Got |
|---|---|---|
| x (odom) | −0.74 | −0.744 |
| y (odom) | 0 | +0.0002 |
| heading | 180° | 179.9° |

One reading. This is the computed target, not a docking result: the robot has not moved. The preview command direction and goal result were not reported.

## 6. D2 test

`docking.launch.py drive:=true` sends the commands to `lolo_teleop/nav/cmd_vel` (teleop mux, motion gate). `drive:=false` (default) moves nothing. `tools/dock_check.py` places the robot and measures the true error in Gazebo.

```bash
ros2 launch lolo_teleop teleop.launch.py ps4:=false
ros2 launch lolo_docking docking.launch.py drive:=true
python3 src/lolo_docking/tools/dock_check.py --start 0 0
ros2 action send_goal /dock_robot nav2_msgs/action/DockRobot "{use_dock_id: true, dock_id: pallet_8, navigate_to_staging_pose: false}" --feedback
python3 src/lolo_docking/tools/dock_check.py
```

Plan: 5 tries from `--start 0 0`, then side ±0.10 m and angle ±5°. Pass: side error under 15 mm and angle under 0.5°.

> **Correction (2026-12-08, found in D3a):** the fork-tip formula used for the results below had the wrong sign on the angle term (`v - 1.264·sin a` instead of `v + 1.264·sin a`). Angle and side values are correct. Corrected tip counts within 25 mm: best setting 16 of 19, rerun **7** of 10, together **23** of 29. Individual tip values in these tables may be off by up to about 8 mm. `scripts/dock_check.py` was fixed in D3b.

### D2 results (2026-12-08, Claude, in the user's running simulation; true Gazebo poses)

All tries reported success and none moved the pallet (the stop point is 0.2 m short). "Tips" = sideways miss of the fork tips at the pallet face; the clearance is about ±25 mm.

| Setting | Approach | Start offsets | Result |
|---|---|---|---|
| Original (k_phi 3, k_delta 2) | 0.74 m | straight to 0.10 m | side within 4 mm; angle -3.0° to +5.2°; tips up to 117 mm |
| Gentle (k_phi 2, k_delta 1) | 0.74 m | straight / 0.10 m | straight: within 0.5°; offset: 7° to 8°, tips up to 186 mm |
| Gentle | 1.24 m | 0.10 m, 5° | angle 1.5° to 5.3°, tips up to 129 mm |
| **k_phi 6, k_delta 2** | 1.24 m | straight, ±0.10 m, ±5°, combined | **19 tries: 16 with tips within 25 mm, 3 at 54 to 61 mm; 12 within 0.5°** |

- Side error at the stop was at most 3.3 mm with k_phi 6; distance 5 to 20 mm short.
- Cause of the misses [D]: the dock target in `odom` varies by 1° to 2°, and the controller still makes large steering corrections (up to about 30°) in the last 0.2 m. In the logged miss the heading moved 3.6° in that last part.
- Saved to the config: `k_phi` 6.0, `staging_x_offset` -1.25; `dock_check.py` starts at x = 6.7.
- Limits: one pallet, empty, one start distance; another project was running on the machine during part of the testing.
- Test kit: `~/lolo_tests/dock/` (`trials.py`, result JSON files).

### Rerun on a quiet machine (2026-12-08, 10 tries)

Same best setting (k_phi 6, k_delta 2, 1.24 m), own headless simulation, no other ROS launches, 1-minute load 1.0 to 4.4 on 20 cores.

| Measure | Result |
|---|---|
| Side error at the stop | at most 2.8 mm |
| Distance error | 4 to 18 mm short |
| Fork tips within 25 mm | 8 of 10 (misses 28 mm and 60 mm) |
| Angle within 0.5° | 1 of 10 (most 0.6° to 1.4°; worst 2.75°) |

**Conclusion:** the angle misses occur without other projects running, so machine load is not needed to cause them. D2 remains not passed. Both runs together: 24 of 29 tries within 25 mm at the tips. Data: `~/lolo_tests/dock/rerun10.json`, script `rerun.sh`.

### Stationary angle measurement (2026-12-08)

Robot placed at the docking point (not driving), marker dock angle compared with the true Gazebo angle: 26 poses (angle 0° to ±2°, side 0 and ±5 mm, distance ±20 mm), 40 frames each, all 3 markers seen.

| Measure | Result |
|---|---|
| Error, any single frame | at most 0.39° (RMS 0.23°) |
| Frame-to-frame variation | about 0.001° |
| Mean error over all poses | 0.00° |

- The reading is good enough to judge a finished docking [D]. The error depends on the pose, not on the frame, so averaging many frames does not reduce it.
- Suggested acceptance rule [R]: accept if the reading is within 0.6°, which keeps the true angle within about 1.0° and the tips within about 25 mm. Not implemented.
- Not covered: readings while moving or farther away (the approach showed 1° to 2° variation of the target), and a real camera, lens calibration or lighting.
- Data: `~/lolo_tests/dock/measure.json`, scripts `measure.py`, `measure.sh`.

### D2b: check and retry (2026-12-08)

`scripts/dock_verified.py`: dock, read the markers while stopped (10 frames, all 3 markers), accept if angle ≤ 0.6° and side ≤ 15 mm, otherwise undock forward 1.25 m and dock again, 3 attempts at most.

| Exit code | Meaning |
|---|---|
| 0 | docked and verified |
| 1 | not verified (missed 3 times, action failed, or no valid reading): do not insert the forks |
| 2 | interrupted; the running goal is cancelled |

```bash
ros2 run lolo_docking dock_verified.py --dock pallet_8 --marker 8 --ros-args -p use_sim_time:=true
```

Needs a rebuild of `lolo_docking`, then `docking.launch.py drive:=true`, teleop mux, localization and perception.

| Test (own headless Gazebo, same 10 starts as the rerun) | Result |
|---|---|
| Verified on attempt 1 / 2 / 3 | 3 / 4 / 1 |
| Refused after 3 attempts | 2 (true tip miss on the last attempt: 16 mm and 31 mm) |
| True tip miss of accepted dockings | 3 to 19 mm (7 measured; the 8th was not recorded) |
| Time | about 30 s, 72 s, 115 s for 1, 2, 3 attempts |
| Pallet moved | no (9 recorded) |
| Ctrl+C while reversing | exit 2, robot stopped |
| Wrong marker number | exit 1, not verified |

- Camera side reading differed from truth by up to 11 mm on accepted attempts (angle: up to 0.44°), so the 15 mm side limit is coarse.
- The pull-forward has **no obstacle check**: this command path bypasses the collision monitor.
- Offline tests: `test/test_dock_verified.py`. Live test: `~/lolo_tests/dock/d2b.sh`, `d2b.json`, `d2b_tries.out`.
- Not done: an action interface for `lolo_task_manager`, other pallets, loaded robot, real hardware.

## 7. Open items

Side clearance about ±25 mm with the model pallet and estimated fork positions; no rear obstacle sensing; collision check off until D2; velocity smoother is forward-only, so D2 sends commands to the teleop mux directly; single robot only.

## 8. D3 fork insertion: plan and results

> Status 2026-12-15: D3a to D3c were built and tested (8.6 to 8.8); the 10-run batch D3d was not approved. 8.1 to 8.5 are the original plan.

Goal: after a verified docking, reverse straight into the pallet with the forks fully down, without moving the pallet. No lifting (D4). Simulation only.

### 8.1 Geometry

| Item | Value | Source |
|---|---|---|
| Tines | 0.10 m wide at y ±0.225; top 0.045 m, bottom 0.010 m above the floor; tips 1.264 m behind `base_footprint` | [V] `properties.xacro`, lift supervisor conversion (provisional) |
| Pallet openings (model) | y 0.0725 to 0.300 m each side; underside of cross boards at 0.100 m | [V] `pallet_aruco_8/model.sdf` |
| Side clearance | **25 mm** to the outer blocks, 102 mm to the centre block | [D] |
| Height clearance | 55 mm above the tines, 10 mm below | [D] |
| Centre bracket on the carriage | reaches 0.283 m behind `base_footprint`, 0.062 to 0.190 m high, y ±0.071; **it meets the pallet face before the fork load face does** | [V] `mast_fork.xacro`; function TBD |
| Stop point | `base_footprint` 0.31 m from the face (bracket gap about 27 mm); tines 0.95 m into the 1.2 m pallet | [D][R] |
| Travel from the docking pose | 1.46 - 0.31 = 1.15 m | [D] |
| Camera | level, 0.279 m high; markers leave the view when `base_footprint` is about 0.7 m from the face | [D] from `sensors.xacro`, `sim_sensors.yaml`; not tested |

### 8.2 Finding: the current check is not enough for insertion

An angle error grows with depth. With side error `v` and angle `a` at the docking pose, the tine's offset at depth `z` into the pallet is about `v + (1.46 + z) * a` (sign confirmed by D3a). At the second block row (z = 0.67 m), 0.7° already uses 25 mm. The D2b check only judged the docking stop.

| Recorded dockings (true Gazebo poses) | Clears the original 25 mm | Clears 55 mm (0.88 m pallet) |
|---|---|---|
| 29 dockings with the best setting [D] | 17 | 24 |
| 7 accepted by `dock_verified.py` and measured [D] | 6 (one 33 mm) | 7 |

### 8.3 Stages

Each stage needs its own approval.

| Stage | Work | Project files changed | Pass when |
|---|---|---|---|
| **D3a** fit test | Place the robot on exact lines, drive straight 1.15 m; then repeat with known angle and side offsets. Measure how well the camera predicts the offset at depth | none (test scripts in `~/lolo_tests/dock/`) | zero offset: pallet moves < 2 mm; contact limit and camera error known |
| **D3b** alignment | `dock_verified.py` judges the predicted offset over the whole depth; improve the approach (filter coefficient, speeds, slowdown radius, approach length) | `lolo_docking` script, config | at least 9 of 10 verified within 3 attempts, and no accepted pose would touch |
| **D3c** insertion | New `scripts/insert_forks.py` (see 8.4) | `lolo_docking` | stops at the stop point; every abort condition shown to work |
| **D3d** end to end | 10 runs of dock, verify, insert, retract | documentation | pallet moves < 5 mm in every run; refused runs do not enter |

The limit used in D3b is set from the D3a camera error. If D3b cannot reach its target, stop and decide between a custom final-approach controller and a mechanical change (wider clearance or fork-tip guidance).

### 8.4 Insertion behaviour [R]

- **Preconditions:** its own fresh 3-marker reading passes (it does not trust an earlier result); both lift stages at 0; robot stopped.
- **Motion:** straight reverse at 0.05 m/s, zero angular command, through `lolo_teleop/nav/cmd_vel` so manual takeover and the motion gate still apply. Distance = measured face distance - 0.31 m, tracked with odometry.
- **Abort and stop:** heading changes more than 0.3°; commanded motion without odometry progress; markers (while visible) disagree with the predicted line; stale odometry; timeout; Ctrl+C.
- **Retract:** a separate request drives straight forward by the distance entered, back along the same line. No automatic retry from inside the pallet, and no steering while the tines are inside.
- **Why not Nav2 `BackUp`:** its costmap collision check would treat the pallet as an obstacle [A: not tested here].
- Command-line script first; an action interface when `lolo_task_manager` needs it.

### 8.5 Risks and open questions

| Item | Note |
|---|---|
| No contact or fork-tip sensing | A stall check is a weak substitute: a 20 kg model pallet can be pushed without stalling. Real hardware needs pallet-presence and tip sensing (TBD) |
| No rear obstacle sensing on this path | collision monitor bypassed; not a safety function |
| Centre bracket | What is it, and can the real truck go closer than 0.283 m? |
| Load position | the pallet stops about 0.12 m from the fork load face, which moves the load outward. Payload stability is an open question and affects D4 |
| Pallet and fork spacing | model pallet and CAD tines; real pallet type and any fork adjustment TBD |

### 8.6 D3a result (2026-12-08, Claude, own headless Gazebo)

**Pallet change (user-approved):** the nine marker pallets are widened from 0.80 to **0.88 m** (`generate_marker_pallets.py`), side markers move to ±0.385 m (`lolo_perception` `SIDE_OFFSET`). Side clearance 55 mm outside, 95 mm inside [D]. A simulation choice, not a standard or measured pallet; sections 8.1 and 8.2 give 25 mm for the original width. Inertia is re-estimated.

Method: robot placed at the docking pose with a set side and angle offset, then straight reverse at 0.05 m/s through teleop mux and motion gate, forks down, 20 cases. Contact = pallet moved more than 2 mm or 0.1°.

| Result | Value |
|---|---|
| Centred insertion | pallet did not move; no heading drift |
| Contact boundary (18 offset cases) | largest clean offset 52 mm, smallest touching 60 mm: matches 55 mm; formula agrees in 18 of 18 |
| Camera prediction of the offset at depth (static, at the docking pose) | error at most **4.5 mm**, RMS 3.0 mm |
| Bracket contact | pushes the pallet when `base_footprint` is closer than about 0.284 m to the face |
| Stop at the 0.31 m target | actual 0.302 to 0.304 m, bracket gap about 19 mm |
| Markers leave the camera view | at about 0.74 m from the face |

The camera's angle error (up to 0.38°) and side error largely cancel in the predicted offset, so the prediction is much better than either value suggests.

**D3b proposal, revised [R]:** replace the 0.6° / 15 mm limits with one limit on the camera's predicted offset over the whole depth, 45 mm. On the 29 recorded dockings, 23 true offsets are within 45 mm [D], so the approach tuning planned in 8.3 may not be needed. Retry success is not yet tested.

Data: `~/lolo_tests/dock/d3a.json`, scripts `d3a.py`, `d3a.sh`.


### 8.7 D3b: predicted-offset check (2026-12-08, Claude, own headless Gazebo)

`dock_verified.py` now accepts a docking when the camera's predicted tine offset along a straight insertion is at most **45 mm** (angle guard 2°). This replaces the 0.6° / 15 mm limits in the D2b section. The limit holds only for the 0.88 m pallets. `dock_check.py` tip sign fixed. Offline tests: 89 passed (docking and perception).

Test: the same 10 starts; every accepted docking was followed by a straight 1.15 m insertion and pull-out at 0.05 m/s, driven by a test script (not project code, no abort conditions).

| Result | Value |
|---|---|
| Verified | **10 of 10** (8 on attempt 1, 2 on attempt 2) |
| Pallet movement on insertion and pull-out | **0.0 mm** in all 10 |
| True offset of accepted dockings | at most 45.7 mm (clearance 55 mm) |
| Camera offset vs. truth | at most 5.0 mm |
| Distance to the face after insertion | 0.307 to 0.322 m (bracket gap at least 23 mm) |
| Docking time | 24 to 29 s first attempt; 67 to 76 s with one retry |

Ten runs on one empty pallet; the refusal path did not occur with the new limit (covered by offline tests only). The user's `irb1200` project was running. Data: `~/lolo_tests/dock/d3b.json`, scripts `d3b.py`, `d3b.sh`.

### 8.8 D3c: insertion and pull-out program (2026-12-08, Claude, own headless Gazebo)

`scripts/insert_forks.py` (needs a rebuild of `lolo_docking`; installed by `CMakeLists.txt`). Insert: its own 10-frame, 3-marker reading must pass (forks down, robot stopped, distance 1.40 to 1.55 m, predicted offset within 45 mm, angle within 2°), then straight reverse at 0.05 m/s until `base_footprint` is 0.31 m from the face. Pull-out: `--retract <metres>`, straight forward, no camera. Exit 0 finished, 1 refused or stopped, 2 interrupted. After any stop it does nothing else and prints the retract command.

| Stop condition | Limit |
|---|---|
| heading change (odometry) | 0.3° |
| no progress | less than 2 cm in 3 s (blocked, motion gate, or manual control) |
| odometry silent | 0.5 s |
| camera line check (above 0.9 m from the face) | offset differs from the start by more than 15 mm for 5 frames; markers missing for 1 s |
| time | 90 s (parameter `max_time`) |

| Test | Result |
|---|---|
| Insert and pull out, 9 runs (6 placed with side up to 40 mm and angle up to 1°, 3 after a real docking) | all finished; **pallet moved 0.0 mm** on the way in and out; stopped at 0.304 to 0.305 m from the face (placed) |
| Insertion distance / pull-out distance | 1.155 to 1.168 m / 1.162 to 1.174 m: the pull-out goes 6 to 12 mm farther than the insertion (stopping distance of the drive) |
| Refused to start, robot did not move (4 cases) | misaligned (offset 62 mm), too far (2.19 m), wrong marker (no readings), forks raised (0.03 m) |
| Stopped on purpose during motion (7 cases) | heading change, pallet shifted 40 mm, markers removed, odometry frozen, time limit (5 s), simulated stop, Ctrl+C: all stopped; robot still after 3 s in every case |

Notes:
- Heading test: a second source sent a slow turn on the same topic; it was caught at 0.30°, after 0.78 m of travel. A faster disturbance stops sooner.
- The camera line check works only while the markers are visible, so it does not cover the last 0.6 m; the heading, progress and odometry checks do.
- No contact, fork-tip, pallet-presence or obstacle sensing. A 20 kg model pallet could be pushed without a stall being detected. Not a safety function.
- Offline tests: 101 passed (`test/test_insert_forks.py`). Data: `~/lolo_tests/dock/d3c.json`, `d3c_part1.json`, scripts `d3c.py`, `d3c.sh`. The first test session was cut off after 5 runs and resumed.

### 8.9 D4a: lift and carry out (2026-12-10, Claude, own headless Gazebo, `lift_supervisor:=true`)

No project file was changed. The test used `insert_forks.py`, then the `/lift_supervisor/set_fork_height` action, then `insert_forks.py --retract 1.0`, then lowering. The 30 kg load was a box spawned at run time on the pallet, not a project model.

| Case | Insert | Lift to 0.15 m | Carry out | Lower |
|---|---|---|---|---|
| Marker pallet, 20 kg | 1.155 m, stopped 0.305 m from the face | fork height 0.1493 m, pallet up **50 mm**, level (roll and pitch 0.00 deg), robot moved 0.0 mm | 1.007 m; pallet fixed in the robot frame | back on the floor, z 0, pitch 0 |
| Same pallet + 30 kg box (50 kg) | same | same, 50 mm | same; box height unchanged (0.344 m) | same |

Limits [V for the runs above, otherwise [A]]:
- One run per case, simulation only. Straight carry of about 1.0 m at 0.05 m/s. No turning, braking, slope or rack height.
- Gazebo does not show real tipping, fork flex or load shift; payload stability stays open and no capacity is stated.
- 0.15 m is a simulation choice (pallet underside 0.100 m, tines 0.045 m). The lift range and two-stage conversion are PROVISIONAL.
- `lolo_bringup` does not start the lift supervisor yet (needs D4b).
- Nothing detects a missing pallet or a pallet that did not lift.

### 8.10 D4b: docking manager (2026-12-10, Claude, own headless Gazebo, own overlay build outside the workspace)

**Renamed 2026-12-15:** the action `/pallet_dock_workflow` is now `/dock_pallet`, and its type `PalletDockWorkflow` is now `DockPallet`. Earlier results below were run under the old name. `PalletDockWorkflow` in section 9.1 is the reference repository's own name.

**What was added.** `lolo_interfaces/action/DockPallet.action` (goal `dock_id`; result success, state, message, final fork height, carried distance; feedback state, message, progress). `lolo_docking/scripts/docking_manager.py`: action server `/dock_pallet`. It runs `dock_verified.py`, `insert_forks.py`, the lift action `lift_supervisor/set_fork_height` and `insert_forks.py --retract <inserted distance>` in that order. The steps are separate processes so that their tested stop logic is reused and a cancel is a SIGINT; the manager has no motion code of its own. `dock_database.yaml` got `lift: 0.15` (fork height, simulation value). `docking.launch.py` starts the manager (`manager:=true`). `lolo_bringup` has `lift_supervisor:=true` by default and passes it to `robot_sim.launch.py`. Checks before moving: dock in the database with a marker id and a lift height, height within 0.13 to 0.30 m (ESTIMATED limits), lift action reachable. The first failure ends the workflow, nothing moves afterwards, and the result says where it stopped and how to pull out.

**Results** (offline: 51 docking tests pass, 23 of them new for the manager).

| Case | Result |
|---|---|
| Pick from 0 mm / 0 deg | success in 125 s; fork height 0.1494 m; pallet up 50 mm, level; carried 1.168 m |
| Pick from +100 mm / 5 deg | success in 128 s; same |
| Pick from -100 mm / 0 deg | success in 127 s; same |
| Unknown dock | aborted at VALIDATING, robot moved 0.0 mm |
| No pallet (markers absent) | aborted at DOCKING ("DOCKING NOT VERIFIED"), moved 0.0 mm |
| Second goal while one runs | rejected; first goal unaffected |
| Cancel during DOCKING, INSERTING, CARRYING_OUT | robot stopped each time (0.0 mm in 3 s); forks stayed where they were (down, down, raised at 0.15 m) |
| Lift supervisor frozen | aborted at LIFTING after the 60 s timeout, with the pull-out command in the message |
| Lift supervisor not running | aborted at VALIDATING, nothing moved |

A bug found by this test and fixed: the failure path logged with two severities at one call site, which raised an error, so aborted goals never delivered their result.

**Limits.** Simulation only; 3 full picks, not the 10 planned in 9.5. After a failure the manager does nothing further (no automatic pull-out, no lowering); a person decides. A cancel is reported as CANCELED by the action server, but the `ros2 action send_goal` client leaves on Ctrl+C, so the result was read from the manager log instead. Carry-out is a straight pull-out of the inserted distance (1.17 m); there is no drop-off and no navigation to the dock. The lift limits and height are PROVISIONAL. Not a safety function. Boundary with `lolo_task_manager` is unchanged: the manager does one pick at one dock.

**Run by the user (2026-12-10):** the user ran a pick through `lolo_bringup` in their own simulation and reported that it works (reported in conversation; no log or measurement was supplied, so the numbers above remain mine).

**To use.** Rebuild `lolo_interfaces`, `lolo_docking` and `lolo_bringup`, restart the system, then:
`ros2 action send_goal /dock_pallet lolo_interfaces/action/DockPallet "{dock_id: pallet_8}" --feedback`

### 8.11 Measurement: centre marker alone versus three markers (2026-12-10, Claude, own headless Gazebo, no project file changed)

Question from the user: can one marker in the pallet centre replace the three? Setup: robot stationary at 4 face distances (1.8, 1.46, 1.2, 0.9 m), 5 angles (-2 to +2 deg), 3 side offsets (0, ±20 mm), 30 frames each, 60 cases. The single estimate is the pose of marker id 8 (60 mm square) alone, run through `alignment()`; the three-marker estimate is `aruco_dock_pose`. Truth from Gazebo.

| Face distance | Angle error, three markers | Angle error, centre marker alone | Extra error at the pallet's far end (0.6725 m deeper) |
|---|---|---|---|
| 1.8 m | up to 0.39 deg | **13.4 deg** (flips between two readings) | 156 mm centre alone, 4.5 mm three |
| 1.46 m (dock) | up to 0.42 deg | **2.0 deg: it reads about 0 whatever the true angle** | 23 mm centre alone, 4.8 mm three |
| 1.2 m | up to 0.20 deg | 2.8 deg | 33 mm centre alone, 2.3 mm three |
| 0.9 m | up to 0.08 deg | 2.5 deg | 30 mm centre alone, 0.9 mm three |

- The centre marker gives the **position** of the pallet well: the predicted offset at the pallet face is within 7 mm at every distance.
- It does **not** give the **angle**. A 60 mm marker is about 31 px wide at 1.46 m, too small for its tilt to be read; at 1.8 m the reading flips. The error is the same size as the angle itself, so the tine offset deep in the pallet is wrong by up to 33 mm of the 55 mm clearance, before any other error.
- Simulation without camera noise, so a real camera would be worse. One run per case.

[R] Conclusion: do not use the centre marker alone with the current 60 mm size and the straight-reverse insertion. Options, not yet tried: (a) keep three markers, or two outer markers 0.77 m apart (the angle comes from the line between them); (b) a much larger centre marker (needs a new model and a new measurement); (c) was proposed as: read the angle from the change of the marker position over a short straight reverse; **withdrawn 2026-12-11**: a straight reverse moves the robot along its own heading, so the marker's sideways offset in the robot frame does not change with the pallet's angle. One point cannot show the direction of the pallet face, so this cannot work with a single marker. Nothing was changed.

**Larger centre marker (user's choice, measured 2026-12-10, same 60 cases, scratch pallet models outside the project, `marker_size` set to match).** A single centre marker still does not give the angle.

| Marker | Angle error at 1.8 / 1.46 / 1.2 / 0.9 m (worst of the cases that were detected) | Extra error at the far end of the pallet (1.46 m) | Detection |
|---|---|---|---|
| 0.06 m (current) | 13.4 / 2.0 / 2.8 / 2.5 deg | 23 mm | all cases |
| 0.09 m | 3.0 / 4.6 / 2.4 / 1.1 deg | 54 mm | all cases |
| 0.12 m (largest that fits the 0.1595 x 0.144 m centre column) | 2.0 / 2.0 / 2.1 / 1.3 deg | 24 mm | **16 of 60 cases gave no reading** (all the 0 deg cases at 1.8 and 1.46 m, among others); cause not investigated |
| three markers (for comparison) | 0.4 / 0.4 / 0.2 / 0.1 deg | 5 mm | all cases |

The errors are steady, not noise (standard deviation 0.03 deg), so averaging more frames does not remove them. [A] A small tilt of a flat marker changes its image by a fraction of a pixel, so the angle cannot be read from one marker however large it is made within this pallet face; the three-marker line is 0.77 m wide, which is why it works. The position from the centre marker stays good (offset at the pallet face within 7 mm). [R] Use two or three markers (option c, movement-based angle, was withdrawn: see above). Simulation without camera noise; one run per case.

**Option 2: two outer markers only, no centre marker (measured 2026-12-10, same 60 cases, scratch pallet model without the centre markers, current 60 mm markers, `aruco_dock_pose` with 2 markers; no project file changed).**

| Face distance | Angle error | Extra error at the far end of the pallet | Offset at the face (median of 10) |
|---|---|---|---|
| 1.8 m | up to 1.97 deg | 23 mm | 4.5 mm |
| 1.46 m (dock) | up to 0.82 deg | 9.6 mm | 2.6 mm |
| 1.2 m | up to 0.41 deg | 4.8 mm | 7.4 mm |
| 0.9 m | up to 0.25 deg | 3.0 mm | 3.1 mm |

All 60 cases gave a reading. At the dock distance the angle error is about twice that of three markers (0.82 against 0.42 deg) but the error at the far end stays under 10 mm of the 55 mm clearance. Beyond about 1.6 m it grows (the markers are 31 px wide), so a check should be made at the docking distance only, as `dock_verified.py` does. The perception node already accepts two markers (`min_dock_markers: 2`, joint fit of both); the docking programs still require three (`MARKERS_REQUIRED = 3`). Simulation without camera noise; one run per case; [R] feasible, needs approval to change the code and the models.



### 8.12 Two outer markers implemented, live test (2026-12-11, Claude, own headless Gazebo; **result: docking is worse than with three markers**)

Changed with approval: `MARKERS_REQUIRED` 3 to 2 (`dock_verified.py`, used by `insert_forks.py`), pallet generator without the centre marker and the 9 pallet models regenerated, comments, perception test (a marker stuck on in the wrong place is no longer rejected: 10 px along the face moves the position 40 mm, 10 px up the face turns the yaw 0.66 deg; see `test_marker_geometry.py`). Offline: 52 docking and 73 perception tests pass. Backups: `~/lolo_backups/two_markers`.

| Live test (two markers) | Result |
|---|---|
| Insertion and pull-out from set poses (5 cases) | all finished, pallet moved 0.0 mm |
| Insertion refused when misaligned, too far, wrong marker, forks raised | all refused, robot did not move |
| Stops: heading change, pallet shifted 40 mm, markers lost | all stopped; the other four stop cases did not run (fault in my test script) |
| Full pick (`/dock_pallet`) from 0 mm, +100 mm / 5 deg, -100 mm | **1 of 3**; the other two ended at DOCKING, "not verified" |
| Docking then insertion, 3 starts | **1 of 3** docked and verified |
| Docking alone, 5 starts (diagnostic) | 4 of 5 verified on the first attempt; one start missed all 3 attempts (final true angle -3.9 deg) |
| Failure and cancel cases of the manager (unknown dock, no pallet, second goal, 3 cancels, lift hang, lift absent) | same results as with three markers |

With three markers the same picks, docking trials and 10 verified dockings (D3b) all passed. The readings at the end of docking swung between -5 and +2.6 deg between attempts, while the stationary two-marker measurement (8.11) gave at most 0.82 deg at 1.46 m. [A] The cause is the long approach: the docking server steers from the pose it sees while moving from 2.7 m, where the 60 mm outer markers are about 20 px wide and the two-marker angle is poor (up to 2 deg already at 1.8 m); not proven. **Conclusion: two outer markers at 60 mm are not good enough for the docking approach in this setup.** Options: go back to three markers (tested), larger outer markers (the outer blocks are 0.11 m wide, so about 0.09 m at most), or measure the approach first. 
**Decision 2026-12-11: the user chose to go back to three markers.** The code, the pallet generator, the 9 pallet models, `aruco.yaml` and the perception test were restored to their state before the change (files identical to the backup; offline tests: 51 docking, 73 perception pass). The two-marker results stay here as the record. The pallets keep the centre marker (ids n, n+10, n+20) and `MARKERS_REQUIRED` is 3.

## 9. Pick workflow design: dock → insert → lift → exit (built as D4b)

> Status 2026-12-15: built and tested in simulation as D4b (8.10); navigation to the staging pose in 10.15 and 10.16. The text below is the original design.

User request (2026-12-08): follow the workflow of [`forklift_docking`](https://github.com/ROS2-AMR-Manipulation-Course/autonomous-mini-forklift/tree/main/src/forklift_docking), commit `82d219f9b8`, Apache-2.0. Code read, not run.

### 9.1 What the reference does [V: code]

The folder has no `docking_manager.py`. `launch/docking_manager.launch.py` starts the C++ node `pallet_dock_workflow_node`; `scripts/pallet_dock_node.py` is an older version that no launch file uses.

`PalletDockWorkflow` action (goal `dock_id`; feedback state, message, progress): set the marker from the dock database → `DockRobot` → wait 2 s → `SetLiftHeight` (per-dock `lift:` value) → `UndockRobot`. One workflow at a time; cancel is passed down to the running action.

### 9.2 What LOLO keeps and changes

| Topic | Reference | LOLO proposal [R] |
|---|---|---|
| Structure: one node, one action, states, per-goal database read | yes | **keep**, as `lolo_docking/scripts/docking_manager.py` |
| Marker per dock set on `aruco_node` at run time | warns and continues if it fails | keep, but **fail** (otherwise it can dock to another pallet); `aruco_node` already reads the parameter live [V] |
| Docking | one `DockRobot` | `DockRobot` plus camera check and retry (`dock_verified.py`, D3b rule) |
| Fork insertion | part of `DockRobot` | **separate straight drive** (8.4): no steering inside the pallet |
| Lift | `set_height` action | `/lift_supervisor/set_fork_height` (`lolo_interfaces/SetLiftHeight`) [V] |
| Exit | `UndockRobot`, result ignored | straight pull-out of the inserted distance; **failure is reported** |
| Cancel | not checked during the 2 s wait | checked in every state; robot and lift stop and hold |
| Legacy `/pallet_dock_workflow` topic | yes | leave out |
| Charging maneuver | yes | leave out (not in scope) |

### 9.3 States

```mermaid
stateDiagram-v2
  [*] --> PREPARE : goal dock_id
  PREPARE --> DOCKING : marker set, forks down
  DOCKING --> VERIFY
  VERIFY --> DOCKING : miss, up to 3 attempts
  VERIFY --> INSERTING : predicted offset OK
  INSERTING --> LIFTING : stop point reached
  LIFTING --> EXITING : height reached
  EXITING --> DONE
  PREPARE --> FAILED
  VERIFY --> FAILED : 3 misses
  DOCKING --> FAILED
  INSERTING --> FAILED : abort condition, stays in place
  LIFTING --> FAILED : holds height
  EXITING --> FAILED
  DONE --> [*]
  FAILED --> [*]
```

| State | Done by | Failure code |
|---|---|---|
| PREPARE | database, `aruco_node` parameter, lift joints at 0 | `PREPARE_FAILED` |
| DOCKING, VERIFY | `docking_server`, camera check | `DOCK_FAILED`, `NOT_ALIGNED` |
| INSERTING | straight reverse 1.15 m (8.4) | `INSERT_FAILED` |
| LIFTING | lift supervisor, fork height **0.15 m** (cross boards at 0.100 m, so the pallet rises about 0.05 m) [D][R] | `LIFT_FAILED` |
| EXITING | straight forward by the inserted distance (tips need 0.95 m to clear) | `EXIT_FAILED` |
| any | cancel request | `CANCELED` |

There is no automatic recovery with forks inside a pallet: a person decides.

### 9.4 Interfaces and files [R]

| Item | Content |
|---|---|
| `lolo_interfaces/action/DockPallet.action` (new) | goal `dock_id`; result `success`, `error_code`, `message`; feedback `state`, `message`, `progress` |
| `dock_database.yaml` | add `lift: 0.15` per dock (read by the manager only, as in the reference) |
| `lolo_docking/scripts/docking_manager.py` (new) | action server; uses the check and straight-drive code |
| `lolo_bringup` | start `lift_supervisor` (`robot_sim` already has the argument) and the manager |

**Boundary to confirm:** `CLAUDE.md` gives pickup and drop-off workflows to `lolo_task_manager`. Proposal: `docking_manager` performs one pallet action at one dock; `lolo_task_manager` later decides which, when, navigation between docks, queue and recovery.

### 9.5 Build order (each needs approval)

| Stage | Content | Pass when |
|---|---|---|
| D3b | predicted-offset check, `dock_check.py` sign fix | accepted dockings never touch |
| D3c | straight insertion and pull-out | abort conditions shown to work |
| D4a | lift and carry out, empty then 50 kg model pallet | pallet leaves the floor level and stays on the forks |
| D4b | `docking_manager.py`, action, bringup | 10 full runs |
| later | drop-off (the carried pallet hides the markers, so it needs its own design), staging by Nav2, rack heights | |

Open: payload stability and capacity are unresolved; the model masses are estimates. No rear obstacle, contact or pallet-presence sensing. Not a safety function.

## 10. Drop-off design: dock with the pallet → lower → leave → check (built as D6)

Written 2026-12-11 by Claude as a design. Built and tested in simulation 2026-12-14, see 10.13. Tags: [V] verified in this project, [D] derived, [R] recommended, [A] assumption, TBD unknown.

### 10.1 What is different from the pick

| | Pick (done) | Drop-off |
|---|---|---|
| What the robot aligns to | the pallet's three markers; the forks must fit its openings | a place on the floor; nothing to fit into, but the pallet must end up where it is wanted |
| Reference for that place | the pallet itself | **TBD: a slot reference is needed** (10.2) |
| Robot state | empty, forks down | carrying a pallet, forks raised (0.15 m in the tests) |
| Camera | looks at the pallet | looks past the carried pallet, from 0.15 m higher [V: the camera rises with the forks, 09_PERCEPTION.md] |
| Ending | lift, pull out loaded | lower, pull out empty, **confirm** the pallet stayed where it was put |
| Sensing of the load | n/a | none: no load, contact or presence sensing [V: 8.8, 8.9] |

### 10.2 How the robot finds the slot [R]

| Option | For | Against |
|---|---|---|
| **A. A marker board at the slot**: the same three-marker layout as a pallet face (ids 9, 19, 29), on a wall, post or rack upright behind the slot, at about 0.38 m height | reuses the tested perception, docking server and `dock_verified.py` unchanged in kind; angle read from the 0.77 m line (8.11); one board per slot | a physical board per slot; needs a fixed object behind the slot |
| B. Markers on the floor | no board | seen from 0.38 m up at a shallow angle, hidden by the carried pallet for the last 1.3 m [A]; poor angle |
| C. Read the pallet that is already there (stacking) | no extra hardware | only for stacking, not for floor slots |
| D. Navigation pose only (Nav2) | nothing new | centimetres, not millimetres; no check |

Recommendation: **A**. [A] The board must be at the camera's height with the forks at carrying height (about 0.38 m at 0.15 m lift); that is to be measured, not assumed.

### 10.3 Geometry [D]

- Carried pallet: front face 0.305 m behind `base_footprint`, rear end 1.505 m behind it (1.2 m long) [V: 8.8].
- Board distance for a free gap of 0.08 m: **1.585 m** from the base. The docking accuracy along the approach was within about 10 mm (1.458 to 1.477 m for a 1.46 m target [V: three-marker runs]), so the gap leaves a margin; there is no rear obstacle sensing.
- Lowering: the tines sit 0.055 m below the pallet underside when the forks are fully down (0.045 against 0.100 m), so they leave without touching.
- Exit: the tines are 0.96 m inside the pallet; pull out 1.15 m (as the pick inserted 1.15 to 1.18 m).
- Permitted error of the placed pallet: **TBD**, proposed 20 mm sideways and 1 deg [A], to be set by what the slot needs.

### 10.4 Sequence and states [R]

| State | Action | Program | Stops the workflow when |
|---|---|---|---|
| VALIDATING | slot in the dock database with marker id and release height; lift action reachable | `docking_manager` | missing entry, lift absent |
| DOCKING | `DockRobot` to the board, 1.585 m, then the camera check with the slot tolerances, retry by driving forward | `dock_verified.py`, generalised (dock distance, limits, type) | not verified after 3 attempts |
| LOWERING | `lift_supervisor/set_fork_height` to 0.045 m | lift supervisor | lift fault or timeout |
| EXITING | straight forward 1.15 m, empty | `insert_forks.py --retract` | any stop condition of that program |
| CHECKING | read the dropped pallet's markers from the exit position: report its position and angle against the slot | new, small | pallet not seen, or outside the tolerance (reported, not corrected) |
| DONE | | | |

As for the pick: the first failure ends the workflow, nothing moves afterwards, the result says where it stopped and what to do. Cancel stops the running step. After a failure with the forks still under the pallet, a person decides.

### 10.5 Interfaces and files [R]

| File | Change |
|---|---|
| `lolo_interfaces/action/DockPallet.action` | goal gets `string operation` (empty or `pick` = today's behaviour, `drop`); result gets `placement_error_mm`, `placement_angle_deg`. Alternative: a second action `PalletDropWorkflow` (cleaner for a client, one more interface). Recommendation: one action. |
| `lolo_docking/config/dock_database.yaml` | slot entry `type: pallet_drop`, `id: "9"`, `lift: 0.045` |
| `lolo_docking/config/docking_server.yaml` | second dock plugin `pallet_drop`, `external_detection_translation_x: -1.585` |
| `lolo_docking/scripts/dock_verified.py` | dock distance and limits as parameters (today constants for the pick) |
| `lolo_docking/scripts/docking_manager.py` | operation `drop` with the states above |
| `lolo_gazebo` | model `slot_board_9` (static, three markers, 0.38 m high) and an include in the dev world |
| tests, `docs/09`, `docs/10` | as for each stage |

Boundary unchanged: the manager does one drop at one slot; `lolo_task_manager` decides which slot and when [R, not yet confirmed].

### 10.6 Build order (each stage needs its own approval)

| Stage | Content | Passes when |
|---|---|---|
| D6a | **Measurement only, no project change** (scratch board model outside the project): carry the picked pallet (20 kg and 50 kg) and look at the board: detection range, angle and position accuracy, what the carried pallet hides; also whether the pallet stays on the forks through the docking approach with steering | board seen from the start of the approach; angle within 0.5 deg at the slot distance; pallet does not move on the forks |
| D6b | Board model, world include, dock database entry, second dock plugin; dock with a load | verified docking at 1.585 m with a load, 10 of 10 |
| D6c | Lowering, exit and the check, as programs | pallet moves 0 mm on lowering and exit; check reports its error |
| D6d | `drop` in the manager and the action; round trip pick then drop, 10 times | 10 of 10, placement error inside the tolerance |

### 10.7 Risks and limits

- No rear obstacle sensing: a pallet end can hit the board or something behind the slot; the 0.08 m gap and the 1.585 m stop are the only protection. Not a safety function.
- No load or contact sensing: the manager cannot know that the pallet is on the forks. The CHECKING state shows only that a pallet stands at the slot afterwards.
- Payload stability is open: the pallet was carried only straight for 1 m (8.9). The docking approach steers with the load; D6a measures it in Gazebo only. No capacity is stated.
- Simulation only; friction (0.6), masses (20 and 50 kg) and the pallet are estimates, not a standard pallet.
- If the slot board is not at the camera's height, or the carried pallet hides it, option A fails: D6a decides before any code is written.

### 10.8 Open questions for the user

1. What are the real drop targets: floor slots, rack levels, a conveyor or a truck dock? This design covers floor slots only.
2. Can a three-marker board be fixed behind each slot at about 0.38 m height?
3. How accurate must the placed pallet be (sideways, angle)? The 20 mm and 1 deg are placeholders.
4. One action with an `operation` field, or a second action?

### 10.9 D6a result: carrying a pallet and docking to a slot board (2026-12-12, Claude, own headless Gazebo, scratch board and scratch docking config outside the project; no project file changed)

Setup: pick pallet 8 as in 8.9 (insert, lift to 0.15 m, pull out 1.16 m), spawn a three-marker board (ids 9, 19, 29; markers 0.38 m high) 80 mm behind the original slot, point `aruco_node` at id 9 and run `DockRobot` to a second dock plugin with `external_detection_translation_x: -1.585` (10.3). Start 2.75 m from the board, as the pick starts 2.7 m from the pallet.

| Case | Board seen | Docking | End position (truth) | Pallet on the forks | Pallet against the slot |
|---|---|---|---|---|---|
| Empty pallet 20 kg, run 1 | all 3 markers in all 58 frames; camera angle error 0.0 deg, side error 1.6 mm at the start | success, 36 s | 1.597 m (target 1.585), side 0.8 mm, angle -0.89 deg | moved 0.0 mm | dx -13.7, dy -13.3 mm, -0.89 deg; gap to board 94 mm |
| Empty pallet 20 kg, run 2 | same | success, 41 s | 1.611 m, side 4.0 mm, angle +0.63 deg | moved 0.0 mm | dx -25.8, dy +14.0 mm, +0.63 deg; gap 106 mm |
| 50 kg: 20 kg pallet + flat 30 kg plate (0.8 x 0.8 x 0.05 m) | same, 58 of 58 frames | success, 38 s | 1.597 m, side 2.0 mm, angle +0.05 deg | moved 0.0 mm; plate stayed on | dx -11.5, dy +2.8 mm, +0.05 deg; gap 91.5 mm |
| 50 kg: 20 kg pallet + 30 kg box 0.3 m high | **board not seen**: the box fills the camera view (picture `snap_50.png`) | refused at once (error 904, no detection), robot did not move | - | - | - |

Height of a load on the carried pallet (box 0.6 x 0.6 m, 30 kg, from camera pictures at the start position): **0.10 m and 0.15 m: the three board markers are visible just above the load; 0.20 m and 0.30 m: hidden.** [D] The camera is 0.384 m high at 0.15 m lift and the pallet deck is 0.194 m high, so the markers (0.35 to 0.41 m) are hidden by any load taller than about 0.16 m above the pallet. Raising the board does not help a taller load, since the camera looks along the load.

**What this means.** The board works for an empty or flat-loaded pallet: the camera reads it to 1.6 mm and 0.0 deg, docking with a load is as accurate as the pick (a few mm, under 1 deg), and the pallet does not slip through the steering approach. It does **not** work for a pallet carrying a normal load (taller than about 0.16 m), which is the usual drop-off. Option A of 10.2 therefore needs another view for loaded pallets; the options are in section 10.10. The first stop distance was 12 to 26 mm beyond the target (gap 91 to 106 mm instead of 80), so a gap of at least 0.08 m is needed.

Test faults found and not used: my script kept the last marker ids when the camera saw no marker, so its "ids" and "frames_all3" for the box cases are stale and were discarded; the box-height result above comes from the camera pictures only. Simulation only; one or two runs per case.

### 10.10 Options for a loaded pallet (user answers 2026-12-12: real loads are taller than 16 cm; a camera higher on the mast is not possible)

Facts used [V: 02_SENSORS.md, 06_LOCALIZATION.md]: the navigation lidar is a single-line 2D lidar at the mast top, z 1.76 m (ESTIMATED), above a carried load of up to about 1.7 m; the two protection lidars are at the front, facing away from the forks; the odometry error in pivot turns was 383 mm and 21 deg (cause not isolated); no localisation accuracy against Gazebo truth has been measured yet.

| Option | Idea | Status |
|---|---|---|
| ~~1. Higher camera on the mast~~ | | **ruled out by the user** |
| 2. Camera on the fork tines, in the pallet openings | looks along the opening, at a low board | needs new hardware; narrow view; untested |
| 3. Localisation by the navigation lidar and the map | the slot is a pose in the map; the lidar sees over the load | [R] **measure first**: accuracy while carrying is unknown; centimetres expected, not millimetres [A] |
| 4. Lidar-visible target at the slot | two posts or a plate at lidar height behind the slot, fitted to the scan for a millimetre-level pose | [R] if 3 is not accurate enough; needs a Gazebo test of the fit and a fixture at each slot |
| 5. Camera looking down at floor tags near the slot | in-plane rotation of a floor tag gives the angle well; not blocked by a load | needs a down-looking camera (new hardware, mounting TBD) |
| 6. Fork-camera board, only for empty or low loads (below about 0.16 m) | proven in 10.9 | keep as the precise method where it applies |

Recommendation: **3 first, 6 where it applies, 4 if 3 is too coarse.** The permitted placement error is still TBD; it decides whether 3 is enough.

### 10.11 D6a2: placing a loaded pallet by map pose, no marker (2026-12-12, Claude, own headless Gazebo, scratch dock config outside the project; no project file changed)

Tolerance given by the user: x and y within 0.15 m, angle within 2 deg. Method: pick pallet 8, carry it out, add the load on the carried pallet, then `DockRobot` to a map-pose dock (`use_external_detection_pose: false`, dock pose from the database, AMCL localisation from `lolo_localization`). Three loads (none, flat 30 kg plate, 30 kg box 1.2 m tall), three runs each, compared with Gazebo truth. AMCL was given the true start pose before each run.

| Result (9 runs) | Worst case |
|---|---|
| Docking succeeded | 9 of 9, 35 to 45 s |
| Pallet against the slot | **9 of 9 inside the tolerance**: x up to 95 mm, y up to 84 mm, angle up to 1.11 deg |
| AMCL error against truth | before the pick at most 7 mm; after the pick and carry-out up to 47 mm in x, 65 mm in y, 0.54 deg; at the end up to 70 mm in x, 73 mm in y, 1.0 deg |
| Pallet on the forks | moved 0.0 mm in every run; the tall load stayed on (z 0.794 m) |

The robot stops where AMCL believes it is at the target, so the placement error follows the AMCL error, which grew by about 50 mm during the pick and carry-out. The margin to the tolerance is 55 to 65 mm. Limits: simulation, one map, true start pose given, the simulated lidar has 1 cm Gaussian noise (`sim_sensors.yaml`), the load did not hide the mast-top lidar (1.76 m). Not a safety function. [R] Localisation alone meets the stated tolerance in simulation; the marker board stays for empty or low-load pallets where a tighter fit is wanted.

### 10.12 Margin check: wrong start pose (2026-12-12, Claude, own headless Gazebo, scratch config; no project file changed)

Same test as 10.11 with the 1.2 m tall 30 kg load, but AMCL was given a wrong start pose with a wide covariance (0.25 m), 3 runs each. The simulated lidar noise (1 cm) was on in all runs.

| Wrong start pose | AMCL error before the pick | AMCL error at the end | Pallet against the slot (x, y mm; deg) | Inside 150 mm and 2 deg |
|---|---|---|---|---|
| 0.10 m, 0.10 m, 3 deg | about 100 mm, 1.1 to 1.4 deg | up to 33 mm in x, 129 mm in y | (-35, 128; 0.93), (-64, **158**; 1.65), (-101, 48; 0.68) | 2 of 3 |
| 0.25 m, 0.20 m, 8 deg | about 230 / 180 mm, 4 to 5 deg | up to 54 mm in x, 109 mm in y | (-43, -22; -0.49), (-5, **156**; 1.40), (-49, 8; -0.22) | 2 of 3 |

All 6 docked and the pallet did not move on the forks. **2 of 6 ended 6 to 8 mm outside the 150 mm limit in y**, because AMCL had not yet removed its error (about -110 to -130 mm in y) when the carry started. [D] So localisation alone meets the tolerance only when the start pose is good; a wrong start pose can use up the whole margin. [R] Add a gate before the drop: do not start the final approach unless the AMCL covariance is small, or confirm with the fork-camera board when the load is low; a person decides after a failure. Simulation, 3 runs per start pose.

### 10.13 D6b to D6d: the drop-off workflow (2026-12-14, built with the user's approval)

The same action, `/dock_pallet`, now does the drop when the dock database entry says `operation: drop`. No interface change.

| Step | Program | On failure |
|---|---|---|
| GATE | `localisation_gate.py` (AMCL covariance) | nothing moves |
| DOCKING | `DockRobot` to the map pose, plugin `map_drop` (no marker) | pallet stays raised; check before moving |
| LOWERING | lift supervisor to `lift:` (0.045 m, forks down) | do not drive away |
| EXITING | `insert_forks.py --retract 1.15` | pallet is down; forks may be under it |
| CHECKING | `check_placement.py`: pallet markers + TF against `slot:` | pallet is down, robot clear |

Files (all in `lolo_docking`): the two new scripts, `docking_manager.py`, `config/dock_database.yaml` (`drop_slot_1`, simulation values), `config/docking_server.yaml` (`map_drop`), `CMakeLists.txt`, `test/test_drop.py`. `docking.launch.py` must be started with `drive:=true`; with the default `false` the drop fails with error 905 and the robot does not move.

```bash
colcon build --packages-select lolo_docking && source install/setup.bash
ros2 launch lolo_docking docking.launch.py drive:=true      # plus sim, localization, aruco, teleop mux (see 11_BRINGUP.md)
ros2 action send_goal /dock_pallet lolo_interfaces/action/DockPallet "{dock_id: pallet_8}" --feedback
ros2 action send_goal /dock_pallet lolo_interfaces/action/DockPallet "{dock_id: drop_slot_1}" --feedback
```

**Gate: it only catches a lost localisation.** Measured AMCL standard deviation was about 50 mm / 2.3 deg before the pick and up to 100 mm / 3.5 deg after the carry, the same for a correct start pose and one 0.25 m wrong. A tight limit would refuse every drop. Limits are therefore 0.15 m and 6 deg (ESTIMATED). The wrong-start risk of 10.12 is **not** removed by this gate.

**Tests.** 71 offline tests pass (20 new). Simulation, own headless Gazebo, correct start pose:

| Pick then drop round trips (6: no load, flat 30 kg, 1.2 m tall 30 kg, 2 each) | Result |
|---|---|
| Succeeded | 6 of 6; pick 124 to 182 s, drop 78 to 87 s; forks down at 0.046 m |
| Truth, pallet against the slot | all inside 0.15 m / 2 deg: worst x 64 mm, **y 139 mm**, angle 1.69 deg |
| Placement check against truth | differs by up to 44 mm in x, 97 mm in y, 0.8 deg |

| Failure case | Result |
|---|---|
| Gate: limit 1 mm; no `amcl_pose` | refused |
| Cancel during the approach | robot stopped, pallet stayed raised |
| Drop with nothing on the forks | ran through, CHECKING failed: NO PALLET SEEN |
| Unknown dock id | refused |

**What this does not show.** [D] The margin is small (139 mm of 150 mm in the worst run). `PLACED` from the check is not proof: it takes the robot pose from AMCL, so it can be off by about 100 mm and accept a pallet that is outside the tolerance. 6 runs, one slot, one map. Not run live: cancel during lowering, exit or check; lift hung during a drop; 10-round batch. [R] To widen the margin: correct the AMCL pose from the pallet marker at the pick, or add a marker or lidar target at the slot. Not a safety function.

### 10.14 Localisation correction at the pick (2026-12-14, built with the user's approval)

`scripts/correct_pose.py`, new step CORRECTING between DOCKING and INSERTING. For a dock with `reference: [x, y, yaw]` (surveyed pallet centre in the map) it computes the robot's map pose from the pallet markers and sends it on `/initialpose`. A shift above 0.40 m or 10 deg is not applied; a failed correction only warns and the pick goes on. Manager parameter `correct_pose` (default true). `pallet_8` has `reference:`.

**Assumption:** the pallet really stands at `reference`. A pallet 5 cm off makes the localisation 5 cm wrong. Use it only where the object's position is fixed or surveyed; remove the key otherwise.

Pick then drop round trips in simulation, 6 per row (loads: none and 1.2 m tall 30 kg), pallet against the slot from Gazebo truth:

| Condition | Succeeded, inside 0.15 m / 2 deg | Worst x / y / angle | Mean of the y error |
|---|---|---|---|
| Correction on, correct start pose | 6 of 6 | 76 mm / 77 mm / 1.77 deg | 31 mm |
| Correction on, start 0.25 m, 0.20 m, 8 deg wrong | 6 of 6 | 68 mm / 59 mm / 1.04 deg | 28 mm |
| Correction off, same wrong start | 6 of 6 | 103 mm / 129 mm / 1.73 deg | 81 mm |
| Correction off, correct start (10.13; also a flat load) | 6 of 6 | 64 mm / 139 mm / 1.69 deg | 89 mm |

[D] The correction cuts the worst y error to about half. It does not improve the angle: one run was 1.77 deg of the 2 deg allowed. Limits: the pallet stood exactly at `reference` (the simulation resets it), one slot, one map, pick and drop at the same place, a short carry. A longer carry will build up more error. 74 offline tests pass. Not a safety function.

### 10.15 D5: navigate to the staging pose, then pick (2026-12-14, built with the user's approval)

**Stage 1 measurement** (Nav2 as configured, empty robot, 12 trials: 6 starts, 2 each; goal = staging pose map (16.44, 5.75, 180 deg), 4 min limit, then `dock_verified.py`):

| Result | Value |
|---|---|
| Reached the staging pose and docked (verified) | 7 of 12 (one needed a second attempt) |
| Failed | 2 "no path" (west of the pallet, facing away, next to a rack); 3 over the time limit, after 38 to 40 m of looping |
| Successful runs | 66 to 197 s, up to 27 m of driving |
| Arrival error | up to 171 mm, 152 mm, 10 deg; docking still ended within 21 mm, 3 mm, 0.8 deg |
| Robot body to pallet | at least 0.07 m; the pallet never moved |

[D] Docking absorbs Nav2's arrival error; the weak part is the forward-only planner (`DUBIN`), which must loop to arrive facing away from the pallet. Stage 2 (a planner that may reverse) is proposed, not approved; there is no rear sensing.

**Changed 2026-12-24 (not run):** the goal field `navigate_to_staging` was removed, every pick and drop navigates first, and `navigate_timeout` is 0 (no limit). The text below describes the earlier version. **Built.** `DockPallet` goal field `navigate_to_staging` (default false). `docking_manager.py` step NAVIGATING: `NavigateToPose` to the staging pose (dock `pose` shifted by `staging_x_offset` -1.25, heading reversed), limit `navigate_timeout` 300 s. Docking starts only after Nav2 has succeeded. Refused for a drop (Nav2 does not know the carried pallet) and when the node believes a pallet is on the forks (known only from its own picks and drops; a restart forgets it). Needs Nav2 running.

```bash
colcon build --packages-select lolo_interfaces lolo_docking && source install/setup.bash
ros2 action send_goal /dock_pallet lolo_interfaces/action/DockPallet "{dock_id: pallet_8}" --feedback
```

**Tests** (78 offline tests pass; simulation, full bringup, one run each):

| Case | Result |
|---|---|
| Pick from north-east (8, 4) | DONE in 199 s |
| Pick from west facing the pallet (4.5, -1) | DONE in 370 s |
| Drop with the flag | refused, nothing moved |
| Second navigated pick while carrying | refused |
| Cancel while navigating | robot stopped, docking not started |
| Start with no path | failed, docking not started |

The user also reported that the two-command form (Nav2 goal, then pick) works (2026-12-14). Not run: the time limit expiring, Nav2 absent. The saved map has no pallets. Not a safety function.

### 10.16 D5 stage 2: navigation that may reverse (2026-12-14, approved by the user)

Same 12 trials as 10.15 stage 1, with the reversing settings of [08_NAVIGATION.md](08_NAVIGATION.md), now behind `allow_reversing:=true` (default false).

| Same 12 starts | Forward only | Reversing allowed |
|---|---|---|
| Reached the staging pose and docked | 7 | 11 |
| Navigation time, successful runs | 66 to 197 s | 21 to 80 s |
| Distance driven | up to 27 m | 2.0 to 10.6 m, up to 2.0 m of it backwards |
| Robot body to pallet, minimum | 0.07 m | 1.34 m |
| Start facing away next to a rack | 0 of 2 | 2 of 2 |

Docking ended within 23 mm, 3 mm, 1.2 deg of its target; two runs needed a second attempt. The failure (west, facing the pallet) reached the staging point but stayed 16 deg off in heading and aborted after 239 s.

Live check through `bringup.launch.py`: settings correct with the switch off and on; one navigated pick from the start facing away: DONE (navigation 14 s), but **docking passed only on the third and last attempt**, so the margin after a reversed arrival needs more runs. No rear sensing: simulation only. Not a safety function.

### 10.17 Navigation to the staging pose for a drop (2026-12-15, edited with the user's approval; run once by the user 2026-12-16)

**Run by the user (2026-12-16, pasted output):** `drop_slot_1` with `navigate_to_staging: true` ran VALIDATING, NAVIGATING (staging x 17.59, y 5.75, 180 deg), GATE, DOCKING, LOWERING, EXITING, CHECKING to `success: true`. Placement against the slot: -91 mm, -89 mm, -1.51 deg (limits 150 mm per axis, 2.0 deg), so the angle margin is the smaller one. One run; the footprint topics and the clearance while carrying were not reported.

`navigate_to_staging: true` is now accepted for a drop dock. Order: VALIDATING → **NAVIGATING** → GATE → DOCKING → LOWERING → EXITING → CHECKING. Without the flag the drop is unchanged.

| Item | Behaviour |
|---|---|
| Footprint | Before navigating, the manager publishes a loaded footprint to `local_costmap/footprint` and `global_costmap/footprint`: x -1.56..1.16, y ±0.51 [D] (pallet end 1.505 m behind `base_footprint` + 0.05 m) |
| Confirmation | Both `published_footprint` topics must show the new length within 5 s; otherwise nothing moves |
| Restore | The empty footprint (rear -1.31) is sent after the robot has driven out. After a failure while carrying, the loaded one stays |
| Parameters | `footprint_front`, `footprint_rear`, `footprint_half_width` (must match `nav2_params.yaml`), `footprint_rear_loaded` |
| Staging pose | dock `pose` shifted by `staging_x_offset` -1.25, heading reversed (as for the pick) |

```bash
ros2 action send_goal /dock_pallet lolo_interfaces/action/DockPallet "{dock_id: drop_slot_2}" --feedback
```

**Limits.** Navigation with a carried pallet has not been tested. Reversing has no rear sensing. `drop_rack_B4W` is new and untested; with the loaded footprint the computed gap to the rack face at its staging pose is about 0.05 m [D]. A restart of the docking manager alone does not restore the Nav2 footprint: restart the launch. A manual Nav2 goal sent while carrying does not get the loaded footprint unless it was already set. Simulation only; not a safety function.

## 11. Charging station at home (2026-12-15, approved by the user; simulation only)

A docking target with a simulated charging signal (11.1): no battery model or automatic return. Not part of a safety function.

| Item | Value (all SIMULATION choices) |
|---|---|
| Model | `charging_station_aruco_9`: post 0.1 x 0.9 x 1.2 m plus cap, three markers at pallet-marker height (ids 9, 19, 29; **since 2026-12-17: 9, 39, 69**, section 12) |
| Position | marker face at world (-11.21, -6.75), 1.46 m behind home; in `lolo_warehouse` and `lolo_warehouse_dev` |
| Docked pose | home, map (0, 0, 0 deg); fork tips 0.196 m short of the face [D] |
| Staging pose | map (1.25, 0, 0 deg) |
| Dock entry | `charging_station`, type `charging_dock`, no `lift:` (so `/dock_pallet` refuses it) |

```bash
python3 src/lolo_gazebo/tools/generate_warehouse.py
python3 src/lolo_gazebo/tools/generate_marker_pallets.py     # with the workspace sourced
colcon build --packages-select lolo_gazebo lolo_docking
# with the launch running, after driving to the staging pose:
ros2 param set /aruco_node target_marker_id 9
ros2 run lolo_docking dock_verified.py --dock charging_station --marker 9 --dock-type charging_dock --ros-args -p use_sim_time:=true
ros2 param set /aruco_node target_marker_id 8                # back to the pallet
```

> **Since 2026-12-17 the two `ros2 param set` lines above are only needed when `dock_verified.py` is run by hand.** `/dock_pallet` and `/charge_dock` now set the ArUco `target_marker_id` themselves (section 12.3).

Open: real charging contact position (TBD); the saved map does not contain the station; no rear obstacle sensing.

### 11.1 Simulated charging signal (2026-12-15, approved by the user; run in simulation, see 11.5)

`sim_charger.py` publishes `battery_state` (`sensor_msgs/BatteryState`) at 10 Hz: current +1.0 A while TF `base_footprint` → `aruco_9` shows the docked position (1.46 m behind, within 0.05 m and 5 deg, seen in the last 1.0 s), otherwise -0.5 A. `charging_dock` (`SimpleChargingDock`) reports success only with current above 0.5 A, waiting 10 s at most. `docking.launch.py` starts the node only with `use_sim_time:=true`.

No battery level, no electrical or Gazebo contact. It depends on the camera, so it must not be used with hardware. Check: `ros2 topic echo /battery_state --field current`.


### 11.2 Nose-first charging dock (option B, 2026-12-15, approved by the user; simulation only; docking and undock run in simulation, see 11.5)

The charger is at the robot front, so the robot should face the station (heading 180 deg) and drive in forward. `dock_backwards` is one setting per docking server, and the pallet docks reverse, so a second server `docking_server_front` runs beside the first (`docking_server_front.yaml`, the shared `dock_database.yaml`, started by `docking.launch.py` only with `use_sim_time:=true`). The fork camera faces the rear, so this dock has no marker: it is a map pose.

| Item | Value | Class |
|---|---|---|
| Action | `/dock_robot_front`, `/undock_robot_front`, dock id `charging_station_front` | [V] config |
| Dock pose (base_footprint) | map (-0.15, 0.0), heading 180 deg | [D] post face -1.41 + 0.10 gap + 1.16 front |
| Staging pose | map (1.10, 0.0), heading 180 deg | [D] |
| Robot front 1.16 m before `base_footprint` | footprint value; real charger contact position | [A] / TBD |
| Charging signal | `sim_charger.py` reports charging within 0.05 m / 5 deg of the dock pose in the map | simulation only |

The first server and the tail-first `charging_station` stay as they were. The nose-first dock depends on the map localisation, not on a camera. The undock reverses 1.25 m with no rear obstacle sensing. Test: 

```bash
ros2 action send_goal /dock_robot_front nav2_msgs/action/DockRobot \
  "{use_dock_id: true, dock_id: charging_station_front, navigate_to_staging_pose: true}" --feedback
ros2 action send_goal /undock_robot_front nav2_msgs/action/UndockRobot "{dock_type: charging_front}"
```

### 11.3 Charging docking workflow (2026-12-15, approved by the user; explanation only; NOT run)

How the pieces of sections 11.1 and 11.2 fit together, and what a real robot still needs. Tags: [V] read in the project files, [R] recommended, TBD unknown.

```mermaid
flowchart TD
  A[Charge request] --> B[Dock database lookup]
  B --> C[Nav2 drives to the staging pose]
  C --> D[Check localisation and heading]
  D --> E[Final approach: docking controller]
  E --> F{Contact?}
  F -- charging signal --> G[Charging confirmed: done]
  F -- timeout --> H[Undock to staging, retry or report]
```

| Step | What happens | Here |
|---|---|---|
| 1 Locate | Coarse: dock pose in the map. Fine: marker or sensor pose relative to the robot. | [V] tail-first dock: fork camera + marker. Nose-first dock: map pose only, there is no front camera. |
| 2 Relative position | TF2 chain `map` -> `odom` -> `base_footprint`. The dock pose is converted into `odom` once, so the controller sees a smooth frame; a sensor pose replaces it, low-pass filtered (`filter_coef`). | [V] `fixed_frame: odom` |
| 3 Align | Nav2 stops at the staging pose (1.25 m before the dock, on the centre line, facing it); the docking controller then steers heading and lateral error to zero. | [V] `staging_x_offset`, `k_phi`, `k_delta`. Contact position on the robot: TBD, 1.16 m front is an estimate. |
| 4 Final approach | 0.05 to 0.10 m/s, slowdown in the last 0.25 m, limits `dock_approach_timeout` 30 s and `docking_threshold` 0.03 m. Command chain: smoother -> `teleop_mux` -> `motion_gate`. | [V] No collision check and no obstacle sensing in the approach direction; not a safety function. |
| 5 Contact | Success is decided by the charging signal, not by distance. A real robot should add a bumper or limit switch and/or stall detection. | Simulated only (`sim_charger.py`); no contact sensor exists. |
| 6 Confirm | The server waits `wait_charge_timeout` (10 s) for a current above `charging_threshold` (0.5 A). [R] On hardware: BMS or charger signal, debounced for 1 to 2 s. | [V] config |
| 7 Failure | Stop, undock to staging, re-localise, retry up to a limit, then report to the task manager. Error 906 = arrived but never charged. | [V] `max_retries: 0` (one attempt). [R] 2 to 3 retries on hardware. |

Decision rule: navigation is trusted to get close, the map pose or sensor to align, and only the charging signal to finish.

Open for the real robot (all TBD): measured contact position and tolerance, a front sensor or camera for fine alignment, a contact signal (bumper, current sensing or BMS), an obstacle sensor in the approach direction, charger limits and protocol.

### 11.4 Charge-dock workflow: action `/charge_dock` (2026-12-15, approved by the user; run in simulation, see 11.5)

Implements the workflow of 11.3 as one action, written like `/dock_pallet` and kept apart from it: `lolo_interfaces/action/ChargeDock.action`, `lolo_docking/scripts/charge_manager.py` (started by `docking.launch.py`, `charge_manager:=false` to leave it out). The pallet manager is unchanged; the manager reuses its `Step`, `staging_pose` and `last_message`.

Goal: `dock_id`, `skip_navigation` (default false = drive to the staging pose first), `max_retries` (-1 = parameter `default_retries`, 2). Result: `success`, `state`, `message`, `attempts`, `charging_current`.

| Step | What it does | Fails when |
|---|---|---|
| VALIDATING | Dock is of type `charging_dock` or `charging_front` in `dock_database.yaml`; docking, undocking and Nav2 servers reachable; for the marker dock the ArUco node must look for the dock's marker | refuses, nothing moves |
| NAVIGATING | Nav2 to the staging pose (once; not on a retry): facing away for the tail-first dock, facing the station for the nose-first dock | Nav2 fails or times out |
| GATE | `localisation_gate.py` (AMCL std limits 0.15 m, 6 deg, ESTIMATES) | refused: no docking, no retry |
| DOCKING | `DockRobot` on the server of the dock type (`dock_robot` or `dock_robot_front`); the plugin waits 10 s for the charging signal | retry |
| CONFIRMING | `battery_state` current above 0.5 A without a break for 2 s (ROS time), within 20 s | retry |
| UNDOCKING | `UndockRobot` back to the staging pose, then a new attempt from GATE | ends the workflow |

Any failure other than a failed dock or a missing steady current ends the workflow where it stands. After the last failed attempt the result says how many attempts were made and to check the robot. Cancel stops the running step; the robot stays where it is.

Retry (changed 2026-12-15 after the first tests): the parameters are read at every goal, so `ros2 param set /charge_manager <name> <value>` takes effect at the next goal. If the undock server refuses (it did once, with "Robot is not in the dock", when the robot was not near the dock), the manager drives to the staging pose with Nav2 instead. That fallback has NOT been run.

Limits: the manager cannot know whether a pallet is on the forks, so do not start it loaded. It does not set the ArUco target (it only checks it). The undock reverses with no rear obstacle sensing. Debounce values are for the simulated signal; a real BMS needs its own. Not a safety function.

Test: `ros2 action send_goal /charge_dock lolo_interfaces/action/ChargeDock "{dock_id: charging_station_front, max_retries: -1}" --feedback`. Needs `colcon build --symlink-install --packages-select lolo_interfaces`, then `lolo_docking`.

### 11.5 Test results, simulation only (2026-12-15; Claude ran them, isolated domain, single runs)

Setup: `bringup.launch.py allow_reversing:=true`, robot spawned at the nose-first staging pose (`x:=-8.65 y:=-6.75 yaw:=3.14159`), `/charge_dock` with `skip_navigation: true`. Unit tests: 12 passed (`test_charge_manager.py`, `test_sim_charger.py`).

| Test | Result |
|---|---|
| Nose-first dock, `charging_station_front`, 3 successful runs | `success: true`, 1 attempt, about 22 to 25 s; current -0.5 A to 1.0 A; confirmed steady for 2 s |
| Undock `/undock_robot_front` after a dock, every run | success, back at staging, current -0.5 A |
| Retry, confirmation forced to fail (`confirm_current` 5 A, `max_retries` 1) | attempt 1 fails, undock while charging succeeds, attempt 2 fails, result `attempts: 2` with the message |
| No charging signal (`sim_charger` stopped, `max_retries` 0) | docking error 906, result `attempts: 1`, current -0.5 A |
| Same, `max_retries` 1 (first version of the manager) | undock worked after the failed dock, attempt 2 started |
| Navigation to staging from the home spawn (tail-first, 0.1 m from the post, needs a 180 deg turn) | FAILED after 220 s: "Failed to make progress", steering joint limit errors; the final AMCL pose x = -0.42 is unexplained |

Run by the user (2026-12-15, reported in the conversation): `/undock_robot_front` with `{dock_type: charging_front}` works. Details (starting position, result, current reading) were not sent, so only the pass is recorded.

Run by the user (2026-12-15, reported in the conversation): the tail-first station `charging_station` docked with `dock_verified.py --dock-type charging_dock` ("DOCKED AND VERIFIED", angle 0.00 deg, side -0.8 mm) and with `/dock_robot ... navigate_to_staging_pose: true` (`success: true`, `error_code: 0`, no retries, about 13 s).

Run by the user (2026-12-15, reported in the conversation, log lines only): `/charge_dock` on `charging_station_front` in the user's own session ended `CONFIRMING` then `DONE: charging at charging_station_front after 1 attempt(s)` (about 4 s of confirmation). Whether it started with `skip_navigation` true or false was not reported, so the navigation stage stays unverified below.

Run by the user (2026-12-16, pasted output): `/charge_dock` on `charging_station_front` with `skip_navigation: false` passed `NAVIGATING` (reached `GATE`), then ended at `GATE` with `rmw_create_node: failed to create domain`: the launch ran on domain 22 without `CYCLONEDDS_URI`, so the gate process could not join (DDS participant limit, see `08_NAVIGATION.md`). Not a localisation refusal. The starting position was not reported.

Run by the user (2026-12-16, pasted output): after sourcing a participant limit of 120, `/charge_dock` with `skip_navigation: false` on `charging_station_front` ran `VALIDATING`, `NAVIGATING`, `GATE`, `DOCKING`, `CONFIRMING` to `success: true`, `attempts: 1`, `charging_current: 1.0`. One run; the start position was not reported.

Not verified: the Nav2 fallback after a refused undock; navigation from the home spawn (a robot that starts in the old dock cannot turn round; navigation from a free start passed once, see above); the tail-first `charging_station` through `/charge_dock`; any hardware.

Observations (AMCL pose, no ground truth): after docking the robot stood at x = -0.109, -0.073 and -0.044 against the dock pose -0.15, so the map-pose dock stops 4 to 11 cm short; the simulated charger accepts 5 cm. The dock depends on localisation. Bugs found by the tests and fixed: a name clash with `rclpy.Node.clients`, and one logger call used with two severities (the failure result came back empty).

### 11.6 One dock database (2026-12-16, requested by the user)

`dock_database_front.yaml` is removed; `charging_station_front` is in `dock_database.yaml`, which both docking servers and both managers read. Checked first with a lone server on a spare domain [V]: a server configures with docks of types it has no plugin for, and a goal for such a dock ends with error 902 ("Dock requested has no valid plugin"), server alive. So the reason given earlier for two files was wrong.

## 12. Marker ids changed to n, n + 30, n + 60 (2026-12-17, approved by the user; unit-tested only)

The perception id scheme was extended from 10 to 30 pallet numbers (details and reasons: [09_PERCEPTION.md](09_PERCEPTION.md) section 8). What changes for docking:

| Item | Change [V: files] |
|---|---|
| `SLOT_STEP` in `scripts/docking_manager.py` and `scripts/dock_verified.py` | 10 to 30. A marker belongs to pallet n if `id % 30 == n`. `insert_forks.py` and `check_placement.py` import it from `dock_verified.py` |
| Markers of pallet n | n, n + 30, n + 60 (was n, n + 10, n + 20). Charger: 9, 39, 69 |
| `id` in `dock_database.yaml`, `target_marker_id`, `--marker` | Still a pallet number, same meaning. A value written under the old scheme as a side marker (for example "18" for pallet 8) now names pallet 18 |
| Ids in older sections of this document (for example "ids 9, 19, 29" in sections 9, 10 and 11) | Describe the old patterns; their test results are for those patterns |

- **Tests:** `test_docking_manager.py` uses "38" for pallet 8 in the slot-independence test. All 164 tests of `lolo_perception` and `lolo_docking` pass, with no ROS graph and no simulation.
- **Not re-run:** any docking, pick, drop or charge in Gazebo with the new markers. The detection range, the 3-marker count at the staging distance and the charger contact with the new patterns are not measured. Treat the results of sections 5 to 11 as valid for the old markers only until they are repeated.
- **Rebuild needed** after pulling this change: `colcon build --packages-select lolo_perception lolo_docking lolo_gazebo` (models are copied at install time).
- **Warehouse v2:** pallets 0 to 6 stand on IN1 to IN4 and S1 to S3, 10 to 23 in the racks ([13_WAREHOUSE_V2.md](13_WAREHOUSE_V2.md) section 6). `dock_database.yaml` still has only dev-world positions.

### 12.2 Dock database for lolo_warehouse_v2.sdf (2026-12-17, requested by the user; loaded and unit-tested only)

`config/dock_database.yaml` now has two groups: the v2 entries and the old dev-world entries (unchanged, kept because tests and the old world use them). Map frame = world frame in v2 ([13_WAREHOUSE_V2.md](13_WAREHOUSE_V2.md) section 5). **All v2 values are ESTIMATED from the world file; none was driven.**

| Dock | Type | Pallet / slot | Pose (stop of `base_footprint`) |
|---|---|---|---|
| `pick_IN1` to `pick_IN4` | `pallet_dock` | pallets 0 to 3 at (36.89, 14.3 / 12.4 / 10.5 / 8.6), from the west | x 34.83, yaw 0 |
| `pick_S1` to `pick_S3` | `pallet_dock` | pallets 4 to 6 at (0.09, 13.8 / 11.6 / 9.4), from the east (the west wall is 1.2 m behind them) | x 2.15, yaw 180 deg |
| `pick_A11W_L0`, `pick_B11E_L0` | `pallet_dock` | pallets 10, 17 (row 1), from the south aisle | y 9.24, yaw +90 deg |
| `pick_A22W_L0` | `pallet_dock` | pallet 13 (row 2), from the north aisle | y 7.66, yaw -90 deg |
| `pick_B31W_L0` | `pallet_dock` | pallet 20 (row 3), from the south aisle | y 2.34, yaw +90 deg |
| `pick_A42E_L0`, `pick_B42E_L0` | `pallet_dock` | pallets 16, 23 (row 4), from the north aisle | y 0.76, yaw -90 deg |
| `drop_rack_A41W`, `_A41E`, `_B41W`, `_B41E` | `map_drop` | row 4 floor slots at x 10.535, 11.735, 22.285, 23.485, y -1.3, from the north aisle | y -0.395, yaw -90 deg |
| `drop_rack_A41E_L1`, `drop_rack_B41W_L1`, `drop_rack_B41E_L1` | `map_drop`, `beam_height: 1.40` | row 4 **level 1** slots at x 11.735, 22.285, 23.485, y -1.3, from the north aisle (added 2026-12-21, section 16) | same poses as the floor drops; `lift` 1.465 |
| `drop_OUT1` to `drop_OUT4` | `map_drop` | outbound spots (36.89, 0.4 / -1.5 / -3.4 / -5.3), from the west | x 35.985, yaw 0 |
| `charging_station_front` | charging | charger 1 at home, nose-first, **unchanged** (same map pose in both worlds). The tail-first `charging_station` was removed on 2026-12-17 | (-0.15, 0, 180 deg) |
| `charging_station_2_front` | charging | charger 2, nose-first, new | (-0.15, -3.2, 180 deg) |

**Rules used** (the same as `pallet_8` and `drop_slot_1`): a pick stops 2.06 m from the pallet centre (0.6 m half pallet plus 1.46 m `base_footprint` to face), `reference` is the pallet centre with yaw = direction into the pallet, `lift` 0.15 m; a drop stops 0.905 m before the slot centre, `lift` 0.045 m. Pallet numbers are the `id` (section 12).

**Decisions to check**
- **Updated 2026-12-18:** the five level-1 rack pallets (11, 12, 15, 19, 21) now have pick entries `pick_A12E_L1` and others (section 13). Level 2 (14, 18, 22; beam 2.70 m) stays out of range. The earlier text follows. **Correction 2026-12-17:** the lift travel is 1.0 m per stage, and the tine top is 0.045 + 2 x stage (`lift_supervisor.py`), so up to 2.045 m [V]. Level 1 is inside the range but the pick workflow cannot do it (forks are inserted at floor height, no pre-raise step; `lift_min`/`lift_max` 0.13 to 0.30 m). Level 2 (2.70 m) is out of range.
- "Rack 4" was read as four empty floor slots of row 4 (two per block) and "out rack 4" as OUT1 to OUT4. Other slots: edit the file.
- The `id` of every drop is "0" (the pallet from IN1). The placement check uses the markers of the carried pallet, so set the id to the pallet that is carried.
- Charger 2 has docking but **no simulated charging signal**: `scripts/sim_charger.py` knows only the charger 1 pose, so `/charge_dock` cannot confirm charging at charger 2 until that pose is a parameter.

**Checks [V, run by me, 2026-12-17]**
- All 29 docks load with `load_dock_info`; 206 unit tests of `lolo_docking`, `lolo_task_manager` and `lolo_perception` pass.
- Footprint test on the new v2 map (robot 1.16 m to the front, 1.31 m to the fork side, 0.51 m half width, 0.05 m margin): every pick pose and its staging pose (1.25 m back), the four OUT drops and their staging poses are free. The rack drop staging poses are free; at the final pose the forks and the carried pallet enter the rack front, as intended, which a 2D map cannot judge.

**Not tested:** any docking in Gazebo with these entries; marker detection at the staging distances; fork entry into rack pallets (aisle width, rack posts, 0.88 m wide pallets); the old map has no pallets.

### 12.3 `/dock_pallet` and `/charge_dock` set the ArUco target (2026-12-17, requested by the user; unit-tested only)

The docking server reads `aruco_dock_pose`, which `aruco_node` publishes only for its `target_marker_id`. Until now that had to match the dock by hand (`ros2 param set /aruco_node target_marker_id <n>`, with a hint printed by `charge_manager` to set 8 again afterwards).

| Program | Change |
|---|---|
| `scripts/docking_manager.py` (pick) | After the dock and lift checks and before any motion it calls `aruco_node/set_parameters` with the dock's pallet number. Drops do not need it (map pose, no marker) |
| `scripts/charge_manager.py` | The old check `marker_problem` (read the target, complain if different) is replaced by the same set call for docks that have a marker (`charging_dock`, marker 9). `charging_front` has no marker: nothing is set |

If the ArUco node is not running, does not answer within 3 s or refuses, the goal fails with "Nothing was moved". Before, `charge_manager` went on if the node could not be asked. The target stays at the last pallet used (it is not reset to 8). Not run against a live `aruco_node`; the first goal that fails at the start with "ArUco" in the message points here. Rebuild: `colcon build --packages-select lolo_docking`.

Documents to update when this is verified: [12_TASK_MANAGER.md](12_TASK_MANAGER.md) (dock names and the charge station list, still `charging_station_front` only).

## 13. Picking from rack level 1 (2026-12-18, requested by the user; unit-tested only, NOT run in Gazebo)

A pallet on the level-1 beam (top 1.40 m) is picked by raising the forks **before** docking, inserting at that height, lifting a little, pulling out, and lowering. All heights are ESTIMATED from the simulation model; the real tine thickness, lift range and speed are TBD. The plan and its phases P0 to P5 were approved one at a time. Phase P6 (your Gazebo run) has **not** been done.

### 13.1 Heights

| Quantity | Value | Basis |
|---|---|---|
| Tine top, both stages at 0 | 0.045 m | CAD, PROVISIONAL (`lift_supervisor.py` `fork_height_offset`) |
| Fork height | 0.045 + 2 x stage, stage 0 to 1.0 m, so up to 2.045 m | `lift_supervisor.py` [V], travel PROVISIONAL |
| Pallet opening | from 0.022 to 0.100 m above the pallet bottom | pallet model [V] |
| **Approach height** (entering) | beam + 0.065 m = **1.465 m** (stage 0.71 m) | [D]: 0.045 tine + 0.02 gap, 0.035 m under the opening ceiling |
| **Lift height** (`lift:`) | beam + 0.15 m = **1.55 m** (stage 0.7525 m) | the same 0.05 m rise as a floor pick |
| **Carry height** after the pull-out | `lift - beam_height` = 0.15 m | same as a floor pick |
| Raise time | about **33 s** of simulation time: `profile_factor` 1.875 x 0.71 m / 0.04 m/s ([V] from `lift_supervisor.py`). An earlier estimate of 18 s left the factor out. A first Gazebo run (2026-12-18) hit the 90 s wall-time limit while raising, so `rack_lift_timeout` is now 150 s | [D], real time not yet measured |

Level 2 (beam 2.70 m) stays out of range (the lift reaches 2.045 m). A drop to level 1 is not part of this work.

### 13.2 What changed

| File | Change |
|---|---|
| `lolo_gazebo/tools/generate_warehouse_v2.py`, `worlds/lolo_warehouse_v2.sdf` | `MOVABLE_LEVELS = (1,)`: the five level-1 rack pallets (11, 12, 15, 19, 21) are no longer static. `gz sdf -k`: valid. Whether they stay on the beams is **not yet seen** |
| `scripts/docking_manager.py` | New dock key `beam_height` (default 0, number >= 0). `approach_height()`, `carry_height()`, `pick_problem()`: `lift_min`/`lift_max` apply to the rise **above the beam**; new `fork_height_max` 2.0 m. New steps **RAISING** (after NAVIGATING, before DOCKING, the robot does not move) and **LOWERING** (after CARRYING_OUT), list `STEPS_RACK`. Any failure after RAISING starts adds "THE FORKS ARE RAISED: lower them before any drive" to the result |
| `scripts/insert_forks.py` | New option `--fork-height` (default 0.045 = down). Insertion starts only when both stages are within 0.01 m of `(h - 0.045) / 2`; `--fork-height` outside 0.045 to 2.045 is refused |
| `config/docking_manager.yaml` | `fork_height_max: 2.0`, `rack_lift_timeout: 150.0` (raise and lower, wall time, ESTIMATED) |
| `config/dock_database.yaml` | Five docks, below. Floor docks are unchanged (`beam_height` 0) |

### 13.3 Level-1 pick docks

| Dock | Pallet | Pose (x, y, yaw) | Approach |
|---|---|---|---|
| `pick_A12E_L1` | 11 | 14.295, 9.24, +90 deg | row 1, from the south |
| `pick_A21E_L1` | 12 | 11.735, 7.66, -90 deg | row 2, from the north |
| `pick_A41W_L1` | 15 | 10.535, 0.76, -90 deg | row 4, from the north |
| `pick_B22E_L1` | 19 | 26.045, 7.66, -90 deg | row 2, from the north |
| `pick_B32W_L1` | 21 | 24.845, 2.34, +90 deg | row 3, from the south |

Each has `beam_height: 1.40`, `lift: 1.55` (absolute tine top) and `reference` = the pallet centre, 2.06 m ahead of the pose. Command: `ros2 action send_goal /dock_pallet lolo_interfaces/action/DockPallet "{dock_id: pick_A12E_L1}" --feedback`.

### 13.4 Checks done and not done

- **Done [V]:** 155 unit tests of `lolo_docking` and `lolo_task_manager` pass (height rules, database entries, step order, `--fork-height`). The robot footprint at each new dock pose and staging pose has no blocked cell on the v2 map (a 2D map: it says nothing about the rack above the lidar plane).
- **Not done:** everything in Gazebo. P6 stages: (a) raise at the staging pose and detect markers 11, 41, 71 from 1.465 m; (b) dock only; (c) insert only; (d) lift, pull out, lower; (e) full `/dock_pallet`, three runs.

### 13.5 Risks

- The pallet is 1.2 m long on a 1.10 m deep rack and the pull-out equals the inserted distance (about 1.15 m): the pallet may clear the beam by only a few cm when LOWERING starts. A pull-out margin may be needed after P6.
- Payload and tipping stability with the mast raised and a pallet at 1.55 m are an open question; no load capacity is stated.
- The forks must be lowered before any drive. The simulation has no rear sensing, no pallet or fork contact sensing.
- Real hardware: tine thickness, lift range, speed and the 0.02 m gap all need measuring.

## 14. Speed of the fork insertion and pull-out (2026-12-21, requested by the user; unit-tested only, NOT run)

The speed was the constant `SPEED = 0.05` m/s in `insert_forks.py`. It is now an option and two manager parameters. The defaults are unchanged (0.05 m/s), so nothing changes until you edit a value.

| Item | Change |
|---|---|
| `insert_forks.py --speed M_PER_S` | Cruise speed, default 0.05, at most 0.15 (0 or above 0.15 is refused at start). Applies to the insertion and to `--retract` |
| Insertion slowdown | With a cruise above 0.05 the speed ramps linearly down to **0.05 over the last 0.15 m** (`speed_profile()`), so the stop at 0.31 m from the face is made at the tested speed. The margin to the carriage bracket is only about 0.026 m, and the overshoot at higher speeds is **not measured**. A pull-out keeps its speed (it has no stop point) |
| `docking_manager.yaml` | `insert_speed` (pick insertion) and `retract_speed` (pick carry-out and the drop drive-out), both 0.05. `docking_manager.py` passes them as `--speed`. Read once at start |

Time per 1.15 m step (simulation): 23 s at 0.05, 14 s at 0.08, 11.5 s at 0.10.

**Not tested:** any run in Gazebo at a speed other than 0.05; the stopping overshoot of the insertion; whether a pallet slips on the forks at a higher pull-out speed. Suggested first test: `retract_speed: 0.10` and `insert_speed: 0.07`, one floor pick, then record `INSERTED x m` and look at the pallet on the forks. The speed also has to pass the teleop mux and the motion gate, which may cut it.

## 15. Drop without the placement check (2026-12-21, requested by the user; unit-tested only)

A first v2 drop (`drop_rack_A41W`, carrying another pallet than pallet 0) lowered, drove out and then failed in CHECKING with "NO PALLET SEEN: only 0 frames with 3 markers of pallet 0", because every v2 drop had the fixed `id: "0"` (section 12.2, [12_TASK_MANAGER.md](12_TASK_MANAGER.md) 9.2).

| Change | Detail |
|---|---|
| `drop_check_placement` (`docking_manager.yaml`) | **false** by default: the drop ends after EXITING with `success: true` and the message "forks out, placement NOT checked". The CHECKING step is left out of the progress list. `true` runs `check_placement.py` as before |
| `id` of a drop | Optional (`marker` is `None`). With the check on and no `id`, the goal is refused at once ("Nothing was moved"). A pick still needs an `id` |
| Database | `id: "0"` removed from the 8 v2 drops. The dev-world drops keep `id: "8"` |

**What this gives up:** the drop is no longer verified. Nothing in the result says the pallet is in the slot, and the placement error (measured with the markers in the earlier tests) is not reported. Look at the pallet in Gazebo. To check a drop again, add `id: "<carried pallet>"` to that dock and set `drop_check_placement: true`; the ArUco target must be the same pallet (set at the pick).

## 16. Dropping a pallet on rack level 1 (2026-12-21, requested by the user; unit-tested only, NOT run in Gazebo)

The drop workflow now handles a slot on a beam. A dock with `beam_height` (and `operation: drop`) adds RAISING and STOWING. A dock without it behaves as before. All heights are ESTIMATED from the pallet model (opening ceiling 0.100 m above the pallet bottom, tine 0.045 m), as for the level-1 pick (section 13).

| Step | Tine top | Why |
|---|---|---|
| NAVIGATING, GATE | 0.15 m | carried as after any pick |
| **RAISING** (at the staging pose, with the pallet) | beam + 0.15 = **1.55 m** | pallet bottom 0.05 m above the beam. Must be within 0.02 m of the target, else the goal fails with "the robot is at the staging pose: do not drive" |
| DOCKING to the map pose | 1.55 m | `docking_server` drives the carried pallet over the beams |
| LOWERING | `lift:` = beam + 0.065 = **1.465 m** | the pallet rests on the beam, the tines are 0.035 m under its opening ceiling. `lift` must be 0.045 to 0.08 m above `beam_height` |
| EXITING | 1.465 m | straight out `drop_exit_distance` (1.15 m) at `retract_speed` |
| **STOWING** | 0.045 m | forks down before any drive. A failure says "pallet on the rack beam, forks out of it but still raised" |

Any failure after RAISING adds "THE FORKS ARE RAISED ... lower them before any drive". Progress steps: `drop_steps()` in `docking_manager.py`. The raise and lower use `rack_lift_timeout` (wall time, about 33 s of simulation time per move). New checks `drop_problem()`: floor drops keep the old limit (`lift` at most 0.06 m); a rack drop needs `lift - beam_height` in 0.045 to 0.08 m and a carry height under `fork_height_max` (2.0 m).

**Docks (row 4, level 1, from the north aisle, same poses as the floor drops):** `drop_rack_A41E_L1` (slot x 11.735), `drop_rack_B41W_L1` (22.285), `drop_rack_B41E_L1` (23.485); slot y -1.3, pose y -0.395, yaw -90 deg, `beam_height: 1.40`, `lift: 1.465`, no `id`. Slot A41W level 1 holds pallet 15. Footprint check on the v2 map (blocked cells at the staging pose 55, 63, 63; the tested `drop_rack_A41W` has 52); the 2D map says nothing about the forks and pallet over the beams.

**Not tested:** everything in Gazebo. Open risks: the pallet overhangs the 1.10 m rack (1.2 m long); the tines or pallet may touch a beam during DOCKING or LOWERING; the pallet may drift when released; payload stability with the mast raised and a pallet at 1.55 m is open. First checks: a pick of a floor pallet, then `drop_rack_A41E_L1`, one step at a time, watching the pallet at the beam.
