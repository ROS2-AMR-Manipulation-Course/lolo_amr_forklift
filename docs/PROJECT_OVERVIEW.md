# LOLO AMR Forklift — Project Overview

**Date:** 2026-11-27  
**Stage:** Setup and planning (analysis only; no implementation)

## How to read this document

| Tag | Meaning |
|---|---|
| **[V]** Verified | Read directly from a workspace file, reference source code or the cited web page |
| **[D]** Derived | Calculated or interpreted from verified data; confirm before relying on it |
| **[A]** Assumption | Plausible, not demonstrated by any available file |
| **[R]** Recommendation | Engineering proposal awaiting approval |
| **TBD** | Unknown |

"Verified" means the value is what the source says. It does not mean the value has been checked against a physical robot.

---

## 1. Project Introduction

LOLO AMR Forklift is a ROS 2 autonomous forklift, inspired by the Reeman Rhinoceros. Work starts in simulation, with an architecture that can later drive real hardware.

## 2. Project Objectives

- Autonomous warehouse navigation, SLAM and localization.
- Pallet pickup and drop-off, with fork lift and lower control.
- Task creation, queueing, scheduling and mission execution.
- Web monitoring and control.
- Robot status and diagnostics.
- Simulation and system integration, ready for later hardware.

Acceptance targets (payload, lift height, speed, docking accuracy, aisle width): **TBD**.

## 3. Robot Reference and Mechanical Overview

### 3.1 Reeman reference versus LOLO CAD

Source for the Reeman column: the [product page](https://reemanbot.com/products/rhinoceros-autonomous-forklift) (model RBOT30F), read through an automated page fetch.

**The LOLO CAD is a visibly different machine. Do not copy Reeman specifications into the LOLO model.**

| Item | Reeman page [V] | LOLO CAD |
|---|---|---|
| Rated load | 1500 kg at 500 mm load centre | TBD |
| Vehicle weight | 910 kg incl. battery | 1118.9 kg nominal sum, not reliable (§5.3) [D] |
| Length × width × height | 1950 × 950 × 1900 mm | Body drawing 1219 × 913.5 × 1839 mm [V]; about 2373 mm long with forks [D] |
| Fork length / width / thickness | 1150 / 160 / 60 mm | about 1070 [D] / 100 [D] / 35 [V] mm |
| Fork outer width | 685 mm | 550 mm [D] |
| Lift height | 2585 mm | TBD |
| Wheelbase | "Front wheelbase" 866 mm | about 804 mm [D] |
| Tyres | 210×70, 80×70, 100×50 mm | Ø210×80, Ø200×80, Ø100 (about 54 wide) |
| Wheel count | "1/2/4" | 1 drive, 2 load, 2 castor [D] |
| Drive | "Electronic steering & AC servo motor" | Steered drive unit [D]; motor data TBD |
| Travel speed, loaded / unloaded | 4 / 5.6 km/h | TBD |
| Turning radius | 1500 mm | TBD |
| Sensing and navigation | 60 m single-line LiDAR, 3D cameras, laser SLAM | TBD |

The page does not state docking accuracy, battery capacity or chemistry, runtime, or any API. Its lift and descent speed units ("140 m/s", "101m/s") appear to be typographical errors.

### 3.2 CAD assembly frame

- [V] Body, Lifting_Part, Fork_Holder, Big_Wheel and Castor_Wheel meshes share one coordinate frame, in millimetres with Z up. Overlaying them gives a coherent assembly.
- [D] The origin is at the load-wheel axle height and x-position, on the lateral centreline.
- [D] The forks point toward **−X**. The drive unit and tiller are at **+X**.
- [R] If +X is declared "forward", then +Y is left (REP-103). This agrees with the Big_Wheel drawing title, "Left Wheel", for the wheel at +Y. Pallet pickup is then a **reverse** manoeuvre.
- [V] Main_Wheel and Main_Wheel_Motor are **not** in this frame. Each has its own local origin.
- [A] The exported fork position is the fully lowered position.
- [D] Ground is at about z = −100 mm (bottom of the Ø200 load wheel).

### 3.3 Components

| Component | What the files show | Still unverified |
|---|---|---|
| Chassis (Body) | [V] Includes side housings at x −110 to 116, mast-like uprights, enclosure, tiller handle, screen-like panel, and devices at the mast top. | Which items are sensors; their models and poses; whether the Body mesh contains the fixed outer mast [A]. |
| Load wheels | [D] Ø200 × 80, axle at x=0, z=0. The mesh spans y 350–430, so the centre is y=+390. Only one is meshed; mirroring gives a 780 mm track. | Right-wheel placement; passive or braked [A: passive]; contact material. |
| Drive wheel | [V] Ø210 × 80. | Installed height; spin joint position. |
| Drive/steering unit | [V] Ø440 × 50 disc with eight holes on a bolt circle, a Ø90 cylinder and an Ø85 cylinder. [D] A turntable carrying two motors, steering about a vertical axis. The steering axis is at about x=804, y=0, scaled from the Body top view. | Which cylinder is traction and which is steering; steering limits; gear ratios; encoders; offset between steering axis and wheel contact point; assembly transform. |
| Castors | [V] Ø100 wheel, bracket 152 high. One is meshed at y=−325.5. The drawing gives 651 mm lateral spacing and 797 mm from its reference line. [D] Mount centres are at x≈810, y=±325.5; the exported wheel axle is at x≈776, z≈−56. | Whether it swivels; whether the bracket pivot and curved slot are suspension or adjustment; trail. |
| Mast moving part (Lifting_Part) | [V] 1652 high, with chain, sheave and a Ø40 × 1571 round member. [D] Likely a moving mast stage with hydraulic ram and chain. | Number of stages; chain reeving ratio; stroke; actuator type. |
| Fork carriage (Fork_Holder) | [V] 900 wide, 923 high, 1332.42 overall depth, Ø70 rollers. [D] Tines at \|y\| 175–275: 100 wide, 550 outer, 350 inner gap. Tine bottom z=−96.35, top z=−61.35. | Travel limits; tine spacing adjustment, side-shift or tilt (none identified); identity of the bracket protruding to x≈−280. |

[D] At the exported pose, the tine top is about 39 mm above the assumed ground plane, and the tine bottom about 4 mm above it.

[D] Wheel layout: **one steered drive wheel at +X, two fixed load wheels on the x=0 axle, and two castors beside the drive unit.** Kinematically this behaves as a tricycle. It is not a differential drive. The evidence is geometric; no kinematic or electrical document confirms which wheels are powered.

### 3.4 Overall envelope [D]

From the mesh bounds: x −1264 to +1109 mm, y ±457 mm, top z +1783 mm. This is about 2.37 m long, 0.91 m wide and 1.88 m above the assumed ground.

### 3.5 Load stability: the most important open question

- [V] The Body mesh starts at x = −110 mm. No part of the exported chassis extends under the tines, which reach x = −1264 mm.
- [D] The load wheels are at x = 0, and the tine heel is at about x = −190 mm (scaled from the drawing). A load centred 500 mm from the heel therefore sits about **0.69 m outside the load-wheel axle**.
- [D] In this configuration the load-wheel axle is the tipping line. The static limit is `m_load × 0.69 ≈ m_robot × x_com`, before any safety factor or braking and mast effects.
- Illustration only: if the robot mass were 1119 kg [unreliable] and its centre of mass at x = 0.40 m [**assumed, not measured**], tipping would begin near 650 kg. This is not a capacity rating.

A stacker with straddle legs, or support legs under the forks, would behave very differently. Confirm that the CAD is complete and obtain the real mass, centre of mass and rated load.

## 4. Existing Workspace Analysis

**[V] Location:** `~/work_ros2/lolo_amr_forklift`. The brief's path `~/lolo_amr_forklift` does not exist.

State before this document was added. At first inspection there were 6 DAE files; `Body_702.229Kg.dae` appeared during the analysis (file time 15:43). The workspace is now about 665 MB.

```
lolo_amr_forklift/
├── .vscode/settings.json
└── src/lolo_description/
    ├── CMakeLists.txt
    ├── package.xml
    ├── LICENSE              (Apache-2.0)
    ├── include/lolo_description/   (empty)
    ├── src/                        (empty)
    ├── urdf/                       (empty)
    └── meshes/
        ├── drawing/         7 PDF
        ├── stl/             7 STL
        └── dae/             7 DAE
```

| Check | Finding [V] |
|---|---|
| Build type | `ament_cmake` skeleton from the package template |
| `package.xml` | Version 0.0.0, description is "TODO", no runtime dependencies |
| `CMakeLists.txt` | No `install()` rules, so `meshes/` and `urdf/` would not be installed into the package share directory by a build |
| URDF/Xacro | None |
| Launch, config, RViz files | None |
| `urdf/` location | At the package root, beside `meshes/`; empty. It was nested under `meshes/` at first inspection and has since been moved |
| Version control | The workspace is not a git repository |
| Build output | No `build/`, `install/` or `log/`; no build was run for this analysis |

**[V] Local environment:** Ubuntu 24.04.5, ROS 2 Jazzy, Gazebo Sim 8.15.0 (Harmonic). Installed packages include Nav2 bringup, slam_toolbox, opennav_docking, ros2_control, ros2_controllers (including `tricycle_controller` 4.42.1), gz_ros2_control, robot_localization and rosbridge. Presence was checked; none was run. FastAPI and uvicorn did not appear in the `pip list` check.

A sibling directory, `~/work_ros2/trailobot_ros`, holds Reference 02 at the same commit as upstream (`12aeafd`).

## 5. CAD Assets Inventory

### 5.1 Meshes

Bounds are raw STL coordinates in mm [V].

| Part | STL size X × Y × Z | STL triangles | STL file | DAE file | Mesh quality |
|---|---|---:|---:|---:|---|
| Body | 1219.1 × 913.5 × 1824.7 | 1,965,992 | 98 MB | 165 MB (added during analysis) | 37 components, 16,540 non-manifold edges |
| Lifting_Part | 204.7 × 564.6 × 1652.0 | 2,705,394 | 135 MB | 234 MB | 788 components, 3,425 non-manifold edges |
| Fork_Holder | 1332.4 × 900 × 923 | 398,648 | 20 MB | 32 MB | 13 components, 405 non-manifold edges |
| Castor_Wheel | 125 × 107 × 152 | 73,076 | 3.7 MB | 5.7 MB | 4 non-manifold edges |
| Main_Wheel_Motor | 440 × 439.8 × 225 | 4,562 | 0.2 MB | 0.3 MB | closed |
| Main_Wheel | 210 × 150 × 210 | 5,656 | 0.3 MB | 0.4 MB | closed |
| Big_Wheel | 200 × 80 × 200 | 10,016 | 0.5 MB | 0.65 MB | closed |

Non-manifold edges were counted after merging vertices at 0.001 mm.

### 5.2 Drawings

Seven single-page A3 PDFs from Fusion [V]. They give envelope and selected feature dimensions. The pages show **no** joint axes, travel limits, tolerances, materials, ground datum or assembly structure.

| Drawing | Title block name | Key dimensions (mm) |
|---|---|---|
| Body | LOLO 1200_2 | 1219.03 and 1219.3 long, 913.5 wide, 1839.17 and 1824.65 high, 878.87 enclosure, spacings 700, 651, 797, 790.72 |
| Lifting_Part | Lifting Part | 1652, 1571, 204.71, 169.2, 98, Ø40 |
| Fork_Holder | Fork Holder | 1332.42, 923, 75, 35, Ø70, Ø3.51 |
| Main_Wheel_Motor | Main Wheel Motor | Ø440 × 50, Ø90, Ø85, Ø60, 225, 185, 175, 135, 100 |
| Main_Wheel | Main Wheel | Ø210, 80 wide, 142 / 148 / 150 depth |
| Big_Wheel | Left Wheel | Ø200, 80, Ø60 × 10 recess |
| Castor_Wheel | Sheet1 | Ø100, 152, 98, 100, 107, 58, 54, Ø30 |

- The 1824.65 Body height matches the STL. The 1839.17 value is 14.5 mm larger; the reason is TBD.
- The 700 and 797/790.72 dimensions start from a reference at x≈13 mm [D], not from the load-wheel axle. What the 700 spacing locates is TBD.

### 5.3 Asset problems

1. **DAE scale is wrong [V from file content].** Vertices are in mm, the file declares 1 unit = 1 m, and each node applies a 0.01 scale. A loader that honours both would make parts **10× too large** (the Ø200 wheel becomes 2 m). This was not tested in RViz or Gazebo. All seven were exported with Blender 4.5.9.
2. **STL files need a 0.001 scale** to become metres.
3. **DAE adds no appearance data.** The seven files contain no materials or textures.
4. **Body DAE and STL differ slightly.** Bounds match, but the DAE has 1,961,342 triangles and the STL 1,965,992. The cause is TBD.
5. **Filename masses look like CAD defaults.** Mass divided by STL volume gives 7841–7858 kg/m³ for six parts and 7572 kg/m³ for Lifting_Part. This matches a default steel density [D]. Hollow assemblies, plastics, tyres and motors would then be wrong. Battery and electronics masses cannot be confirmed. The open meshes also make their volume estimates approximate.
6. **Meshes are far too heavy for simulation.** Visual meshes need decimation. Collision geometry should use primitives or very simple hulls.
7. **Repository size.** Three files exceed GitHub's 100 MB per-file limit (Lifting_Part STL and DAE, and Body DAE), and Body STL is close to it.
8. **Floor-contact mismatch [D].** The castor mesh bottom is z=−106.35 and the load wheel bottom is z=−100. The drive-wheel height is unknown.
9. **Missing instances.** One load wheel and one castor are meshed; two of each are expected.

## 6. Reference Repository Analysis

Both were shallow-cloned into a temporary directory outside the workspace and read statically. Neither was built or run, so "implemented" below means source code exists.

### 6.1 Reference 01 — autonomous-mini-forklift (commit `82d219f`)

**[V] Platform:** ROS 2 Humble with Gazebo Fortress. Small differential-drive forklift (wheel radius 0.040 m, separation 0.3 m) with a prismatic lift.

| Area | What it does | Use for LOLO |
|---|---|---|
| Package split | description, gazebo, controller, navigation, localization, docking, safety, diagnostics, task, mission, traffic, web, vision, interfaces and more | Good map of responsibilities |
| Task layer | `ExecuteTask` action; expands a task into NAVIGATE, DOCK, LIFT/LOWER, UNDOCK and other steps; FIFO queue, retries, cancel | Adopt the task-to-steps idea |
| Mission layer | Separate package; runs tasks in sequence through `ExecuteTask`; one mission at a time; stops at first failure | Adopt the layering **inside** `lolo_task_manager` |
| Pause/resume | Constants exist in interface messages; a search of the task and mission packages found no pause or resume logic | Must be designed for LOLO |
| Lift | `SetLiftHeight` action; simple controller publishes a position setpoint. A fuller driver/limit/safety chain is not launched | Keep the action concept; implement with ros2_control |
| Docking | opennav_docking with ArUco detection and a dock database | Strong concept reference |
| Web | FastAPI, rosbridge, video server; commands become JSON strings on topics. POST "accepted" means published, not completed. CORS allows any origin | Keep the REST/WebSocket split; redesign command handling and security |
| Safety | Publishes `allow_motion` and an advisory speed. Its README says nothing enforces them and bringup does not launch it | **Do not copy**; the safety gate must sit in the command path |
| ros2_control | In `gazebo.xacro`, the ros2_control plugin is commented out; Gazebo-native plugins are present. The top README says ros2_control controllers run | Do not treat it as a working ros2_control example |
| Portability | Hard-coded `/home/...` paths occur in config, launch and Python files; for example the docking database path | Use `$(find-pkg-share ...)` or launch substitutions |
| Consistency | Lift range is documented as 0–1.2 m in one README and 0–0.15 m in another | Verify against code before reusing any number |

### 6.2 Reference 02 — trailobot_amr (commit `12aeafd`)

**[V] Platform:** ROS 2 Jazzy with Gazebo Harmonic, which matches this machine. Differential-drive AMR. Its README says hardware drivers and a unified bringup are not yet implemented.

| Area | What it does | Use for LOLO |
|---|---|---|
| Description | Modular Xacro (constants, inertia, wheels, sensors, Gazebo, ros2_control) | Adopt the file structure |
| Simulation | Native Gazebo DiffDrive plugin plus `ros_gz_bridge`; warehouse worlds and moving obstacles | Reuse patterns; replace the drive model |
| ros2_control | Included only when `GAZEBO` is false; uses the legacy `ign_ros2_control/IgnitionSystem` name | Use ros2_control in simulation and `gz_ros2_control/GazeboSimSystem` |
| SLAM and localization | slam_toolbox, AMCL, EKF; documents one owner for each TF transform | Adopt, especially the TF ownership rule |
| Navigation | Nav2 with MPPI (DiffDrive model), DWB, RPP; route graph; rectangular footprint | Reuse structure; **retune everything** for tricycle kinematics |
| Sensors | Two 2D LiDARs merged into one scan, using third-party `laser_scan_merger` | Relevant if LOLO needs more than one LiDAR for 360° coverage |
| Third party | `laser_scan_merger`, `nav2-virtual-layer` | Check licence and maintenance before adoption |

### 6.3 Comparison with LOLO

| Concern | References | LOLO |
|---|---|---|
| Kinematics | Differential drive | Steered drive wheel (tricycle) [D] |
| Footprint | Small (Ref 01) or symmetric rectangle (Ref 02) | Long and asymmetric; changes with a pallet |
| Lift | Single prismatic joint | Possibly multi-stage chain mast |
| Load effect | Little or none visible in the files reviewed | Mass and centre of mass dominate stability |

**[R]** Use Reference 02 as the baseline for description, simulation and navigation structure. Use Reference 01 for forklift workflow ideas. Rewrite code instead of copying it, and record licences and attribution for anything reused. The reviewed `package.xml` files declare Apache-2.0; third-party and asset licences were not audited.

## 7. Proposed System Architecture [R]

```
E  Web UI ── HTTPS / WebSocket ── FastAPI + ROS 2 gateway (lolo_web_bridge)
                                        │ actions, services, status
D                                lolo_task_manager
                          mission → task → step; queue; state
                  ┌─────────────────────┼─────────────────────┐
C           Nav2 actions          docking actions        fork action
           (lolo_navigation)      (lolo_docking)       (lolo_controller)
                  └──────── velocity requests ────────┐
                                                      ▼
   teleop ──► twist_mux ──► collision monitor ──► lolo_safety gate
                                                      ▼
B        lolo_controller: tricycle drive + steering controller, fork controller
                                   ros2_control
                    ┌──────────────────┴──────────────────┐
A          gz_ros2_control (simulation)        hardware interface (future)
           URDF/Xacro, TF, sensors (lolo_description, lolo_gazebo)
```

### Key decisions

| ID | Decision | Recommendation and reason |
|---|---|---|
| AD-1 | Distribution | Jazzy and Harmonic: installed here and used by Reference 02. Port ideas from the Humble reference. |
| AD-2 | `base_link` | Midpoint of the load-wheel axle. It is the tricycle's kinematic reference and matches the CAD origin. `base_footprint` is its ground projection. |
| AD-3 | Drive control | Evaluate `tricycle_controller` first, since it targets one steered drive wheel. Check its Jazzy interfaces and odometry before committing. Do not substitute a diff-drive plugin. |
| AD-4 | One control path | Use ros2_control for simulation and hardware, swapping only the hardware plugin. |
| AD-5 | Fork joint | Start with one prismatic `fork_lift_joint` for total fork height. Add mast-stage joints after the reeving ratio is known. Verify that Gazebo and the controller handle any mimic joint. |
| AD-6 | Planning | Evaluate Smac Hybrid-A* or State Lattice with MPPI using a model that respects steering limits, including reverse. In-place rotation depends on the unknown steering range. |
| AD-7 | Footprint | Polygon footprint; switch between unloaded and loaded shapes. |
| AD-8 | Velocity chain | Safety gate last before the controller, with command timeouts. Check `Twist` versus `TwistStamped` at every link. |
| AD-9 | TF ownership | One publisher each: `map→odom` (SLAM or AMCL), `odom→base_footprint` (controller or EKF, never both), the rest from `robot_state_publisher`. |
| AD-10 | Web commands | The gateway calls actions and services directly and reports acceptance and results. Add authentication and restricted CORS. Do not expose unrestricted rosbridge access. |
| AD-11 | Safety claim | `lolo_safety` is application-level protection. It is not a certified safety function. A real forklift needs hardware E-stop and rated safety devices; assess ISO 3691-4. |

Proposed TF tree (names only; transforms TBD):

```
map → odom → base_footprint → base_link
    ├── load_wheel_left_link, load_wheel_right_link
    ├── steering_link → drive_wheel_link
    ├── castor_{left,right}_swivel_link → castor_{left,right}_wheel_link
    ├── (mast stage link, TBD) → fork_carriage_link → fork_tip_frame
    └── sensor frames (TBD)
```

For simulation, castors may be simplified to low-friction spheres to improve contact stability.

## 8. Proposed ROS 2 Package Structure [R]

| Package | Verdict | Responsibility and notes | Phase |
|---|---|---|---|
| `lolo_description` | Keep (exists) | URDF/Xacro, meshes, TF, RViz view, ros2_control description tags | 1 |
| `lolo_gazebo` | Keep | Worlds, pallet and rack models, spawn, ROS–Gazebo bridge | 2 |
| `lolo_controller` | Keep | **All** drive, steering, wheel and fork control and feedback; controller config; fork action; future ros2_control hardware interface | 3 |
| `lolo_bringup` | Keep | Top-level launch for simulation and hardware | 3 |
| `lolo_teleop` | Defer | Start with standard joystick and `twist_mux` config in bringup; create when custom code is needed | 3 |
| `lolo_localization` | Keep | AMCL, EKF, map serving | 4 |
| `lolo_slam` | **Consider merging** into `lolo_localization` | Mostly slam_toolbox config. Keeping it separate, as Reference 02 does, is also valid | 4 |
| `lolo_navigation` | Keep | Nav2 config, behaviour trees, routes, keepout and speed zones | 5 |
| `lolo_interfaces` | Keep | Only interfaces that standard packages lack; add them when first used | 3 onward |
| `lolo_safety` | Keep | Velocity gate, protective fields, speed limits tied to fork height and load; begin minimal in phase 3 | 3, 5, 8 |
| `lolo_task_manager` | Keep | **Both** tasks and missions: creation, queue, scheduling, sequencing, feedback, pallet workflows, pause, resume, cancel, recovery, operating state, persistence | 6–7 |
| `lolo_docking` | Keep | Dock database, opennav_docking config, pallet approach | 7 |
| `lolo_perception` | **Possible addition** | Pallet detection and pose estimation, if it grows beyond simple markers | 7 |
| `lolo_web_bridge` | Keep | FastAPI backend and ROS 2 gateway | 8 |
| `lolo_diagnostics` | Defer | Start with `diagnostic_updater` in each component and an aggregator | 8 |

- No `lolo_forklift_controller` and no `lolo_mission_manager`.
- Put the web frontend outside `src/` (for example `web/`), so colcon does not manage it.
- A fleet or traffic manager is out of scope unless multiple robots are required.

**Dependency direction:** `interfaces` and `description` are foundations. Then `controller` → `gazebo` and `bringup`; `localization` → `navigation` → `docking` → `task_manager` → `web_bridge`. Runtime packages should depend on interfaces, not on each other's code. `bringup` sits on top. Keep `description` free of any dependency on `gazebo`, to avoid cycles.

### `lolo_task_manager` internal design

- Separate modules for mission sequencing, scheduling, task execution and state persistence.
- One component owns the active task, so two sources cannot command motion.
- Nav2 does not provide a generic goal pause. A likely design cancels the goal, saves the step and sends it again on resume.
- Define safe pause, cancel and recovery behaviour **per step**. A fork under load or partly inserted must not be treated like ordinary navigation.
- After a restart, require operator confirmation before resuming motion.
- Choose a state machine or BehaviorTree.CPP in the phase 6 design.

## 9. Main System Features

| Feature | Notes |
|---|---|
| Mapping and localization | slam_toolbox for mapping; AMCL or localization mode for operation |
| Warehouse navigation | Waypoints or route graph, keepout and speed zones |
| Obstacle handling | Costmaps, collision monitor, protective fields; include the rear/fork direction and overhangs |
| Fork control | Height command, feedback, limits, homing, fault state |
| Pallet workflow | Approach, pose detection, alignment, insert, lift, verify, retreat, place |
| Task and mission management | Queue, schedule, pause, resume, cancel, recover, report |
| Operating states | Proposed: BOOT, IDLE, MANUAL, AUTONOMOUS, PAUSED, FAULT, ESTOP |
| Web | Live pose and map, fork state, task management, diagnostics, authentication |
| Diagnostics | Sensors, controllers, localization, battery, communications |

## 10. Development Roadmap [R]

Each phase ends with a demonstrable check. No dates are estimated.

| Phase | Work | Exit criteria |
|---|---|---|
| **0. Close inputs and prepare assets** | Answer §12; initialise git with an LFS decision; obtain corrected exports (metres, per-link origins, decimated visuals); agree on frames; confirm mass properties or approved estimates | Signed-off joint and frame table; scale confirmed in RViz |
| **1. Description** | Xacro, install rules, display launch, primitive collisions, inertials | `check_urdf` passes; TF correct; dimensions match; joints move on the correct axes |
| **2. Simulation physics** | Gazebo world, spawn, contacts, sensors | Robot rests stably; no jitter or penetration; sensor frames correct |
| **3. Control** | ros2_control, tricycle drive, fork controller, bringup, teleop, command timeout, minimal safety gate | Straight, arc and reverse tests; odometry error measured against ground truth; fork tracks commands and respects limits; stop works |
| **4. SLAM and localization** | Mapping, saved map, AMCL, EKF if an IMU exists | Repeatable map; measured localization error within an agreed target |
| **5. Navigation** | Nav2 for tricycle kinematics, footprints, reverse, obstacle behaviour | Repeated waypoint runs without collision, loaded and unloaded footprints |
| **6. Task core** | Task and mission model, queue, pause/resume/cancel, interfaces, tested with mock fork and docking servers | State transitions covered by tests, including failures |
| **7. Docking and pallet handling** | Pallet detection, approach, insertion, load attach, full transport mission | Repeated pickup-to-dropoff success with measured alignment error and recovery tests |
| **8. Web, diagnostics, integration** | Gateway, dashboard, aggregation, security, endurance runs | End-to-end mission from the browser; lost-connection behaviour verified |
| **9. Hardware (future)** | Hardware interface, calibration, safety assessment, staged commissioning | Separate approved plan before any motion |

Minimal read-only monitoring can begin after phase 3 if early visibility is useful.

## 11. Technical Risks and Challenges

| ID | Risk | Impact | Mitigation |
|---|---|---|---|
| R1 | Payload stability with unsupported forks (§3.5) | Tipping; invalid requirements | Confirm CAD completeness, centre of mass and rating before payload work |
| R2 | Unreliable mass and inertia | Misleading physics and controller tuning | Weigh parts or obtain assigned materials and a CAD mass report |
| R3 | Drive and steering parts lack assembly placement | Wrong kinematics and odometry | Obtain the full assembly (STEP or Fusion) and joint definitions |
| R4 | DAE scale error and heavy meshes | Wrong size; slow or unstable simulation | Re-export, decimate, use primitive collisions |
| R5 | Over-constrained five-wheel contact | Drive-wheel traction loss, jitter | Confirm suspension and wheel heights; model compliance or simplify |
| R6 | Tricycle navigation with long overhangs | Corner and fork collisions, planner failures | Kinematically correct planner and footprint; early narrow-aisle tests |
| R7 | Pallet insertion accuracy | Failed pickup or damage | Define pallet type and error budget; choose perception from them |
| R8 | Simulating pallet pickup by contact | Unstable physics | Compare friction contact with a detachable-joint approach; state its limits |
| R9 | Sensors blocked by mast, forks or load | Blind zones, especially in reverse | Run a coverage study before fixing sensor poses |
| R10 | Software mistaken for certified safety | Injury | AD-11; no hardware motion without safety review |
| R11 | Web control exposure | Unauthorised motion | Authentication, TLS, network isolation, command limits |
| R12 | Porting from Humble/Fortress | Silent API and plugin differences | Rewrite and test each part on Jazzy |
| R13 | No version control; very large assets | Lost work or unpushable repository | git and a Git LFS or external-asset policy first |

## 12. Missing Information and Open Questions

### Needed before the robot description (blocking)

1. Does the CAD include the whole robot? Are there straddle or support legs that are not exported?
2. Can you provide the full assembly (STEP, or Fusion with joints and part placement)?
3. Which wheels are driven? Is the single steered drive layout correct?
4. What are the steering range, rate and zero direction? Where is the steering axis relative to the wheel?
5. What is the installed drive-wheel height? Do the castors swivel, and is there suspension?
6. How does the mast work: number of stages, chain ratio, fork travel, lowest position and speed?
7. Which direction is "forward"? Is the proposal in §3.2 acceptable?
8. What are the real masses and centre of mass, including the battery? If unavailable, may simulation use clearly labelled estimates?

### Needed by control, navigation and pallet phases

9. Rated payload, load centre and target lift height.
10. Sensor list, models and mounting poses. What are the devices on the mast top and the front corners? *(Still open. Provisional frames were added in Step 05A; see `02_SENSORS.md`.)*
11. Motors, drivers, encoders, gear ratios, fork height sensing, limit switches, compute and communication bus.
12. Speed, acceleration and braking limits.
13. Pallet types and sizes, load types, floor or rack handling.
14. Aisle widths, warehouse layout, docking accuracy target.

### Project scope

15. Single robot or fleet? Is VDA 5050 needed?
16. Frontend framework, users and roles, offline operation, database.
17. Deadlines, team size, target hardware and applicable safety standards.
18. Repository hosting, licence and ownership of the CAD assets.

## 13. Initial Engineering Recommendations

1. Answer blocking questions 1–8. If some cannot be answered, approve a written assumption list so visual and TF work can proceed with TBD values.
2. Put the workspace under version control, after deciding how to store large meshes.
3. Keep the original CAD files unchanged. Produce simulation meshes as separate derived files with a documented, repeatable process.
4. Prefer a re-export with correct units over compensating with URDF scale factors.
5. Use Jazzy and Harmonic, `base_link` on the load-wheel axle, and ros2_control from the first controllable model.
6. Treat payload stability as a requirement to resolve, not a simulation tuning problem.
7. Create packages only when their phase begins.
8. Maintain one specification file for dimensions and joint data, marking each value measured, CAD, derived or estimated.

**Next step, pending approval:** run phase 0. Collect the missing inputs and produce a joint, link and frame specification (for example `docs/ROBOT_SPECIFICATION.md`). Then request approval before changing assets or writing Xacro.
