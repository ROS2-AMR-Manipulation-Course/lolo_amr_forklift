# Step 06: Gazebo (simulation and warehouse)

| Item | Value |
|---|---|
| Date | 2026-12-04 (merge of two documents) |
| Consolidates | `06_SIMULATION.md` (section A) and `06_WAREHOUSE.md` (section B); both are superseded by this file |
| Status | Each section keeps its own status and date; **statuses were not updated by the merge** |
| Numbering | The flow of documents is `01_ROBOT_DESCRIPTION`, `02_SENSORS`, `03_GAZEBO`, `04_ROS2_CONTROL`, `05_TELEOPERATION`, `06_LOCALIZATION`, `07_SLAM`. File numbers are not the step numbers in the titles |
| Related | [Robot description](01_ROBOT_DESCRIPTION.md), [Sensors](02_SENSORS.md), [Project overview](PROJECT_OVERVIEW.md), [System architecture](SYSTEM_ARCHITECTURE.md) |

This file joins two closely related documents. Each is unchanged except that headings are one level deeper and the old title became the title of section A or B. "Part N" in other documents means a Part of **section A**.

| Section | Content |
|---|---|
| [A. Simulation](#a-simulation-former-06_simulationmd) | Gazebo setup, physics, drivetrain, lift, validation and the later updates (namespaces, real-time factor) |
| [B. Warehouse environment](#b-warehouse-environment-former-06_warehousemd) | Layout, assets, worlds and their checks |

## A. Simulation (former `06_SIMULATION.md`)

| Item | Value |
|---|---|
| Date | 2026-12-03 (consolidation) |
| Consolidates | `GAZEBO_SETUP_REPORT.md`, `GAZEBO_PHYSICS_CONFIGURATION.md`, `DRIVETRAIN_PHYSICS_DESIGN.md`, `FORKLIFT_LIFTING_SIMULATION_DESIGN.md`, `STEP_06B_VALIDATION_PLAN.md`, `STEP_06B_VALIDATION_REPORT.md` (superseded by this file) |
| Status | Each part keeps its own status and date. **Statuses were not updated:** some parts predate later work (see the table below) |
| Related | [Project overview](PROJECT_OVERVIEW.md), [System architecture](SYSTEM_ARCHITECTURE.md) |

This file merges closely related documents into one (documentation rule of 2026-12-03). Each part is the original document unchanged except for heading levels (one level deeper) and links (rewritten to this file). No measured value, status or source tag was edited.

| Part | Original file | Title | Status line of that part |
|---|---|---|---|
| [1](#part-1-step-06a-gazebo-harmonic-environment-setup-report) | `GAZEBO_SETUP_REPORT.md` | Step 06A: Gazebo Harmonic Environment Setup Report | World, launch and clock working; **awaiting user review** |
| [2](#part-2-step-06b-gazebo-physics-configuration) | `GAZEBO_PHYSICS_CONFIGURATION.md` | Step 06B: Gazebo Physics Configuration | Design approved 2026-11-30 (decisions 1–5). Partly implemented and tested: see [03_GAZEBO.md](#part-6-step-06b-validation-report) |
| [3](#part-3-step-06b-drivetrain-physics-design) | `DRIVETRAIN_PHYSICS_DESIGN.md` | Step 06B: Drivetrain Physics Design | Design approved 2026-11-30 (decisions 1–5). Partly implemented and tested: see [03_GAZEBO.md](#part-6-step-06b-validation-report) |
| [4](#part-4-step-06b-forklift-lifting-simulation-design) | `FORKLIFT_LIFTING_SIMULATION_DESIGN.md` | Step 06B: Forklift Lifting Simulation Design | Design approved 2026-11-30 (decisions 1–5). Partly implemented and tested: see [03_GAZEBO.md](#part-6-step-06b-validation-report) |
| [5](#part-5-step-06b-validation-plan) | `STEP_06B_VALIDATION_PLAN.md` | Step 06B: Validation Plan | Approved 2026-11-30; H9 corrected (C3); H7 revised with the lift fix (2026-12-01). The mimic message in P1 no longer appears |
| [6](#part-6-step-06b-validation-report) | `STEP_06B_VALIDATION_REPORT.md` | Step 06B: Validation Report | **Step 06B accepted by the user on 2026-12-01.** Lift fix approved and tested the same day; H7 passes. The limits listed below still apply |

### Part 1: Step 06A: Gazebo Harmonic Environment Setup Report

> **Update (2026-11-30):** the warehouse world, pallet and rack described in §4–§6 were replaced. Current worlds and tests: [03_GAZEBO.md](03_GAZEBO.md#part-1-lolo-warehouse-environment-design) §18. This report stays as the Step 06A record; §7 (robot spawning) still applies.

| Item | Value |
|---|---|
| Date | 2026-11-30 |
| Status | World, launch and clock working; **awaiting user review** |
| Robot spawning | **Blocked: the description has no inertial data** (§7) |
| Scope | New package `lolo_gazebo` and documentation. Creating and testing it follows the Step 06A brief, an exception to `CLAUDE.md` for this step; `CLAUDE.md` is unchanged |
| Not done | Robot spawn, ros2_control, drivetrain, sensor simulation, Nav2, SLAM, Step 06B |

The brief names the workspace `lolo_arm_forklift`; it does not exist, so `lolo_amr_forklift` was used. The brief's `STEP_05A_SENSOR_IMPLEMENTATION_REPORT.md` is `02_SENSORS.md`.

#### 1. Software environment

| Item | Found (read-only inspection) |
|---|---|
| OS | Ubuntu 24.04.5 LTS, kernel 7.0.0-44-generic, Wayland session |
| ROS | `ROS_DISTRO=jazzy` |
| RMW (user environment) | `rmw_cyclonedds_cpp` |
| Gazebo | Gazebo Sim 8.15.0 (Harmonic); `GZ_VERSION=harmonic` |
| `gz` first on `PATH` after sourcing ROS | `/opt/ros/jazzy/opt/gz_tools_vendor/bin/gz` |
| Gazebo Classic / Ignition commands | `gazebo`, `gzserver`, `ign`: none on `PATH` |
| GPU | NVIDIA GeForce RTX 4080 SUPER, driver 580.178.04; 20 CPU threads, 31 GB RAM |
| User shell setup | Sources `~/work_ros2/trailobot_ros/install`, sets `ROS_DOMAIN_ID=22`, discovery `SUBNET` |

#### 2. Gazebo Harmonic compatibility

- Gazebo Sim only (`gz sim`). No Classic or Fortress plugins.
- Plugin file and class names match the installed `gz-sim8/worlds/empty.sdf`.
- **Two installations exist:** ROS vendor packages (`/opt/ros/jazzy/opt/gz_*_vendor`) and the `gz-harmonic` system packages (`/usr`, `gz-sim8-cli` 8.15.0). During the server test, the loaded `libgz-sim8` came from the ROS vendor path. A terminal without ROS sourced would use `/usr/bin/gz`. Source ROS in every simulation terminal. Nothing was changed.
- The Gazebo window loaded Qt QML files from `/usr/lib/.../qt5`. The world reported `gz-physics-dartsim-plugin`.

#### 3. Installed dependencies

| Package | Version |
|---|---|
| `ros-jazzy-ros-gz`, `-sim`, `-bridge`, `-image` | 1.0.24 |
| `ros-jazzy-ros-gz-interfaces` | 1.0.24 |
| `ros-jazzy-gz-sim-vendor` | 0.0.13 |
| `ros-jazzy-sdformat-urdf` | 1.0.2 |
| `ros-jazzy-gz-ros2-control` (installed; not used) | 1.2.20 |
| `gz-harmonic` / `gz-sim8-cli` | 1.0.0 / 8.15.0 |
| `xacro`, `robot_state_publisher`, `rviz2`, `tf2_ros` | Present |

Nothing was installed or removed.

#### 4. Package architecture

```text
src/lolo_gazebo/
├── CMakeLists.txt, package.xml, README.md
├── config/        bridge.yaml, simulation.rviz
├── launch/        gazebo.launch.py, simulation.launch.py
├── models/        test_pallet/, storage_rack/
└── worlds/        warehouse.world.sdf
```

```mermaid
flowchart LR
    SIM[simulation.launch.py] --> GZL[gazebo.launch.py]
    SIM -.->|rviz:=true| RV[RViz]
    GZL --> GZ["Gazebo Sim: warehouse world"]
    GZL --> BR[ros_gz_bridge]
    GZ -->|"gz /clock"| BR -->|"ROS /clock"| ROS[ROS 2 nodes]
```

- `models/test_pallet/` replaces the suggested `models/pallets/`: one folder per Gazebo model.
- `lolo_description` is unchanged and not yet a dependency; add it with spawning.
- `SYSTEM_ARCHITECTURE.md` proposed `sim.launch.py` and `spawn.launch.py`. This step uses the brief's names.
- Package creation: only `lolo_gazebo`. `lolo_bringup` was not created or changed (outside the §11 boundary).

#### 5. Warehouse world design

All sizes and positions are **simulation choices**, not a real site.

| Element | Design |
|---|---|
| World name | `lolo_warehouse` |
| Ground | Collision plane; floor appearance 20 × 14 m. Friction left at Gazebo defaults (TBD) |
| Walls | Four, 0.2 m thick, **2.5 m high**, so a future scan at about 1.87 m can see them |
| Racks | Six, 2.7 × 1.0 × 2.5 m, two rows, **3.0 m aisle**, open at floor level; shelves at about 1.36 and 2.26 m |
| Pallets | Five static: three in the pickup area, two under racks |
| Obstacles | Two pillars (2.5 m); two crates (0.3 and 0.5 m), below the top LiDAR height |
| Lighting | Two directional lights, shadows off |
| Spawn area | Green outline, 4 × 3 m, centred (−6, −3) |
| Pickup area | Yellow outline, centred (6, −3) |
| Systems | Physics, UserCommands, SceneBroadcaster. No sensor or contact system |
| Physics | 1 ms step, target real-time factor 1.0 |

Everything is a static box or plane: no mesh files. 20 models; 17 have collision (the ground plane, plus 16 models with 148 boxes).

**Test pallet (placeholder):** 1.2 × 0.8 × 0.144 m, Euro-pallet-like proportions assumed and not checked against a standard. Openings 0.100 m high, from |y| 0.0725 to 0.300 m. A geometric check found no intersection between the LOLO tine volumes (|y| 0.175–0.275 m, 0.010–0.045 m above the floor, from the description) and the pallet collision boxes along the pallet length. This is not an insertion simulation. **Correction (2026-11-30):** the check covered only the tines. The fork carriage's centre bracket protrudes 89 mm in front of the load face and would meet the pallet's centre block, so the pallet cannot seat fully against the load face (see [03_GAZEBO.md](03_GAZEBO.md#part-1-lolo-warehouse-environment-design) §8). The LOLO pallet type is TBD. Pallets have no mass and cannot be lifted.

![Warehouse in Gazebo](images/gazebo/warehouse_gui.png)

#### 6. Launch configuration

| Argument | Default | Meaning |
|---|---|---|
| `world` | warehouse | SDF file |
| `gui` | `true` | `false`: server only |
| `run` | `true` | `false`: paused |
| `verbosity` | `2` | Log level |
| `gz_partition` | `GZ_PARTITION`, else `lolo` | Gazebo Transport partition |
| `rviz` | `false` | `simulation.launch.py`: placeholder view |

- Gazebo starts through `ros_gz_sim/gz_sim.launch.py` with `on_exit_shutdown`.
- The launch adds the package `models` folder to `GZ_SIM_RESOURCE_PATH`.
- **Isolation:** `ROS_DOMAIN_ID` does not separate Gazebo Transport, so the launch sets `GZ_PARTITION`. It does not change the ROS domain; with other ROS projects on domain 22, set an unused domain in LOLO terminals (see package README). `gz` commands need the same partition.

#### 7. Robot spawning readiness

Checked with the installed description at Xacro defaults. The three compared source files matched the installed copies.

| Prerequisite | Result |
|---|---|
| Xacro | Pass |
| `check_urdf` | Pass; one root, `base_footprint`; 21 links, 20 joints |
| Referenced meshes | All 8 exist |
| Sensor frames (Step 05A) | Present; identities and poses provisional |
| **Inertial data** | **Fail: 0 of 21 links** |
| **Gazebo conversion** (`gz sdf -p`) | **Fail: exit 255; 0 links, 0 joints, 0 collisions** |
| Joint limits | Locked joints have zero range; steering and lift have zero effort and velocity |
| Gazebo tags, ros2_control | None (expected) |

The converter reports links with no `<inertial>` block, ignores them and their children, and ends with "A model must have at least one link". **The current robot cannot be spawned.** No inertia was invented, and no spawn configuration was created. The world provides the `/world/lolo_warehouse/create` service, and a spawn area is reserved. Proposed pose: x −6, y −3, z 0, yaw 0; the footprint is inside the green outline, 2.74 m from the nearest object.

Needed before spawning:

| # | Item | Needs your decision? |
|---|---|---|
| 1 | Inertial data per link. Without measurements: **labelled estimates** (design §9). The CAD filename masses must not be used | Yes |
| 2 | Simulation placeholder joint limits (range, effort, velocity, damping) | Yes |
| 3 | Lighter visual meshes. The visual meshes have about 5.2 million triangles (about 270 MB); Gazebo load and frame rate are untested | Yes |
| 4 | Resource path so Gazebo finds `lolo_description` meshes; verify after conversion works | No |
| 5 | Check fixed-joint merging (sensor frames, safety bumper) | No |
| 6 | Verify how the physics engine handles `fork_carriage_joint` mimic, or model the stages another way | Possibly |
| 7 | Wheel and castor contact approach | Yes |

#### 8. ROS–Gazebo integration

| Interface | Status |
|---|---|
| `/clock` (`gz.msgs.Clock` → `rosgraph_msgs/msg/Clock`) | **Configured and verified** (Gazebo to ROS only) |
| Spawn | Not configured (§7) |
| TF | Later: `robot_state_publisher` from the description, with `use_sim_time`; no duplicate TF from the bridge |
| Joint states | Later: from `joint_state_broadcaster` with ros2_control (separate approval) |
| Sensors | Later: needs the sensor system, sensor definitions and bridge entries (see `02_SENSORS.md` §12) |

The Gazebo topics `/clock` and `/world/lolo_warehouse/clock` were both listed while the server ran. The bridge uses `/clock`. No sensor or other data is published to ROS.

#### 9. Validation commands and results

Tests used `ROS_DOMAIN_ID=41`, localhost discovery, and `GZ_IP=127.0.0.1`. Before each launch, the ROS node list and the test Gazebo partition had to be empty. The partition was `lolo_test_s06a`, except in the paused test, which checked the default `lolo`. Launches ran under a time limit.

| Command (shortened) | Result |
|---|---|
| `colcon build --packages-select lolo_gazebo --symlink-install` | Pass |
| `gz sdf -k` on the world and both models (`SDF_PATH` set) | Valid |
| Layout script (collision boxes) | No overlaps between objects; aisle 3.00 m |
| `ros2 launch lolo_gazebo gazebo.launch.py gui:=false verbosity:=3` | World loaded |
| `gz model --list` | All 20 models |
| `gz service -l` | `create`, `remove`, `control`, `set_pose` for `lolo_warehouse` |
| `ros2 node list` / `topic list` | `/lolo_gz_bridge`; `/clock`, `/parameter_events`, `/rosout` |
| `ros2 topic info /clock -v` | 1 publisher, the bridge |
| Two `/clock` echoes | 27.61 s → 31.65 s over 4.05 s of wall time |
| `ros2 topic hz /clock` | About 997 Hz |
| `gz topic -e -t /stats -n 1` | Real-time factor 0.999 (headless); 1.000 with the window and RViz |
| `simulation.launch.py rviz:=true` | Gazebo and RViz started; RViz `use_sim_time` true; its ROS time showed simulation time |
| `simulation.launch.py` (window test) | World rendered; screenshot above |
| `gazebo.launch.py gui:=false run:=false` | Paused at clock 0; advanced after the `control` service unpaused it |

**Screenshots:** captured only from a window whose process ID belonged to the test. The first attempt matched the LOLO RViz window; the second, the "Gazebo Sim" window of the test's GUI process.

**Log messages:**
- `process has died ... exit code -2` for Gazebo: the timed interrupt used to end each test.
- **RViz exit code −11** (segmentation fault) after the interrupt, in the RViz test. It occurred during shutdown; normal window closing was not tested.
- Gazebo window: `libEGL warning: failed to create dri2 screen` and Qt "Binding loop" warnings. The captured frame rendered correctly.

**After the RViz test**, the placeholder RViz layout was changed to hide the side docks. The file parses; the new layout was not viewed.

**Incidents:** the first server test script stopped early (exit 130) while its process-finding helper printed permission errors. Its processes ended at their time limit, confirmed afterwards. The helper was fixed and the test repeated. During the paused test, an unrelated simulation from `rb3_manipulation_ws` started (ROS domain 22, no explicit `GZ_PARTITION`). It was only inspected and left running. The test used a different domain and partition.

Not tested: manual window interaction, long runs, another world file, robot, sensors.

#### 10. Missing dependencies

None for this milestone.

#### 11. Known limitations

- No robot in the world.
- Static pallets; no pallet handling.
- Simple geometry and default friction; not a model of a real warehouse floor.
- RViz shows only a grid and reports a warning status while there is no robot or TF.
- The default Gazebo camera is not tuned to show the whole warehouse.
- Gazebo and RViz startup order is not synchronized.
- Two Gazebo installations (§2).

#### 12. Next implementation milestone (proposal, not approved): Step 06B, spawn the robot

1. Decide the items in §7, starting with labelled inertial estimates.
2. Keep Gazebo-specific tags in a separate file, selected by a Xacro argument, so the display model stays unchanged. Where that file lives (`lolo_description` per the design, or `lolo_gazebo`) needs a decision.
3. Spawn with `ros_gz_sim` and run `robot_state_publisher` with `use_sim_time`.
4. Verify: all links present, rests level without jitter or sinking, frames correct, acceptable load time and real-time factor.

No drive control, ros2_control or sensors in that step unless separately approved. Inertial estimates do not establish payload stability.

#### Files created or modified

| Path | Change |
|---|---|
| `src/lolo_gazebo/` (12 files) | New package |
| `docs/03_GAZEBO.md`, `docs/images/gazebo/warehouse_gui.png` | New |
| `build/`, `install/`, `log/` | Build output for `lolo_gazebo` |

No other source package and no CAD file was changed.

### Part 2: Step 06B: Gazebo Physics Configuration

| Item | Value |
|---|---|
| Date | 2026-11-30 |
| Status | Design approved 2026-11-30 (decisions 1–5). Partly implemented and tested: see [03_GAZEBO.md](#part-6-step-06b-validation-report) |
| Tags | See [03_GAZEBO.md](#part-3-step-06b-drivetrain-physics-design) |

#### 1. Installed components (CONFIRMED)

| Component | Version / state |
|---|---|
| Gazebo Sim | 8.15.0 (Harmonic) |
| gz-physics | 7.8.0; engines: dartsim, bullet, bullet-featherstone, tpe |
| Engine in use | dartsim, ODE collision detector, Dantzig solver (shown by the running warehouse world) |
| `gz_ros2_control` | 1.2.20; plugin library present |
| `ros_gz_sim` `create` | Present |

No Jetty-only or Gazebo Classic feature is used.

#### 2. World and solver settings

| Setting | Current | Proposed | Class | Reason |
|---|---|---|---|---|
| Engine | dartsim (default) | Keep | PROVISIONAL | Default engine; `gz_ros2_control` command path and friction parameters read in its source. Limitation: no mimic constraint |
| Collision detector, solver | ODE, Dantzig (defaults) | Keep; do not set | PROVISIONAL | Change only in response to a measured problem, one at a time |
| `max_step_size` | 0.001 s | Keep | PROVISIONAL | 10 physics steps per 100 Hz control cycle. Halve it only to test sensitivity (P5) |
| `real_time_factor` | 1.0 | Keep | – | A target, not a guarantee |
| Real-time update rate | not set | Not set | – | Gazebo Sim paces from step size and real-time factor |
| Gravity | 0 0 −9.8 | Keep | PROVISIONAL | Existing worlds |
| Contact stiffness / damping (`kp`, `kd`) | not set | Not set | CONFIRMED | Not read by this dartsim integration |
| Restitution | not set (0) | Keep 0 | ESTIMATED | No bouncing |
| Shadows | off | Keep | – | Performance |
| Self-collision | off | Keep off | – | Chassis, mast and carriage shapes overlap by design |

#### 3. Engine behaviour that affects the design (CONFIRMED from source)

| Behaviour | Design response |
|---|---|
| SDF axis `effort` and velocity limits become joint force and velocity limits | Every actuated joint gets finite, non-zero values |
| A velocity command switches the joint to servo mode within those limits | Lift and wheels cannot exceed their effort |
| Velocity control ignores position limits when effort is infinite | Always set finite effort |
| Friction read: `mu`, `mu2`, `slip1`, `slip2`, `fdir1`, per collision; restitution from `bounce` | Use `mu`/`mu2` only at first |
| No mimic constraint in dartsim | Coupling by `gz_ros2_control` |

**Lift fix (2026-12-01):** the simulation model no longer uses a mimic joint, so the mimic limitation and message in §2–§4 no longer apply to it ([validation report §1](#part-6-step-06b-validation-report)).

**Tested later (P3):** the effective friction is the lower of the two surface values. **Also found:** a joint resting on or driven onto a position limit may not leave it, because limit constraints rank above the servo ([validation report](#part-6-step-06b-validation-report) §1 and §3).

#### 4. URDF-to-SDF conversion (probe result)

A **throwaway copy** of the model with dummy inertia and limits was converted with `gz sdf -p` in temporary storage. No project file changed. The dummy values are not proposals.

| Observation | Meaning |
|---|---|
| Conversion succeeds (SDF 1.11) once 7 links have inertia: `base_link`, both load wheels, `steering_link`, `drive_wheel_link`, `mast_inner_link`, `fork_carriage_link` | Inertia is the blocker |
| `base_link` and fixed children merge into `base_footprint` (61 collisions, including castors and bumper) | Contact and odometry names refer to merged links |
| Merged collisions keep names such as `base_footprint_fixed_joint_lump__castor_left_link_collision_49` | Castors stay identifiable |
| A friction tag on `castor_left_link` reached only that merged collision | Per-castor friction works through conversion |
| Sensor and fork reference links remain as SDF frames | No inertia needed on them |
| Mimic is kept on `fork_carriage_joint` | Expect the dartsim mimic message |
| Continuous joints have no effort limit unless given | Add `<limit>` to the drive wheel |
| Mesh URIs become `model://lolo_description/...` | Add `<install>/lolo_description/share` to `GZ_SIM_RESOURCE_PATH` |

Physics behaviour was **not** tested; this probe checked structure only.

#### 5. Parameter summary

| Group | Where it will live |
|---|---|
| Mass and inertia (ESTIMATED) | `lolo_description/config/inertial_estimates.yaml` |
| Joint limits, effort, damping | `lolo_description/config/sim_limits.yaml` |
| Robot friction tags and plugin | `lolo_description/urdf/gazebo.xacro` |
| Floor friction | Explicit `mu` 1.0 on `ground_plane` in the generator (`lolo_gazebo/tools/generate_warehouse.py`) |
| Pallet inertia and friction | Dynamic pallet models in `lolo_gazebo`, via the generator |
| Controller update rate 100 Hz, `position_proportional_gain` 0.1, `hold_joints` true | `lolo_controller/config/controllers_sim.yaml` |
| World physics | Unchanged in the world files |

Existing static pallets and both warehouse worlds keep working; dynamic pallets are **new** models, used first in a new test world `lolo_physics_test.sdf` (flat floor, test pallet, later one rack bay). The only change to existing worlds is the explicit floor friction.

#### 6. Tuning rules

1. Change one value at a time and record before and after.
2. Fix geometry, mass or limit errors before touching solver settings.
3. Do not hide a failure with attach joints, very high friction or unlimited effort.
4. Report any value that differs from the approved one.

#### 7. Performance

The warehouse worlds ran at about real time **without a robot or sensors**. The robot adds 81 collision shapes (counted in the converted probe model) and about 5.2 million visual triangles. Load time, real-time factor and memory with the robot are **UNKNOWN** and measured in test P1. If needed, [R] lighter simulation visual meshes would be derived files, with separate approval.

### Part 3: Step 06B: Drivetrain Physics Design

| Item | Value |
|---|---|
| Date | 2026-11-30 |
| Status | Design approved 2026-11-30 (decisions 1–5). Partly implemented and tested: see [03_GAZEBO.md](#part-6-step-06b-validation-report) |
| Companions | [03_GAZEBO.md](#part-4-step-06b-forklift-lifting-simulation-design) · [03_GAZEBO.md](#part-2-step-06b-gazebo-physics-configuration) · [03_GAZEBO.md](#part-5-step-06b-validation-plan) |

| Tag | Meaning |
|---|---|
| **CONFIRMED** | Read from a project file, installed software or matching upstream source. CAD values are design geometry, **not hardware measurements** |
| **PROVISIONAL** | Interpreted from CAD, or a proposed setting; may be wrong |
| **ESTIMATED** | A chosen simulation number with no measurement behind it. **Needs approval** |
| **UNKNOWN** | No information |

#### 1. Prerequisite verification

| Prerequisite | Record | State |
|---|---|---|
| Step 04 design | Step 05 report §0: approved as the basis for Step 05. The design file's status line still says "awaiting review" | Approved as basis; status line stale |
| Step 05 description | Implemented and tested; you accepted the appearance after revision 4. Report says awaiting review | No explicit sign-off of the whole step |
| Step 05A sensor frames | Implemented; report says awaiting review. Frames carry no mass and no sensor simulation is planned here | Not blocking |
| Step 06A Gazebo setup | Implemented and tested; report says awaiting review | No explicit sign-off |
| Warehouse redesign | Implemented and tested; awaiting review | No explicit sign-off |
| `SYSTEM_ARCHITECTURE.md` | Proposed, not approved | Its controller choices are not yet approved |
| `lolo_controller`, `lolo_bringup` | **Do not exist** | Missing |
| Inertial data | **0 of 21 links** | **Blocking** |
| Joint limits | Steering and lift: zero range, zero effort and velocity | **Blocking** |
| Drive layout, steering range | Not confirmed | Blocking for realism |

**Result: the prerequisites for implementation are incomplete. Work stops after this design.** The brief's workspace `lolo_arm_forklift` does not exist; `lolo_amr_forklift` was used.

##### Re-checked on 2026-11-30 (CONFIRMED)

- Installed Xacro files match the source (6 compared); `check_urdf` passes; 21 links, 20 joints (14 fixed, 3 continuous, 1 revolute, 2 prismatic).
- No `<inertial>`, `<gazebo>`, `<ros2_control>`, transmission or `<dynamics>` elements.
- `gz sdf -p` on the current model: exit 255, **0 links**. The robot cannot spawn.

#### 2. Actual drivetrain configuration

One module at +X that can steer and spin, two wheels on a fixed axle at x = 0, and two castors. Kinematically a **rear-axle-referenced tricycle**. **Not differential drive and not Ackermann.**

```mermaid
flowchart LR
    subgraph AXLE["x = 0 (base reference axle)"]
        LL["load wheel L, y +0.390"]
        LR["load wheel R, y -0.390"]
    end
    subgraph END["drive end"]
        D["steered drive wheel (0.804, 0)"]
        CL["castor L (0.775, +0.3255)"]
        CR["castor R (0.775, -0.3255)"]
    end
    F["fork tips x = -1.264"] --- AXLE --- END
```

| Item | Value | Class |
|---|---|---|
| Drive wheel | Ø210 × 80 mm | CONFIRMED (CAD) |
| Load wheels | Ø200 × 80 mm | CONFIRMED (CAD) |
| Castors | Ø100 × 54 mm, lateral spacing 651 mm | CONFIRMED (CAD) |
| Wheelbase | 0.804 m | PROVISIONAL |
| Load-wheel track | 0.780 m (one wheel modelled, mirrored) | PROVISIONAL |
| Ground plane | All five wheel bottoms at 106.35 mm below `base_link` in the model | PROVISIONAL (drive height inferred) |
| Single wheel at +X is driven **and** steered | Geometry suggests it | PROVISIONAL |
| Load wheels passive, no brake | Assumed | PROVISIONAL |
| Castors swivel / suspension | CAD shows a pivot-like feature and a curved slot | UNKNOWN |
| Steering axis offset from wheel contact (trail) | Assumed zero | UNKNOWN |
| Steering range, rate; motors, gearbox, encoders, brake | – | UNKNOWN |
| Mass, centre of mass, inertia | CAD filename masses look like default steel values and must not be used | UNKNOWN |

#### 3. Joint mapping

| Joint | URDF type, axis | Role | Command | State |
|---|---|---|---|---|
| `steering_joint` | revolute, +Z | Steering | position (rad) | position, velocity |
| `drive_wheel_joint` | continuous, +Y | Traction | velocity (rad/s) | position, velocity |
| `load_wheel_left_joint`, `load_wheel_right_joint` | continuous, +Y | Passive rolling | none | position, velocity |
| `castor_left_joint`, `castor_right_joint` | fixed | Support | none | none |

Positive `steering_joint` is counter-clockwise from above. +X (drive end) is "forward" (PROVISIONAL). **Pallet pickup is reverse motion** (negative `linear.x`).

#### 4. Mass properties (ESTIMATED, approval required)

No usable mass data exists. **These are round numbers chosen only so the simulation can run.** They are not derived from the CAD, not measured, and not taken from any product. Real measurements should replace them.

| Link | Mass kg | CoM in link frame (x, y, z) m | Inertia model | Ixx, Iyy, Izz kg·m² |
|---|---|---|---|---|
| `base_link` (with outer mast, battery) | 500 | 0.45, 0, 0.254 | Box 1.00 × 0.82 × 0.70 | 48.4, 62.1, 69.7 |
| `steering_link` | 30 | 0, 0, 0.075 | Cylinder r 0.22, L 0.15, Z | 0.419, 0.419, 0.726 |
| `drive_wheel_link` | 8 | 0, 0, 0 | Solid cylinder, axis Y | 0.026, 0.044, 0.026 |
| Each load wheel | 8 | 0, 0, 0 | Solid cylinder, axis Y | 0.024, 0.040, 0.024 |
| Each castor | 2 | 0, 0, 0 | Solid sphere r 0.05 | 0.002 each |
| `mast_inner_link` | 60 | −0.03, 0, 0.824 | Box 0.17 × 0.54 × 1.65 | 15.07, 13.76, 1.60 |
| `fork_carriage_link` | 70 | −0.35, 0, 0.124 | Box 0.60 × 0.90 × 0.60 | 6.83, 4.20, 6.83 |
| **Total** | **688** | Combined x 0.338, height 0.378 above floor | | |

Sensor and reference-frame links need no inertia: they are fixed and are kept as frames after conversion (checked with a dummy-value probe).

##### What these estimates imply (calculated, not measured)

Pallet stopped at the centre bracket: its centre is 0.883 m beyond the load-wheel axle.

| Payload | Mast raise h | Load on drive end (drive wheel and castors) | Static tipping over load axle when decelerating in reverse | Lateral limit if castors do not touch |
|---|---|---|---|---|
| 0 | 0 | 289 kg (42 %) | 0.89 g | 0.60 g |
| 0 | 1.0 | 289 kg (42 %) | 0.51 g | 0.34 g |
| 20 kg | 0.8 | 267 kg (38 %) | 0.47 g | 0.38 g |
| 50 kg | 0 | 234 kg (32 %) | 0.68 g | 0.71 g |
| 50 kg | 1.0 | 234 kg (32 %) | 0.33 g | 0.34 g |

With this estimate set, the model would tip statically at about **263 kg** payload. **This is a property of invented numbers, not a capacity of LOLO.** Dynamic effects and slope are ignored.

#### 5. Wheel–ground interaction

| Contact | Collision shape | μ (ESTIMATED) | Test range | Reason |
|---|---|---|---|---|
| Drive wheel | Cylinder r 0.105, w 0.080 (existing) | 0.8 | 0.5–1.0 | Tyre material UNKNOWN |
| Load wheels | Cylinder r 0.100, w 0.080 (existing) | 0.8 | 0.5–1.0 | Same |
| Castors | Sphere r 0.050 (existing) | **0.02** | 0–0.05 | A fixed sphere must slide to imitate a swivel castor |
| Floor | Plane | 1.0, set explicitly | – | [To verify] how dartsim combines the two coefficients |

- **Slip:** no slip compliance and no wheel-slip system at first. dartsim reads `slip1`/`slip2`; add only to match measured behaviour.
- **Contact stiffness and damping:** the dartsim integration of the installed version does not read SDF `kp`/`kd` (CONFIRMED from source), so none are specified.
- **Torsional (scrub) friction** at the steered wheel is not configured; steering effort in simulation will not represent tyre scrub.

##### Five-contact problem

Five rigid contacts at exactly the same height are statically indeterminate. The solver may put little load on the drive wheel.

| Option | Effect | Use |
|---|---|---|
| **A. Castors at nominal height, low friction** | No invented geometry; traction may be erratic | **Start here** (matches design §13) |
| B. Castor collision raised by 2 mm (PROVISIONAL) | Drive wheel always loaded; small rocking; narrower lateral support at the drive end until a castor touches | If acceptance test D4 or D8 fails |
| C. Castor suspension joint | Closest to a sprung castor | Only after the real mechanism is known |

Changing from A to B alters only a simulation collision position, and will be reported.

#### 6. Robot dynamics and stability

- Gravity −9.8 m/s² (current world value). Spawn at z = 0 or at most 5 mm above.
- Wheel spin inertia comes from §4 (about 0.044 and 0.040 kg·m²).
- Joint damping and friction (ESTIMATED, small, for numerical damping only): wheels 0.05 N·m·s/rad; steering 1.0 N·m·s/rad; no Coulomb friction at first.
- Self-collision stays off.

#### 7. Drive control

| Option | Fits geometry? | Decision |
|---|---|---|
| Gazebo diff-drive system | **No** | Rejected |
| Gazebo Ackermann steering system | No: expects steered wheel pairs | Rejected |
| `tricycle_steering_controller` | No: expects two traction wheels on a fixed axle | Rejected |
| **`gz_ros2_control` + `tricycle_controller`** | **Yes**: one wheel with traction and steering, rear-axle reference | **Recommended** |
| Forward command controllers | Joint tests only | Use for the first bring-up check |

Installed: `gz_ros2_control` 1.2.20, `tricycle_controller` 4.42.1, `controller_manager` 4.48.1. **No installation needed.** Not yet run together.

##### Behaviour read from the matching source (CONFIRMED)

| Behaviour | Consequence |
|---|---|
| Subscribes `~/cmd_vel` as `TwistStamped` | Commands must be stamped |
| `v = 0, ω ≠ 0` steers to ±90° and pivots | ±90° steering covers all commands |
| A zero command sets the steering target to 0 | Stopping in a curve straightens the wheel while still moving |
| Wheel speed is reduced when steering error exceeds 30° (to 1 % above 90°) | Response lags during large steering changes |
| Traction limits apply to **wheel speed in rad/s** | Convert from m/s: divide by 0.105 |
| Command timeout default 500 ms | Stops on a silent publisher |

##### Command and joint limits

| Parameter | Value | Class |
|---|---|---|
| `steering_joint` range | ±1.5708 rad | PROVISIONAL (your display preview was ±3.14; ±90° is enough for this controller) |
| Steering rate | 1.0 rad/s | ESTIMATED |
| Steering effort | 150 N·m | ESTIMATED |
| Drive speed | 0.5 m/s = 4.76 rad/s (reverse the same) | ESTIMATED, deliberately slow |
| Drive acceleration / deceleration | 0.3 / 0.5 m/s² = 2.86 / 4.76 rad/s² | ESTIMATED (0.05 g, well inside §4) |
| Drive effort | 100 N·m | ESTIMATED. About 23 N·m accelerates 738 kg at 0.3 m/s²; friction would allow about 193 N·m |

The URDF needs `effort` and `velocity` on every driven joint: the current zeros mean **zero force** in dartsim.

##### `tricycle_controller` configuration (proposed)

`wheelbase: 0.804`, `wheel_radius: 0.105`, `traction_joint_name: drive_wheel_joint`, `steering_joint_name: steering_joint`, `odom_frame_id: odom`, `base_frame_id: base_footprint`, `enable_odom_tf: true`, `open_loop: false`, `cmd_vel_timeout: 500`, limits as above, covariances left to be measured. `base_footprint` is on the load-wheel axle, as the kinematics require.

#### 8. Integration architecture

```mermaid
flowchart LR
    CMD["test script / teleop<br/>TwistStamped"] --> TC["tricycle_controller"]
    TC -->|"steering position"| CM["controller_manager<br/>(inside Gazebo)"]
    TC -->|"wheel velocity"| CM
    CM <--> HW["gz_ros2_control/GazeboSimSystem"]
    HW <--> PH["Gazebo physics (dartsim)"]
    CM --> JSB["joint_state_broadcaster"] --> RSP["robot_state_publisher"] --> TF["/tf"]
    TC -->|"odom, odom to base_footprint"| TF
    PH -.->|"ground truth, test only, no TF"| GT["/ground_truth/odom"]
```

| File (new unless noted) | Package | Content |
|---|---|---|
| `config/inertial_estimates.yaml` | `lolo_description` | §4, each entry marked ESTIMATE |
| `config/sim_limits.yaml` | `lolo_description` | Joint limits, effort, damping, friction |
| `urdf/inertials.xacro` | `lolo_description` | Inertial macros reading the YAML |
| `urdf/ros2_control.xacro` | `lolo_description` | Hardware plugin and joint interfaces |
| `urdf/gazebo.xacro` | `lolo_description` | Friction tags, `gz_ros2_control` plugin |
| existing Xacro, `package.xml` | `lolo_description` | Include the above behind `use_sim:=false` by default; `controllers_file` argument. Display model unchanged |
| `config/controllers_sim.yaml`, `launch/controllers.launch.py`, package files | **`lolo_controller` (new package)** | Controllers and spawners |
| `launch/robot_sim.launch.py` | `lolo_gazebo` | World, `robot_state_publisher` (`use_sim_time`), spawn at home (−9.75, −6.75), controllers, resource path |

`lolo_bringup` is not needed for this step. All motion control stays in `lolo_controller`. The command topic is **not** a safety path; no safety function is created.

#### 9. Open questions and risks

| # | Question or risk | Effect |
|---|---|---|
| Q1 | Measured masses or centre of mass? Otherwise approve §4 | Spawning and all dynamics |
| Q2 | Is the +X wheel driven and steered; are load wheels passive; do castors swivel? | Model validity |
| Q3 | Real steering range and offset | Turning, aisle estimate, odometry |
| R1 | Five contacts may unload the drive wheel | Traction (options in §5) |
| R2 | `tricycle_controller` straightens steering on stop | Braking path differs from a held-angle stop |
| R3 | Visual meshes about 5.2 million triangles | Load time and real-time factor; measure before decimating (needs approval) |
| R4 | Simulation tuning on estimates may not transfer to hardware | Do not reuse gains or limits on a real robot |

#### Sources

Matching tags, read on 2026-11-30: [gz_ros2_control 1.2.20](https://github.com/ros-controls/gz_ros2_control/tree/1.2.20) (`gz_system.cpp`, `doc/index.rst`) · [ros2_controllers 4.42.1, tricycle_controller](https://github.com/ros-controls/ros2_controllers/tree/4.42.1/tricycle_controller) · [gz-physics 7.8.0 dartsim](https://github.com/gazebosim/gz-physics/tree/gz-physics7_7.8.0/dartsim/src) · [gz-sim 8.15.0 Physics system](https://github.com/gazebosim/gz-sim/blob/gz-sim8_8.15.0/src/systems/physics/Physics.cc). Source was read; installed binaries are assumed to match their version numbers.

### Part 4: Step 06B: Forklift Lifting Simulation Design

| Item | Value |
|---|---|
| Date | 2026-11-30 |
| Status | Design approved 2026-11-30 (decisions 1–5). Partly implemented and tested: see [03_GAZEBO.md](#part-6-step-06b-validation-report) |
| Tags and prerequisites | See [03_GAZEBO.md](#part-3-step-06b-drivetrain-physics-design) |

#### 1. Actual mechanism

| Item | Finding | Class |
|---|---|---|
| Outer mast and two cylinder barrels | Fixed, part of `base_link` | CONFIRMED (CAD geometry) |
| Inner mast | Moving stage with two rods, sheaves and chains | CONFIRMED geometry; function PROVISIONAL |
| Fork carriage with two tines | Moves on rollers inside the inner mast | PROVISIONAL |
| Two-stage mast with 2:1 chain: carriage rises 2h when the inner mast rises h | Strong geometric evidence | PROVISIONAL |
| Tilt, reach, side shift | None found | UNKNOWN |
| Lift travel, speed, force, actuator type, sensing | – | UNKNOWN |
| Tine | 1.070 m long, 0.100 wide, 0.035 thick, flat top, tapered underside; inner gap 0.350 | CONFIRMED (CAD) |
| Centre bracket | Protrudes 89 mm past the load face, 0.062–0.183 m above floor when lowered | CONFIRMED (CAD); function UNKNOWN |
| Lowered tine | 0.010–0.045 m above floor | PROVISIONAL |

```mermaid
flowchart TB
    B["base_link<br/>(outer mast, barrels)"] -->|"mast_lift_joint (prismatic, +Z) = h"| I["mast_inner_link"]
    I -->|"fork_carriage_joint (prismatic, +Z)<br/>mimic: 1.0 x h"| C["fork_carriage_link"]
    C --> H["fork_heel_frame"]
    C --> T["fork_tip_frame"]
```

**Fork height:** tine top above floor = 0.045 + 2·h (metres).

##### Decision needed: linked or independent stages

The design model links the stages (mimic). Since Step 05 revision 2, the **display** launch defaults to independent sliders, after your note that the forks have two stages. A two-stage mast can still be mechanically linked.

| Option | Consequence |
|---|---|
| **Linked (recommended)** | One command `h`; matches the CAD chain geometry |
| Independent | Two actuators and commands; can show poses a chain mechanism cannot reach. Choose only if the real robot has two separately driven stages |

#### 2. Joint configuration (proposed)

| Property | `mast_lift_joint` | `fork_carriage_joint` | Class |
|---|---|---|---|
| Axis, positive | +Z, up | +Z, up | CONFIRMED (model) |
| Lower limit | 0 | 0 | PROVISIONAL (exported pose assumed lowest) |
| Upper limit | **1.0 m** | 1.0 m (forks 2.0 m) | PROVISIONAL: your earlier "max 1.0" display value, **read as per stage; please confirm** |
| Velocity limit | 0.05 m/s | 0.075 m/s (headroom for the follower) | ESTIMATED |
| Commanded speed / acceleration | 0.05 m/s, 0.10 m/s² (forks 0.10 m/s) | follows | ESTIMATED |
| Effort limit | 3000 N | 2000 N | ESTIMATED |
| Damping | 200 N·s/m | 200 N·s/m | ESTIMATED, numerical |
| Friction | 0 at first | 0 | ESTIMATED |

The rough CAD bound of about 1.19 m per stage ignores stops and seals. **It is not a limit.**

##### Why effort limits matter

In the installed physics engine, a velocity command drives the joint as a servo **within the joint's force limits** (CONFIRMED, source). Unlimited effort would lift any weight, and zero effort moves nothing. With the mass estimates:

| Case | Static force, mast joint | Static force, carriage joint |
|---|---|---|
| No payload | 1275 N | 687 N |
| 50 kg payload | 1766 N | 1177 N |
| Stalls (static) at the proposed effort | about 176 kg | about 134 kg |

**Correction (tested):** the expectation that the simulated lift fails above about 134 kg is **wrong**. An overloaded carriage slides to its hard stop, which then carries the load. See [validation report §1](#part-6-step-06b-validation-report). No force value here is a rating.

**Lift fix (approved 2026-12-01), replaces the mimic coupling in §3 for the simulation:** both lift joints have a position command, and `fork_controller` commands and checks both (carriage following-error limit 0.015 m). The mechanical design stays linked: goals must give both joints the same positions. Sections 1–3 below show the original design where they mention mimic. See [validation report §1](#part-6-step-06b-validation-report).

**Approved changes (C1, C2):** physics stops −0.005 to 1.005 m; commanded travel 0–1.0 m with command limits enforced.

**Force realism:** the model uses two joints in series. A real 2:1 chain puts a different force on the cylinders (inner mast plus twice the carriage load). Do not size actuators from simulated joint forces.

#### 3. Actuator simulation

| Item | Design |
|---|---|
| Hardware plugin | `gz_ros2_control/GazeboSimSystem` |
| `mast_lift_joint` | Command: position. State: position, velocity, effort |
| `fork_carriage_joint` | **No command.** State: position, velocity, effort. Coupled through URDF `<mimic>` |
| Controller | `joint_trajectory_controller` for `mast_lift_joint` only, named `fork_controller`, in `lolo_controller` |
| Why trajectory control | Bounded speed and acceleration, a goal action, tolerance checks and cancel. A forward position command would jump toward the target at the joint limit speed |

`fork_supervisor`, homing and interlocks are later work.

##### How the position and mimic coupling really work (CONFIRMED, source)

- A position command becomes a **velocity command**: gain × error × update rate. With gain 0.1 and 100 Hz, the time constant is about 0.1 s: about 5 mm lag per stage at 0.05 m/s.
- The mimic joint is also driven by a velocity command that corrects its error each cycle.
- **The default engine (dartsim 7.8.0) has no mimic constraint.** The converted SDF keeps the mimic element, so Gazebo is expected to print "physics engine does not support mimic constraints". The coupling exists **only through the controller plugin**.

| Consequence | Mitigation |
|---|---|
| Without active ros2_control, the stages are not linked | Always test with the plugin loaded; hold-joints stays enabled |
| Under load, one stage can lag or stall while the other moves, unlike a chain | Acceptance test F8 measures the stage difference |
| Fallback if F8 fails | (1) command both joints together from the trajectory controller, or (2) test the Bullet-Featherstone engine, which contains mimic support. Either needs your approval |

```mermaid
flowchart LR
    G["goal h"] --> JTC["fork_controller<br/>(trajectory)"] -->|"position"| P["gz_ros2_control"]
    P -->|"velocity servo, effort limit"| J1["mast_lift_joint"]
    J1 -.->|"measured position"| P
    P -->|"mimic velocity servo, effort limit"| J2["fork_carriage_joint"]
    J1 & J2 -->|"joint states"| JSB["joint_state_broadcaster"]
```

#### 4. Payload interaction

**Physical contact only. No attach or fixed joint, no teleporting.** An attachment would hide insertion errors, slip and instability. If contact lifting proves unstable, that result is reported, and any attachment needs separate approval.

##### Dynamic test pallets (new models, ESTIMATED mass)

| Model | Mass | Inertia kg·m² (Ixx, Iyy, Izz) | Use |
|---|---|---|---|
| `pallet_dynamic_empty` | 20 kg | 1.10, 2.44, 3.47 (solid-box approximation) | First pickup test |
| `pallet_dynamic_loaded` | 50 kg total | Pallet plus a 30 kg cargo box at its own centre (2.38, 4.32, 4.90) | Payload test |

These are **test cases, not a load capacity**. Collision geometry is the existing pallet's boxes. Cargo is rigidly part of the pallet and cannot shift.

##### Contact values (ESTIMATED)

| Pair | μ | Sweep |
|---|---|---|
| Tine on pallet wood | 0.35 | 0.2–0.6 |
| Pallet on floor | 0.6 | 0.4–0.8 |
| Pallet on rack beam | 0.4 | 0.3–0.6 |

dartsim applies friction per collision shape, but how it **combines** two surfaces must be verified (physics test P3). `fork_carriage_link` friction applies to all its collision shapes.

##### Insertion and lift geometry (calculated from model geometry)

The pallet opening is limited by the cross boards to **0.100 m** above the pallet bottom. This corrects the 0.122 m figure in the earlier warehouse design.

| Case | Tine top window for insertion | h window | h for 50 mm clearance |
|---|---|---|---|
| Floor pallet | 0.045–0.100 m (55 mm above lowered tine) | 0.000–0.027 | 0.053 |
| Rack level 1 (beam 1.40 m) | 1.435–1.500 m | **0.695–0.727** (32 mm wide) | 0.753 |

- Sideways: about ±25 mm before a tine touches a block (0.100 m inner, 0.025 m outer).
- The pallet stops at the bracket, **89 mm** short of the load face.

##### Support finding: small margin with the bracket

With the pallet stopped at the bracket, the tines reach 0.981 m into the 1.2 m pallet and touch **only two of the three cross boards**.

| Quantity | Value |
|---|---|
| Support ends | 0.6725 m from the pallet's near face (middle cross board) |
| Pallet centre | 0.600 m |
| **Margin** | **72.5 mm** |

A load centred more than 72 mm toward the far end would tip off the tines. Under acceleration, a rigid load would rock off above about 0.48 g, 0.24 g or 0.16 g for a combined centre 0.15, 0.30 or 0.45 m above the tine top. This assumes enough friction to prevent sliding first; with μ 0.35, sliding limits horizontal force to about 0.35 g. If the pallet could seat fully, the tines would only reach 15 mm onto the third board.

This depends on the placeholder pallet design and the unexplained bracket. The robot and pallet are **not** changed without your approval.

##### Collision risk at the tine tips

The tapered tips are mesh collisions (`fork_tine_tip.stl`); everything else is boxes. Mesh-to-box contact may be less stable. Test F9 checks it. A box replacement would change `lolo_description` collision geometry and is **not** proposed unless the test fails.

#### 5. Stability during lifting and movement

- Tipping figures from the mass estimates are in the drivetrain design §4. They are not safety limits.
- While raised more than 0.1 m, test speeds are limited to 0.2 m/s and 0.2 m/s² by the **test script**. This is not a safety interlock; none is implemented.
- Level 1 with a payload raises the load to about 1.55 m. Test it last, and only after floor tests pass.

#### 6. Unresolved

| # | Question |
|---|---|
| L1 | Linked or independent stages? |
| L2 | Is "1.0" the per-stage maximum (forks 2.0 m)? Real travel? |
| L3 | What is the centre bracket? Should a pallet seat against it? |
| L4 | Real actuator type (hydraulic or electric), speed and sensing |
| L5 | Real pallet and payload dimensions and masses |

A position-controlled simulated lift does not prove that the real lift can be controlled that way.

### Part 5: Step 06B: Validation Plan

| Item | Value |
|---|---|
| Date | 2026-11-30 |
| Status | Approved 2026-11-30; H9 corrected (C3); H7 revised with the lift fix (2026-12-01). The mimic message in P1 no longer appears |
| Thresholds | All acceptance values are PROPOSED simulation criteria. They are not robot or safety requirements |

#### 1. Rules

- Isolation: unused `ROS_DOMAIN_ID` (checked empty), unique `GZ_PARTITION`, localhost; stop only the test's own processes. Give `gz` queries at least 15 s.
- All nodes use simulation time. One `/clock` publisher.
- **Ground truth:** the robot and pallet poses from Gazebo, never the controller's odometry. A test-only ground-truth topic publishes no TF.
- Record commands, logs, values and pass/fail in `03_GAZEBO.md` (created in Phase 7). Proposed and actual results stay separate.
- A failed gate stops the sequence. Report it before changing an approved value.

#### 2. Stages

```mermaid
flowchart LR
    P["P: spawn and standing"] --> D["D: drive"] --> F["F: lift, no load"] --> H["H: pallet handling"]
```

#### 3. P: Model and standing

| ID | Test | Accept when |
|---|---|---|
| P0 | Static: Xacro for display and sim, `check_urdf`, `gz sdf -p`; display launch unchanged | Both pass; all moving links present; display model output unchanged |
| P1 | Spawn at home on the warehouse floor; record load time, real-time factor, memory | Spawns without errors other than the expected mimic message; values recorded (RTF target ≥ 0.9) |
| P2 | Stand 60 s | After 5 s: position drift < 5 mm, yaw < 0.5°, roll and pitch < 0.5°, height change < 3 mm, no visible jitter |
| P3 | Friction combination: slide a test block with known μ values | Effective coefficient identified and documented |
| P4 | Joint states, TF and controllers | All controllers active; one `/joint_states` source; TF connected from `odom` to fork frames |
| P5 | Repeat P2 with a 0.5 ms step | No qualitative difference |

#### 4. D: Drivetrain

| ID | Brief item | Test | Accept when |
|---|---|---|---|
| D1 | 1 | Joint check with wheels lifted or held: steering ±90°, wheel direction | Signs match the joint table; final error < 2° |
| D2 | 2 | Stability while holding zero command | As P2 |
| D3 | 3 | Forward 2 m at 0.3 m/s | Ground-truth distance within 5 % of command; lateral drift < 0.05 m |
| D4 | 3 | Reverse 2 m | Same; drive wheel does not lose traction |
| D5 | 4 | Constant arcs both directions at R = 2.0 m | Radius within 10 % |
| D6 | 4 | Pivot in place (`v` = 0) | Rotation about the load-axle midpoint within 0.10 m |
| D7 | 5 | Step command to 0.5 m/s, then stop | Acceleration within limits; stop distance recorded and within 20 % of v²/2a; steering behaviour during stop recorded |
| D8 | 6 | Slip: compare wheel-based and ground-truth travel in D3–D7 | Straight-line slip < 5 %; no sustained vibration |
| D9 | – | Command timeout: stop publishing while moving | Starts stopping within 0.6 s of the last command |
| D10 | – | Odometry error over a square path | Recorded; no pass threshold yet |

If D4 or D8 fails from low drive-wheel load, report, then try castor option B (2 mm).

#### 5. F: Lift mechanism, no load

| ID | Brief item | Test | Accept when |
|---|---|---|---|
| F1 | 1 | Lowest position at start | h = 0 ± 2 mm; tine top 0.045 ± 0.003 m |
| F2 | 2 | Raise to h = 0.2 m | Reaches goal ± 5 mm; speed ≤ limit + 10 % |
| F3 | 3 | Stop at intermediate height (cancel mid-motion) | Stops and holds; drift < 3 mm in 60 s |
| F4 | 4 | Maximum permitted height h = 1.0 m | Tine top 2.045 ± 0.01 m |
| F5 | 5 | Lower to 0 | Returns ± 3 mm without bouncing |
| F6 | 6 | Command beyond limits (−0.1, 1.2) | Joint stays within limits; behaviour recorded |
| F7 | 6 | Feedback: joint states against ground-truth fork pose | Agree within 5 mm |
| F8 | – | Stage coupling throughout F2–F5 and H tests | \|carriage − mast\| < 5 mm |

#### 6. H: Pallet handling

| ID | Brief item | Test | Accept when |
|---|---|---|---|
| H1 | 7 | Insert into the empty floor pallet at h = 0.01 | Pallet moves < 10 mm before bracket contact; stops about 89 mm from the load face |
| H2 | 7 | Insertion with 20 mm and 30 mm sideways offsets | 20 mm enters; 30 mm makes tine contact (negative test) |
| H3 | 8 | Lift the empty pallet (20 kg) to 50 mm clearance and hold 30 s | Pallet leaves the floor; slides < 5 mm relative to the forks; tilt < 2° |
| H4 | 8 | Lift the loaded pallet (50 kg) | As H3; effort feedback consistent with the static calculation ± 20 % (sign and meaning of effort verified first) |
| H5 | 9 | Drive loaded at 0.2 m/s: straight, reverse, gentle arc, stop | Pallet slides < 20 mm; tilt < 3°; no wheel lifts |
| H6 | 9 | Loaded lift to h = 0.8 and lower, stationary | Stable; stage coupling holds |
| H7 | 8 | Effort ceiling: payload above the carriage stall value (expectation revised with the lift fix, 2026-12-01) | Goals abort; carriage stays off its hard stop; both stages work again without a restart (negative test) |
| H8 | – | Place on floor and withdraw | Pallet moves < 10 mm during withdrawal |
| H9 | – | Off-centre cargo toward the far end: 100 mm and 150 mm (corrected, approved C3) | Support margin 72.5 mm. Combined centre moves 60 mm: expected to stay. 90 mm: expected to tip off |
| H10 | – | Rack level 1 insert, lift, place (last; only after H1–H8) | h window 0.695–0.727 met; no rack collision |

`F9` (tine-tip mesh contact) is checked inside H1: no jitter, tunnelling or sudden forces.

H7 uses a payload mass created for this test only. Tipping is **not** tested deliberately by overload; the analytic value stays a property of the estimates.

#### 7. What passing will not show

Real load capacity or tipping safety; real drive, brake or hydraulic behaviour; tyre or floor friction; sensor performance; any certified safety function. Results based on ESTIMATED masses apply only to those estimates.

#### 8. Actual results

Actual results are in [03_GAZEBO.md](#part-6-step-06b-validation-report). Evidence gathered during design (static checks, source reading, a structure-only conversion probe and hand calculations) is recorded in the design documents.

### Part 6: Step 06B: Validation Report

| Item | Value |
|---|---|
| Date | 2026-11-30; lift fix and retests 2026-12-01 |
| Status | **Step 06B accepted by the user on 2026-12-01.** Lift fix approved and tested the same day; H7 passes. The limits listed below still apply |
| Plan | [03_GAZEBO.md](#part-5-step-06b-validation-plan) |
| Conditions | Gazebo 8.15.0, ROS 2 Jazzy, own ROS domain and Gazebo partition. Headless unless stated. Ground truth from Gazebo poses |

All results are **simulation results with ESTIMATED mass, friction and limits**. They say nothing about the real robot's performance, stability or load capacity.

![Robot holding the 50 kg test pallet in the warehouse](images/gazebo/robot_lifting_pallet.png)

#### 1. Read this first: lift overload fault and its fix

**Fault found on 2026-11-30 (original design, carriage copying the mast through a mimic).** With a 150 kg pallet the goal still reported success: at goal 0.2 m the carriage was pushed to its hard stop (−0.005 m), the pallet rose 140 mm on the mast alone, and the carriage stayed stuck until the simulation was restarted.

**Fix (approved 2026-12-01):**

| Item | Change |
|---|---|
| Simulation model | No mimic; `fork_carriage_joint` has its own position command, limited to 0–1.0 m. The display model keeps the mimic |
| `fork_controller` | Commands and checks both lift joints. **Every goal must name both joints with the same positions** |
| Carriage following-error limit | **0.015 m** (new). Mast unchanged at 0.05 m; goal tolerance 0.005 m for both |
| H7 test | Now pass/fail: goals must abort, the carriage must stay off its stop, and both stages must work again without a restart |

**Retest results**

| Load | Result |
|---|---|
| 130 kg | Lifts normally to 0.2 m (pallet bottom 345 mm) |
| 136 kg, 140 kg | Goals abort (−4); pallet stays on the floor; carriage not on its stop; unchanged after 40 s more; recovers without restart |
| 150 kg (twice in separate runs) | Same. Stage difference after abort up to 25 mm. A normal 20 kg pickup worked afterwards |

130, 136 and 140 kg used temporary pallet models (the 150 kg model with the mass changed, inertia not rescaled). The simulated carriage limit is calculated at about 134 kg. **None of these values is a load capacity.**

**What the fix does not cover**

- The controller checks only **while a goal is running**. A heavy load added to raised forks that are only holding position was not tested and could still push the carriage down.
- The controller does not force the two positions in a goal to be equal.
- After an abort the stages can stay apart. Nothing lowers the forks automatically: send a new goal (both joints) to lower them.
- This is simulation behaviour, not an overload protection or safety function.

#### 2. Implemented

| Package | Change |
|---|---|
| `lolo_description` | `config/inertial_estimates.yaml`, `config/sim_limits.yaml`, `urdf/sim_properties.xacro`, `urdf/ros2_control.xacro`, `urdf/gazebo.xacro`; arguments `use_sim` (default false) and `controllers_file`; inertia, limits and damping behind `use_sim`; `config` installed |
| `lolo_controller` (**new**) | `config/controllers_sim.yaml`, `launch/controllers.launch.py`, package files, README |
| `lolo_gazebo` | `launch/robot_sim.launch.py`, `tools/validate_physics.py`, `worlds/lolo_physics_test.sdf`, five movable test pallets, generator, `CMakeLists.txt`, `package.xml`, README |
| Existing worlds and models | Only friction added: floor 1.0 in both warehouse worlds, 0.4 on rack beams |

No software was installed. No file in `meshes/` was changed in Step 06B (the later colour correction is in the [Step 05 report](01_ROBOT_DESCRIPTION.md#part-2-step-05--urdfxacro-implementation-and-rviz-visualization)). With `use_sim:=false` the display model output is identical to before.

#### 3. Approved changes made during testing

Section 1 describes the later lift fix.

The first lift test failed: with the lower limit at 0, the mast never moved. DART 6.13.2 `JointConstraint::update()` applies one constraint per joint and step, ranking position and velocity limits above the servo motor. The likely path is that gravity keeps the limit constraint in priority. The source was read; the solver was not instrumented. A margin fixed it in tests on temporary model copies.

| # | Change (approved 2026-11-30) |
|---|---|
| C1 | Physics hard stops of both lift joints: −0.005 to 1.005 m. Commanded travel stays 0–1.0 m. The 5 mm is numerical, not lift travel |
| C2 | `mast_lift_joint` command limits 0–1.0 m and `enforce_command_limits: true` |
| C3 | H9 uses 100 mm and 150 mm cargo offsets. The original 100 mm "tip off" expectation was a calculation error (combined centre moves only 60 mm) |

The 5 mm margin protects only while a joint does not reach its stop. The mast is kept off it by C2. The carriage had no command in the original design, which allowed the fault in §1; it now has the same command limits.

With C2 the log shows throttled "Command ... out of limits" messages for `steering_joint` while it is turning. In the two messages inspected, the limited value equals the command, and the repeated drive tests are practically unchanged. The cause of the message was not investigated.

#### 4. Model and standing

**After the lift fix, rerun and passed (headless, isolated):** P2, P4, D3, D4, F1–F6, F8, H1–H10. F8 largest stage difference without load: 0.48 mm. Measured values match the tables below to within rounding, except H7 (§1). The mimic error message no longer appears. **Not rerun after the fix:** P0 world checks, P1, P3, P5, D1, D5–D11, and any run with the Gazebo window.

| ID | Result | Evidence |
|---|---|---|
| P0 | **Pass** | `check_urdf` passes; simulation model converts (7 links, 0 before); mass 688 kg; inertias valid; three worlds valid |
| P1 | **Pass** | Small warehouse, headless: all controllers active 11.1 s after launch; real-time factor mean 0.981, minimum 0.729; about 518 MB. Only expected error: the mimic message |
| P1 with window | Recorded | Real-time factor mean 0.989, minimum 0.473 while holding a pallet. Memory about 3.7 GB (measured in an earlier windowed run of the same world) |
| P2 / D2 | **Pass** | 60 s: drift 0.00 mm, tilt 0.000°, no height change |
| P3 | **Pass** | Seven friction pairs: the effective value is **the lower of the two surfaces** in every case (temporary world) |
| P4 | **Pass** | Controllers active; one `/joint_states` and `/clock` publisher; `odom` to `fork_tip_frame` connected |
| P5 | **Pass** | 0.5 ms step: P2, D3, D5, F2, F5, H4–H6, H8 give practically the same results |

#### 5. Drivetrain (after C2)

| ID | Result | Measured |
|---|---|---|
| D1 | **Pass** | Directions correct; steering +90.0° and −90.0°. Done on the floor, not with wheels lifted |
| D3 / D4 | **Pass** | 2 m forward 2.001 m, reverse 1.998 m; lateral under 0.5 mm; slip 0.00 % |
| D5 | **Pass** | Commanded R 2.00 m: 2.080 m left, 2.045 m right; slip about 1.1 % |
| D6 | **Pass** | 87° pivot, base point moved at most 22 mm; yaw rate 0.189 of 0.200 rad/s |
| D7 | **Pass** | 0.500 m/s; acceleration 0.300–0.301 m/s²; stop 0.251–0.252 m (calculated 0.250) |
| D7 curved (D11) | Recorded | From 0.4 m/s, R 2 m: steering 21.9° → 0° on stop; travel 0.197 m; 6 mm sideways (10 mm if the arc were held); heading +2.5° |
| D8 | **Pass** | Slip at most about 1.1 % in D3–D5; no vibration |
| D9 | **Pass** | Wheel below 90 % speed 0.57 s after the last command |
| D10 | Recorded | Square with four pivots: **odometry error 383 mm and 21.4°** (410 mm and 22.9° before C2) |

- The five-contact problem caused no measurable traction loss on a flat floor. Castors stay at nominal height (option A). Wheel loads were not measured.
- D10: pivot slip is a likely cause (D6 turns about 5 % slower than commanded) but was **not isolated**. Do not rely on wheel odometry alone.

#### 6. Lift without load

| ID | Result | Measured |
|---|---|---|
| F1 | **Pass** | Mast 0.00 mm; tine top 45.0 mm |
| F2 | **Pass** | 0.2000 m; tine top 0.4450 m; peak mast speed 0.044 m/s |
| F3 | **Pass** | Cancelled at 0.341 m; drift 0.00 mm in 60 s |
| F4 | **Pass** | 1.0000 m; tine top 2.0450 m; no robot tilt |
| F5 | **Pass** | Returned to 0.0000 m |
| F6 | **Pass** | −0.1 and 1.2: goal aborted (−4); mast stayed at 0.0000 and 1.0000 |
| F7 | **Pass** | Joint feedback and Gazebo fork pose agree. Both come from the same physics model, so this does not test sensor accuracy |
| F8 | **Pass** | Stage difference at most 0.45 mm up to 50 kg (original); 0.48 mm in the no-load retest. During overload see §1 |

#### 7. Pallet handling (physical contact only, no attach joint)

| ID | Result | Measured |
|---|---|---|
| H1 / F9 | **Pass** | Pallet did not move during insertion; bracket touches at 89.4 mm from the load face; no tine-tip jitter |
| H2 | **Pass** | ±20 mm offset enters freely; ±30 mm touches (pallet moved 5.4 mm) |
| H3 | **Pass** | 20 kg lifted 50.0 mm; 30 s: no slide or tilt; effort 1470 / 882 N (calculated 1472 / 883) |
| H4 | **Pass** | 50 kg: effort 1764 / 1176 N (calculated 1766 / 1177) |
| H5 | **Pass** | Straight and arcs at 0.2 m/s: slide 0.06 mm; pallet tilt 0.001° |
| H6 | **Pass** | Loaded to 0.8 m and back: no slide or tilt |
| H7 | **Pass** after the fix | Failed in the original design. See §1 |
| H8 | **Pass** | Set down and withdrawn: 0.00 mm movement (20 and 50 kg) |
| H9 | **Pass** | Fresh start. Centre 60 mm off: level. 90 mm off: tips, 4.24° |
| H10 | **Pass** | Rack level 1, 50 kg: insert, lift 50 mm, place, withdraw; pallet moved 0.00 mm |

Pallet tests were run once or twice each, from positions set by the script with good alignment. They do not test approach accuracy.

#### 8. Test script corrections

| Problem | Effect | Fix |
|---|---|---|
| Insertion braked too late (about 25 mm overshoot) | The bracket pushed the pallet about 20 mm (9 mm at rack speed). Early H1 and H2 measurements did not include braking | Brake earlier; measure the whole motion. H1–H4, H7, H9, H10 rerun |
| H9 run right after H7 (original design) | Pallet never lifted (stuck carriage), so a "pass" was meaningless | H9 now requires a real lift. After the lift fix no restart is needed |
| Windowed warehouse demo at the home pose | The script placed the pallet inside the west wall; failed pickup, real-time factor 0.29 | Drive 2.5 m forward first. At home there is only about 1 m behind the fork tips |

#### 9. Not verified

Warehouse-wide driving; the full demonstration world with the robot; pickup after a real (misaligned) approach; loads between 50 and 130 kg; heavy load placed on forks while no goal is running; slopes; sensors (not simulated); any safety function; anything on hardware.

#### 10. How to run

```bash
cd ~/work_ros2/lolo_amr_forklift
colcon build --symlink-install --packages-select lolo_description lolo_controller lolo_gazebo
source install/setup.bash
ros2 launch lolo_gazebo robot_sim.launch.py          # warehouse, home pose
```

Use a ROS domain and Gazebo partition that nothing else uses (launch default partition: `lolo`). In a second terminal with the same settings:

```bash
# drive
ros2 topic pub -r 20 /tricycle_controller/cmd_vel geometry_msgs/msg/TwistStamped \
  "{header: {stamp: now}, twist: {linear: {x: 0.2}}}" --ros-args -p use_sim_time:=true
# lift: both stages 0.2 m = forks 0.4 m higher, over 8 s (always the same value twice)
ros2 action send_goal /fork_controller/follow_joint_trajectory control_msgs/action/FollowJointTrajectory \
  "{trajectory: {joint_names: [mast_lift_joint, fork_carriage_joint], points: [{positions: [0.2, 0.2], velocities: [0.0, 0.0], time_from_start: {sec: 8}}]}}"
```

The lift command above was typed and verified (up to 0.2 and back to 0); a one-joint goal is rejected. The drive command was verified in an equivalent form with `--use-sim-time`. Automated tests (**they move the simulated robot**), after launching with `world:=lolo_physics_test.sdf x:=0.0 y:=0.0`:

```bash
python3 src/lolo_gazebo/tools/validate_physics.py lolo_physics_test p2 p4 d1 d3 d4 d5 d6 d7 d9
python3 src/lolo_gazebo/tools/validate_physics.py lolo_physics_test h1 h2 h3 h4 h9
python3 src/lolo_gazebo/tools/validate_physics.py lolo_physics_test h7 h3
```

H10 needs a launch with `x:=-7.4 y:=2.064 yaw:=1.5708`.


### Update 2026-12-03: multi-robot launch (`spawn_robot.launch.py`, `multi_robot_sim.launch.py`)

| Item | Value |
|---|---|
| Status | **Implemented and tested in headless Gazebo** (two robots, sensors `off` and `light`; `full` not run). Design: [Multi-robot namespace architecture](MULTI_ROBOT_NAMESPACE_ARCHITECTURE.md) |
| New files | `launch/spawn_robot.launch.py` (one namespaced robot into a running world), `launch/multi_robot_sim.launch.py` (world and `/clock` bridge once, then the robots of `config/robots.yaml` one after another), `config/robots.yaml` |
| Unchanged | `robot_sim.launch.py` (single robot, no namespace), `gazebo.launch.py`, the bridge YAMLs, `open_gui_when_ready.py`, `cloud_frame_relay.py` |

`robot_id` is the ROS namespace, the Gazebo entity name and the TF frame prefix. Per robot the launch starts `robot_state_publisher` (namespace, `frame_prefix: <id>/`, `/tf` remapped to `tf`), the `create` node (`-name <id>`, `-topic /<id>/robot_description`), the controller spawner for `/<id>/controller_manager`, and with sensors a bridge whose YAML is rewritten per robot (Gazebo `/lolo/x` to `/<id>/x`, ROS `/x` to `/<id>/x`); with `full` also the point-cloud frame relay (not run). Controller YAML node keys are rewritten at launch to `/**/<node>` and each robot gets `odom_frame_id: <id>/odom`, `base_frame_id: <id>/base_footprint`; nothing in `lolo_controller` changed. The `gz_ros2_control` plugin gets `<ros><namespace>` and `<remapping>/tf:=tf</remapping>` from `urdf/gazebo.xacro` when `robot_id` is set.

Optional per robot (added in Phase 3): `safety_gate:=true` and `lift_supervisor:=true`, tested with two robots ([Step 07 update 2026-12-03](04_ROS2_CONTROL.md#update-2026-12-03-namespace-support-for-lolo_controller-and-lolo_safety-multi-robot-phase-3)). `ekf:=true` starts a namespaced EKF per robot ([Step 09 update 2026-12-03](06_LOCALIZATION.md#13-update-2026-12-03-namespaced-ekf-multi-robot)). Teleop is started separately ([Step 08 update 2026-12-03](05_TELEOPERATION.md#13-update-2026-12-03-multi-robot-namespaces-and-a-keyboard-bug-fix)). `robot_sim.launch.py` remains the way to run them for a single robot.

Test results [T, `ros2 launch lolo_gazebo multi_robot_sim.launch.py`, 2026-12-03, `ROS_DOMAIN_ID=77`, `GZ_PARTITION=lolo_ns_test`, default dev world, `gui:=false`]:

| Check | `sensors:=off` | `sensors:=light` |
|---|---|---|
| Controllers active on `/lolo_01` and `/lolo_02` (3 each) | Yes | Yes |
| Topics outside a namespace (`/scan`, `/tf`, `/joint_states`, `/controller_manager`, ...) | None | None |
| Per-robot TF: single tree, all frames prefixed, root `<id>/odom` | Yes (22 edges, 23 frames each) | Yes |
| Anything on global `/tf` or `/tf_static` | None | None |
| Drive `lolo_01` at 0.3 m/s: `lolo_02` odometry vx | 4.2e-19 | 3.9e-19 |
| Scan and IMU frame ids | not applicable | `lolo_0N/lidar_nav_frame`, `lolo_0N/lidar_front_left_frame`, `lolo_0N/imu_link` (about 45 `scan`, 23 `scan_front_left`, 440 `imu/data` messages per robot in the check window) |
| Single-robot regression (`robot_sim.launch.py sensors:=light`) | n/a | 3 of 3 controllers active, old topic names, frame ids `lidar_nav_frame` and `imu_link` |

Not tested: `sensors:=full` (camera, point-cloud relay), the Gazebo window, `lolo_02` start pose clearance in the warehouse (ESTIMATED `y -3.75`), more than two robots, real-time factor with two robots, the safety gate, lift supervisor, EKF and teleop under namespaces. Phase 1b control case (plugin without the namespace tags): one global `/controller_manager`, namespaced spawners fail with `Could not contact service /lolo_0N/controller_manager/list_controllers`.


### Update 2026-12-03 (Phase 5): validation scripts for namespaced robots

`validate_physics.py` takes `--robot-id <id>` before the world name (`python3 validate_physics.py --robot-id lolo_01 lolo_warehouse p4 d1`). Topics, `/tf`, the controller action, TF frames and the Gazebo model name follow the id; without it nothing changes. Gazebo reports link poses by bare name, so **the link-based tests (fork tip, pallet, F and H groups) are valid only with one robot in the world**; the drive tests use model poses and work with several. Also: the world name of `multi_robot_sim.launch.py` and `robot_sim.launch.py` is `lolo_warehouse` (not `lolo_physics_test`), and the physics tests publish straight to the controller, so run them with `safety_gate:=false`.

Results [T, 2026-12-03, headless, domain 77, two robots, `sensors:=light`]: P4 and D1 PASS for `lolo_01` and `lolo_02` (D1: +0.374 m, wheel +1.90 rad/s, steering +/-90 deg); single robot without `--robot-id`: PASS. A P4 failure on first run was the script's TF buffer listening on the global `/tf`; the node now remaps `/tf` into the robot namespace. Not run: the other D, F and H tests, and more than two robots.

## B. Warehouse environment (former `06_WAREHOUSE.md`)

| Item | Value |
|---|---|
| Date | 2026-12-03 (consolidation) |
| Consolidates | `WAREHOUSE_ENVIRONMENT_DESIGN.md`, `WAREHOUSE_ASSET_CATALOG.md` (superseded by this file) |
| Status | Each part keeps its own status and date. **Statuses were not updated:** some parts predate later work (see the table below) |
| Related | [Project overview](PROJECT_OVERVIEW.md), [System architecture](SYSTEM_ARCHITECTURE.md) |

This file merges closely related documents into one (documentation rule of 2026-12-03). Each part is the original document unchanged except for heading levels (one level deeper) and links (rewritten to this file). No measured value, status or source tag was edited.

| Part | Original file | Title | Status line of that part |
|---|---|---|---|
| [1](#part-1-lolo-warehouse-environment-design) | `WAREHOUSE_ENVIRONMENT_DESIGN.md` | LOLO Warehouse Environment Design | **Implemented and tested (§18); awaiting review.** Revision 1 (§17) approved: option A, clutter included, R3, R4 |
| [2](#part-2-lolo-warehouse-asset-catalog) | `WAREHOUSE_ASSET_CATALOG.md` | LOLO Warehouse Asset Catalog | Six Jetty models **integrated** into the demo world (§10). No other third-party asset is used |

### Part 1: LOLO Warehouse Environment Design

| Item | Value |
|---|---|
| Date | 2026-11-30 |
| Status | **Implemented and tested (§18); awaiting review.** Revision 1 (§17) approved: option A, clutter included, R3, R4 |
| Replaces, if approved | The Step 06A warehouse world ([03_GAZEBO.md](03_GAZEBO.md#part-1-step-06a-gazebo-harmonic-environment-setup-report)) |
| Assets and licences | [03_GAZEBO.md](#part-2-lolo-warehouse-asset-catalog) |

Tags: [V] verified from a file or source · [D] derived · [R] recommended · [A] assumption · TBD unknown.

#### 1. Introduction and objectives

Redesign the simulated warehouse for later navigation, pallet pickup, transport and placement, using the Gazebo Jetty Demo as the main reference and staying on **Gazebo Harmonic**. This document covers research and design only. All warehouse sizes are simulation choices.

The brief names `lolo_arm_forklift`; that folder does not exist. The workspace is `lolo_amr_forklift`.

#### 2. Jetty Demo reference analysis

Source: https://github.com/gazebosim/jetty_demo, commit `b576ffc`. World, model, launch and README text files were read; meshes and screenshots were not downloaded, so **appearance has not been reviewed**.

| Finding [V] | Detail |
|---|---|
| World | `jetty.sdf`, SDF 1.12, 2,512 lines, 232 includes; most set static |
| Warehouse shell | One `Distribution_Warehouse` model, about 63 × 74 m, 144 box collisions |
| Zones | Rack rows (6 `Pallet_Rack` ends, 60 sections) at y −25 to −8; 98 picking shelves at y 0 to 6; 10 packing stations in a line at y 13 |
| Rack aisles | [D] about 3.3–3.5 m clear, with back-to-back row pairs about 0.2 m apart |
| Pallets | 18 `Pallet_Standard`, some stacked (z 0, 0.14, 0.29) |
| Clutter | Pallet jacks, hand carts, ladders, drums, spools, dumpsters, generators, a forklift |
| Lighting | Five spot lights, one casting shadows; ambient 0.3 |
| Organization | One folder per model; GLB visual with separate primitive collisions; resource path set at launch; `/clock` bridge |
| Other content | Drill inertia, wheel slip, detachable joint and simulation-interface demos; an Open-RMF launch |

No dedicated loading-dock model or forklift loading workflow was identified in the world text. The shell mesh may show a dock; this was not checked. The dock design (§7) and workflows (§15) are our own.

**Reused as design ideas:** parallel functional zones, repeated rack modules, aisles of about 3.5 m, a line of packing stations, scattered staging pallets, clutter as obstacles, simple collisions under detailed visuals, one folder per model.

#### 3. Warehouse layout design [R]

![Proposed layout, top view](images/warehouse/layout_top_view.png)

![Proposed layout, 3D massing](images/warehouse/layout_3d_massing.png)

Both images are scale plots made from the proposed coordinates, **not Gazebo screenshots**.

A script checked 38 layout boxes: no overlaps (touching rack neighbours excluded) and none outside the walls. It does not simulate robot motion.

#### 4. Warehouse dimensions [R]

| Element | Value |
|---|---|
| Interior | 24 × 18 m (x −12…12, y −9…9) |
| Walls | 3.0 m; above the top LiDAR scan height of about 1.87 m [D] |
| Columns | Eight, 0.3 × 0.3 × 4.0 m, along the walls only |
| Roof | None, so the overhead view stays clear |
| Aisle 1, aisle 2, main transport aisle | 3.5 m each |
| Cross aisle | About 3.3 m (x 3.16…6.5) |
| West turning area | About 4.8 m wide |
| Rack end to dock pallet face | 6.2 m |
| Walkway between staging and packing | About 1.7 m clear; painted, no physical separation |

##### Space estimate behind the aisle width [D]

Inputs: description geometry; wheelbase 0.804 m [D]; tine tips 1.264 m behind the load-wheel axle; load 1.2 m deep × 0.8 m wide, stopped 89 mm short (§8). **Steering range, driven-wheel behaviour and slip are TBD.**

Method: kinematic tricycle turning about a point on the load-axle line. Aisle bound = largest drive-end radius + largest fork or load radius + 0.2 m margin, for a right-angle turn into a rack face. This is a simplified bound, not a swept-path simulation.

| Usable steering angle | Turn centre offset | Aisle, forks only | Aisle, with load | Turn circle, with load |
|---|---|---|---|---|
| 90° | 0 | 2.63 m | 2.87 m | 3.07 m |
| 75° | 0.22 m | 2.77 m | 3.02 m | 3.21 m |
| 60° | 0.46 m | 3.02 m | 3.27 m | 3.43 m |
| 45° | 0.80 m | 3.45 m | 3.70 m | 3.82 m |

A 3.5 m aisle covers the estimate down to 60° steering, but **not 45°**. The Step 06A aisle (3.0 m) needs roughly 75° or more. The layout stays provisional until the steering limit is known.

#### 5. Storage rack arrangement [R]

- Three rows (A, B, C) of four bays, centres y 8.2, 3.6, −1.0; bay centres x −5.92, −3.32, −0.72, 1.88.
- Own `pallet_rack` bay: 2.56 m wide (2.40 m clear), 1.10 m deep, 3.0 m high; bays at 2.60 m pitch, each with its own uprights.
- Two pallet positions per bay at ±0.6 m from the centre: 24 per level. Pallet 1.2 m along the depth, 0.05 m overhang front and back.
- Row A is served from one side; rows B and C from both sides.
- Some positions loaded, some empty.

| Level | Support top | Lift value needed [D] | Use |
|---|---|---|---|
| Floor | 0 | about 0.053 m to lift a pallet 50 mm | Pickup and placement tests |
| Level 1 | 1.40 m | about 0.72 m to insert, 0.76 m to lift clear | Pickup and placement tests |
| Level 2 | 2.70 m | about 1.41 m | **Appearance only** |

Uses `tine top = 0.045 + 2·h` from the design. The **1.0 m lift value is your display preview setting, not a verified travel**. Level 1 depends on it. Beam heights must be adjustable. Under level 1, the clear height is 1.32 m (80 mm beam).

#### 6. Packing station design [R]

- Three stations along the south wall (x −2.6, 0, 2.6), footprint 2.11 × 0.89 m, 1.93 m high.
- Collision from primitives. Visual: own primitives, or Jetty `Packing_Station` if approved.
- Staging positions P1–P3 face the main aisle, with a painted walkway behind them.
- Cartons from `cardboard_box`. **No conveyor** in the first version.

#### 7. Loading dock design [R]

- East wall, floor level. No raised platform, ramp or truck: no robot capability for them is established.
- Inbound positions DI1–DI3 (loaded) and outbound DO1–DO3 (empty at start), entered from the west.
- Two dock doors shown as flat visual panels; walls stay solid.
- Floor markings and two safety barriers. Barriers are 1.0 m high boxes; **the top LiDAR scans above them**, as for low obstacles.

#### 8. Pallet model selection

##### LOLO fork geometry [V from description and design; CAD-derived, not measured]

| Item | Value |
|---|---|
| Fork length (load face to tip) | 1.070 m |
| Tine width, thickness | 0.100 m, 0.035 m |
| Tine position | inner edges \|y\| 0.175, outer \|y\| 0.275 (0.350 gap, 0.550 outer) |
| Tine height, lowered | 0.010–0.045 m above floor |
| Fork spacing adjustment | TBD; no actuator identified |

The commercial specification sheet gives different fork figures (1150 / 160 / 60 mm; see `PROJECT_OVERVIEW.md`). The CAD values are used here.

##### Important finding: centre bracket

[V, CAD mesh] The fork carriage has central geometry that protrudes **89 mm in front of the load face** (x −0.283 against −0.194), up to |y| 0.07 m, **0.062–0.183 m above the floor** when lowered.

With a pallet that has a centre block (|y| 0.0725 m in our placeholder, block height 0.022–0.122 m), the bracket meets the pallet before the load face does. At the modelled geometry:

- the pallet stops **89 mm short** of the load face;
- tines then support 0.98 m of the 1.2 m length;
- the pallet centre is about **0.88 m** beyond the load-wheel axle, against 0.79 m if fully seated. This increases the tipping moment.

This corrects the Step 06A pallet fit check, which tested only the tines. **Mechanical question for you:** what is this part, does it move or detach, and should pallets seat against it? The robot is not changed. [R] Keep the standard centre block and treat "stopped at the bracket" as the seated position until you answer.

##### Proposed pallet [R]

| Item | Value |
|---|---|
| Outer size | 1.20 (length) × 0.80 × 0.144 m; Euro-like, not checked against the standard |
| Entry | From the 0.8 m face, forks parallel to the 1.2 m length |
| Bottom boards | 0.022 m, three, lengthwise, with gaps under the tines |
| Openings | 0.100 m high, \|y\| 0.0725–0.300 m (0.2275 m wide each) |
| Clearance per tine, sideways | **0.1025 m inner, 0.025 m outer**: alignment tolerance about ±25 mm |
| Vertical, floor pallet | Tine 0.010–0.045 m; the cross boards limit the opening to 0.100 m: **55 mm** above the tine. Corrected 2026-11-30 (earlier text said 0.122 m and 77 mm). Pallet support: see `03_GAZEBO.md` §4 |
| Cross entry (long side) | Not planned: forks would have to cross the bottom boards |

| Variant | Content | Total height | Mass |
|---|---|---|---|
| `pallet_empty` | Pallet | 0.144 m | TBD |
| `pallet_loaded` | Pallet and cartons, 0.6 m of load | 0.744 m | **TBD** |
| `pallet_stack` | Five empty pallets | 0.72 m | TBD |
| Rack storage | `pallet_empty` or `pallet_loaded` placed in a rack slot | as above | TBD |

The `pallet_empty` and `pallet_loaded` **models** are static. **Update 2026-12-03 (your request, Step 08):** `tools/generate_warehouse.py` has `DYNAMIC_PALLETS = True`, so the worlds place `pallet_dynamic_empty` (20 kg) and `pallet_dynamic_loaded` (50 kg) instead, with `<static>false</static>` and a 2 mm spawn clearance, on the floor **and** in rack slots; `pallet_stack` stays static. Masses are ESTIMATED test values, not a load capacity; payload stability is unresolved. **Worlds must be regenerated** (see the Step 08 pallet note in the [teleop guide](05_TELEOPERATION.md#4-ps4-controller) §6). Rack-slot pallets rest on beam contact only (friction 0.4 ESTIMATED): their stability is **untested**.

##### Downloaded pallets compared

| Candidate | Mismatch |
|---|---|
| Jetty `Pallet_Standard` | 1.0 m wide; collision has a solid bottom plate 0–25 mm that lowered tines would hit. Raising the forks would be needed first |
| kernelCAD (1.2 × 0.144 × 0.8) | Outer size matches; openings unverified |
| tevy, vinish loaded pallets | Openings unverified |

[R] Build our own pallet. Do not change the robot forks.

#### 9. Free asset catalog

See [03_GAZEBO.md](#part-2-lolo-warehouse-asset-catalog). Summary: make functional objects ourselves; optionally download Jetty `Packing_Station`, `Pallet_Jack` and `55gal_Drum`, and two vinish.dev items, as decoration. Non-commercial Fuel assets are rejected.

#### 10. Gazebo Harmonic compatibility analysis

| Check | Result |
|---|---|
| `jetty.sdf` (SDF 1.12) | Harmonic's parser has specifications up to 1.11. Do not load it; write our own SDF 1.9 world |
| Checked Jetty warehouse model files (SDF 1.6) | `gz sdf -k` valid: pallet, both racks, packing station, shell |
| `wall_mount_bracket` (SDF 1.12) | Fails: cannot convert 1.12 to 1.11 |
| Jetty world plugins: physics, user commands, scene broadcaster, sensors, detachable joint | Libraries present in Harmonic |
| Lookup wheel slip system | **Not present** in the installation |
| Whole `jetty.sdf` check | Reports unresolved includes without its resource path; not a loading test |
| GLB meshes | Not tested |
| AWS models | 12 of 14 valid; 2 invalid inertia |
| AWS worlds and launch | Classic-era |

We will take no Jetty plugins or demo systems. The simulator stays Harmonic. **No Jetty or AWS asset has been loaded in Gazebo yet.** No new software is expected to be needed.

#### 11. SDF world organization [R]

| File | Content |
|---|---|
| `worlds/lolo_warehouse_dev.sdf` | Light: floor, walls, rows B and C, a few pallets, obstacles, two lights |
| `worlds/lolo_warehouse.sdf` | Full layout, markings, decoration, extra lights |

- World name stays `lolo_warehouse`, so `/world/lolo_warehouse/...` services do not change.
- Same coordinates in both. Default launch world: `dev`.
- `warehouse.world.sdf` would be removed, and launch files and README updated.
- Plugins as now: Physics, UserCommands, SceneBroadcaster. No sensors system yet.
- Decoration is one marked block in the full world, so it can be removed.

##### Named locations [R]

Robot yaw points the drive end (+x); **forks point the opposite way**.

| Name | Pallet or reference position (x, y) | Fork direction | Robot yaw when handling |
|---|---|---|---|
| Home / charging | robot at (−9.75, −6.75) | – | 0 |
| P1, P2, P3 | (−2.6 / 0 / 2.6, −5.65) | −y | +π/2 |
| DI1, DI2, DI3 | (10.0, 7.0 / 5.5 / 4.0) | +x | π |
| DO1, DO2, DO3 | (10.0, −1.0 / −2.5 / −4.0) | +x | π |
| Rack slot, from the south | bay x ±0.6, row y | +y | −π/2 |
| Rack slot, from the north | bay x ±0.6, row y | −y | +π/2 |

"Docking positions" here are home/charging and the pallet approach positions. Approach poses and docking tolerances are TBD.

#### 12. Model directory organization [R]

```text
lolo_gazebo/models/
├── pallet_empty/        (from test_pallet)
├── pallet_loaded/
├── pallet_stack/
├── pallet_rack/         (replaces storage_rack)
├── cardboard_box/
├── packing_station/
├── loading_dock/
├── safety_barrier/
├── warehouse_column/
├── warehouse_obstacle/
└── <third-party models>/  with LICENSE and ATTRIBUTION.md
```

`GZ_SIM_RESOURCE_PATH` already gets this folder from `gazebo.launch.py`.

#### 13. Collision and physics considerations

- Primitive collisions for everything the robot or pallets can touch.
- Accurate collisions for pallet blocks, openings, deck and rack beams. No simplification there.
- Rack beam collisions must support the pallet: the design uses front and back beams inside the 1.2 m pallet length.
- Downloaded meshes are visual only, with our own boxes for collision.
- Everything static in this milestone. Floor friction at defaults, TBD.
- Later insertion tests must check contact stability with thin boards and the tine-tip hull.

#### 14. Simulation performance considerations

- Repeat models through `<include>`.
- Dev world without decoration; shadows off.
- Own primitive models add no mesh memory. Three Jetty downloads would be about 5.6 MB.
- Measure real-time factor and load time for both worlds after implementation. No performance claim yet.
- The robot visual meshes (about 5.2 million triangles) are a separate, untested load.

#### 15. Future autonomous forklift workflows

Not implemented here; they need robot spawning, drive control, localization, navigation and docking.

| Workflow | Path |
|---|---|
| Inbound put-away | DI → cross aisle → rack aisle → floor or level 1 slot |
| Order supply | Rack slot → main aisle → packing staging P |
| Outbound | P → main aisle → DO |
| Navigation tests | Home → aisles → west test obstacles |

```mermaid
flowchart LR
    A[Approach pose] --> B[Align to pallet] --> C[Insert forks] --> D[Lift] --> E[Back out] --> F[Transport] --> G[Place] --> H[Withdraw]
```

#### 16. Engineering risks and unknown parameters

| Item | Effect | Needed |
|---|---|---|
| Steering range TBD | Aisle widths may be too small | Your value or measurement |
| Centre bracket | Pallet seating and stability | Your explanation |
| Lift travel unverified | Level 1 may be unreachable | Mechanical data |
| ±25 mm outer tine clearance | Strict docking accuracy | Docking design |
| Pallet and payload mass TBD | No dynamic pallet tests | Approved estimates |
| Payload stability open | A loaded robot may tip, including in simulation | Mass data and analysis |
| Robot cannot yet spawn | Layout cannot be tested with the robot | Inertial data (Step 06A report) |
| Turning estimate is simplified | Real clearance may differ | Swept-path or simulation test |
| GLB assets untested; Jetty licence discrepancy | Decoration may change | Test and licence record at download |

#### Decisions requested (first version; superseded by §17)

| # | Decision | Recommendation |
|---|---|---|
| 1 | Layout: 24 × 18 m, 3.5 m aisles, two worlds | Approve as provisional |
| 2 | Pallet and rack built from our own primitives, pallet 1.2 × 0.8 × 0.144 m | Approve |
| 3 | Downloads: none, Jetty (B), or Jetty plus vinish.dev (B+C) | **B**, `Packing_Station` first; credit as in the catalog |
| 4 | Centre bracket: what is it? | Needed; meanwhile pallets seat against it |
| 5 | Phase 4 permission: edit `lolo_gazebo` and `docs/`, replace the 06A world and the two models, download only approved assets, test with isolation | Needed (`CLAUDE.md` otherwise leaves implementation to you) |

#### 17. Revision 1: user-provided Jetty files (2026-11-30)

##### Approval history

You approved decisions 1 (layout), 2 (own pallet and rack), 3 (Jetty only) and 5 (implementation) above. Before any project file was changed, you added the Jetty files and asked to update the plan and approve again. **Implementation is on hold.** Decision 4 (centre bracket) is unanswered, so the 89 mm stop remains the design assumption. Where §6, §10, §12 or the catalog's selection differ from this section, this section applies once approved.

##### What was added [V]

| Location | Content |
|---|---|
| `src/jetty_demo/` | Git clone at `b576ffc`, no local changes; about 257 MB (108 MB is `.git`) |
| `src/lolo_gazebo/models/` | The Jetty model folders and `sim_ifaces_demo.sdf`, identical to the clone's `models/`; plus our `test_pallet` and `storage_rack` |

- No Git LFS pointer files; all 17 `.glb` files have a GLB header. The folder is about 146 MB.
- `colcon list` now also finds the packages `jetty_demo` and `sim_ifaces_demo`. A `colcon build` without `--packages-select` would try to build them (not tried).
- No licence or attribution file is in `lolo_gazebo/models/`.
- `install/` has not been rebuilt. **No Jetty model has been loaded in Gazebo yet.**

##### Licence

Fuel lists these 12 same-named models as **CC BY 4.0** (owner OpenRobotics): `Packing_Station`, `Pallet_Jack`, `55gal_Drum`, `Cable_Spool`, `Hand_Cart`, `Handtruck_01`, `Handtruck_02`, `Ladder`, `Picking_Shelves`, `Picking_Bin`, `Dumpster_Large`, `Generator`. The repository says Apache-2.0. File identity with Fuel was not checked. Plan: add `LICENSE` and `ATTRIBUTION.md` to each folder we use, with both notices and the `model.config` author. Other files in those folders stay unchanged.

##### Revised model use

| Models | Use | Triangles / size [V] |
|---|---|---|
| `Packing_Station` (×3, yaw 90°) | Demo world; its own 33 box collisions | 3,474 / 2.41 MB each file |
| `Pallet_Jack`, `55gal_Drum` | Demo world clutter | 3,839 / 1.40 MB; 468 / 1.79 MB |
| `Cable_Spool`, `Ladder`, `Hand_Cart` | **New, optional:** demo clutter, outside aisles | 1,116 / 1.50; 1,516 / 1.25; 2,908 / 0.59 MB |
| `Pallet_Standard`, `Pallet_Rack`, `Pallet_Rack_Section` | Not used (§8, catalog) | – |
| `Distribution_Warehouse`, `Forklift` | Not used: about 63 × 74 m shell; second forklift | Shell 331,438 / 85.5 MB |
| Drills, `ur10`, `vehicle_with_wheel_slip`, `gravel_platform`, `wall_mount_bracket`, `sim_ifaces_demo.sdf` | Not used: other demos | – |
| Other Jetty folders | Not used in this version | – |

- Jetty models are included with `<static>true</static>`. Each placement gets the overlap and aisle check; the 3.26 m long `Hand_Cart` is dropped if it does not fit.
- Packing station: Jetty model replaces our planned `packing_station`. **The development world uses no Jetty meshes.**
- Own models: `pallet_empty`, `pallet_loaded`, `pallet_stack`, `pallet_rack`, `cardboard_box`, `loading_dock`, `safety_barrier`, `warehouse_column`, `warehouse_obstacle`.
- **Unused folders stay where you put them.** `CMakeLists.txt` will install only the models the worlds use.

##### World location (your choice)

Your note allows going to `./src/jetty_demo/` to create worlds.

| Option | Effect |
|---|---|
| **A (recommended): worlds in `lolo_gazebo/worlds/`**, `src/jetty_demo/` read-only reference | Current launch files and install work; LOLO files stay separate from upstream; the Harmonic world is not mixed with the Jetty one |
| B: new LOLO worlds inside `src/jetty_demo/jetty_demo/worlds/` | Mixes our files into an upstream clone and package; needs a dependency or path link between packages, and its build setup |

`jetty.sdf` stays unchanged in both. With option A, [R] add one empty file, `src/jetty_demo/COLCON_IGNORE`, so builds skip the reference packages. The clone itself is otherwise untouched.

##### Approval requested

| # | Item |
|---|---|
| R1 | World location A (recommended) or B |
| R2 | Model use as above, with or without the three new clutter models |
| R3 | Add `src/jetty_demo/COLCON_IGNORE` |
| R4 | Implement: edit `lolo_gazebo` and `docs/` (including attribution files); replace `warehouse.world.sdf`, `test_pallet`, `storage_rack`; build only `lolo_gazebo`; run isolated tests. No downloads needed |

#### 18. Implementation and validation (2026-11-30)

Sections 1–17 record research, design and approval; this section records what was built. R1 = option A. The centre bracket question is still open.

##### 18.1 Built

| Item | Result |
|---|---|
| Worlds | `lolo_warehouse_dev.sdf` (default, 24 models, no Jetty meshes) and `lolo_warehouse.sdf` (81 models). World name `lolo_warehouse` |
| Own models (9) | `pallet_empty`, `pallet_loaded`, `pallet_stack`, `pallet_rack`, `cardboard_box`, `loading_dock`, `safety_barrier`, `warehouse_column`, `warehouse_obstacle` |
| Jetty models (6) | `Packing_Station` ×3, `Pallet_Jack`, `55gal_Drum`, `Cable_Spool`, `Ladder`, `Hand_Cart`; `LICENSE` and `ATTRIBUTION.md` added to each |
| Generator | `lolo_gazebo/tools/generate_warehouse.py` writes our models and both worlds. Beam heights and other values are edited there |
| Package | `CMakeLists.txt` installs only the 15 used models; world argument takes a file name or absolute path |
| Removed | `warehouse.world.sdf`, `test_pallet`, `storage_rack` (approved) |
| Reference | `src/jetty_demo/COLCON_IGNORE` added; `colcon list` then showed only the two LOLO packages |

Differences from the plan: the low obstacle and test pillar are written directly in the worlds; floor markings are one model; `packing_station` is the Jetty model.

##### 18.2 Screenshots

Captured from the window of the test's own Gazebo process, then cropped.

![Full warehouse](images/warehouse/gazebo_full_overview.png)

![Storage aisle](images/warehouse/gazebo_storage_aisle.png)

![Packing area](images/warehouse/gazebo_packing_area.png)

![Dock and clutter](images/warehouse/gazebo_dock_area.png)

![Top view](images/warehouse/gazebo_full_top.png)

![Development world](images/warehouse/gazebo_dev_overview.png)

The small green shapes in the demo views are Gazebo light markers.

##### 18.3 Static checks

| Check | Result |
|---|---|
| 99 original Jetty files in `lolo_gazebo/models/` | SHA-256 unchanged |
| `colcon build --packages-select lolo_gazebo --symlink-install` | Pass |
| `gz sdf -k`: 2 worlds, 15 installed models | 17 of 17 valid |
| Collision overlap between models (ground plane excluded) | None, both worlds; no model penetrates the walls |
| Raised models | Each has a support under it |
| Rack pallet at level 1 (one sampled per world) | Rests on two beams, 0.08 m overlap each in depth |
| Aisles between rack posts; row C to staging pallets | 3.50 m |
| Rack pallets protrude 0.05 m beyond posts | [D] 3.40 m between pallets on facing racks; still above the 60° estimate (3.27 m), below the 45° one (3.70 m) |
| Nearest collision to the robot footprint at home | 0.99 m (wall) |
| Lowered tines and centre bracket against `pallet_empty` | Tines clear at all tested depths; bracket hits at 88 mm or less from the load face, clear at 90 mm; at 90 mm, tines clear with 24 mm sideways error and hit with 26 mm |
| Jetty mesh bounds against their collision bounds | Within 4 mm, except: pallet jack collision 8 mm taller; **ladder collision reaches 29 mm below the floor** (no effect while static; check before making it dynamic) |

These are geometry checks, not robot or insertion simulations.

##### 18.4 Gazebo tests

Isolation: ROS domain 41, localhost discovery, `GZ_PARTITION=lolo_test_wh`, `GZ_IP=127.0.0.1`; empty domain and partition required before each launch. No test process of this partition remained after each completed run.

| Test | Development | Demonstration |
|---|---|---|
| Server only: models listed | 24 of 24 | 81 of 81 |
| ROS `/clock` publishers; sampled rate | 1; about 995 Hz | 1; about 989 Hz |
| Real-time factor, server only | 0.998–1.001 | 1.000 |
| With window: world rendered | Yes | Yes, including the Jetty GLB meshes and textures |
| Real-time factor with window, later sample | 1.000 | 1.000 |
| Summed resident memory of the Gazebo processes | about 1.3 GB | about 2.8 GB |

- The default `simulation.launch.py` (no `world` argument, server only) loaded the development world with 24 models and a running clock.
- The first stats sample after one demo window start read 1.20; later samples were about 1.00.
- Real-time factor reflects static scenes **without robot or sensors**. Load time and frame rate were not measured.
- Warnings: `libEGL` messages and Qt "binding loop" messages in window runs; the views rendered. Each Gazebo "process has died, exit code -2" followed the test's own interrupt.

**Test script fault:** the first headless runs reported no models because each `gz service -l` query was limited to 2 s while it took about 2.07 s. Polling outlasted the launch time limit. The session also ended during the follow-up check. No test processes remained afterwards; with a 15 s query limit both worlds passed.

Not tested: robot spawning, sensors, dynamic pallets, manual camera use, RViz with the new world.

#### 19. Remaining issues and next step

1. The centre bracket (§8) is unexplained.
2. The robot still cannot spawn (no inertial data), so aisles, docking poses and rack heights are untested with it.
3. Steering range and lift travel are unverified; the layout and level 1 stay provisional.
4. Pallets are static; payload mass and stability are open.
5. Pallet size is not checked against a standard or a real pallet.
6. Jetty licence: both notices are kept; file identity with Fuel was not checked.
7. `lolo_gazebo/models/` still holds unused Jetty folders; `src/jetty_demo/` is a separate upstream clone. Decide what to keep before putting the workspace under version control (about 400 MB together).

[R] Next: the robot spawning prerequisites in the Step 06A report §7, starting with approval of labelled inertial estimates. Not started.

### Part 2: LOLO Warehouse Asset Catalog

| Item | Value |
|---|---|
| Date checked | 2026-11-30 |
| Status | Six Jetty models **integrated** into the demo world (§10). No other third-party asset is used |
| Companion | [03_GAZEBO.md](#part-1-lolo-warehouse-environment-design) |

For the two GitHub repositories, text files (SDF, model.config, README, licence, launch) were checked out into temporary storage outside the workspace. Website and Fuel licence data were read from web pages and the Fuel API by a web-reading agent. This is not legal advice.

**NS** = not stated by the source. **NM** = not measured, because the mesh was not downloaded.

#### 1. Proposed selection

| Proposal | Assets | Reason |
|---|---|---|
| **A. Make ourselves** (SDF primitives, no download) | All pallets, rack, cartons, columns, barrier, obstacles, loading dock markings and doors; packing station collision | Dimensions must fit the LOLO forks and aisles |
| **B. Download after approval** (visual only) | Jetty `Packing_Station`; optional `Pallet_Jack`, `55gal_Drum` | Realism, small files, permissive licence |
| **C. Optional after approval** | vinish.dev Steel Safety Barrier, Roller Conveyor Section | Needs credit; only if wanted |
| **Not selected** | Everything else below | See each entry |

The world works with A alone. B and C only change appearance.

#### 2. Licence summary

| Source | Licence found | Commercial use | Credit required | Where stated |
|---|---|---|---|---|
| Jetty Demo repository | Apache-2.0 | Allowed by the licence | Keep licence and notices; mark changes | `LICENSE` at commit `b576ffc` |
| Gazebo Fuel entries with the same names (`Pallet_Standard`, `Pallet_Rack`, `Pallet_Rack_Section`, `Pallet_Jack`) | **CC BY 4.0** | Allowed | Yes | Fuel API |
| AWS small warehouse (FLW-TUDO copy) | MIT-0 style text (no notice-retention clause) | Allowed | No | `LICENSE` at commit `c00ae8a` |
| kernelCAD pallet | CC0 1.0 (label) | NS (CC0) | NS | Asset page |
| tevy wrapped pallet | CC0 1.0 | NS (CC0) | NS | Asset page |
| vinish.dev warehouse pack | CC BY 4.0 | Yes, stated | **Yes**; say if modified | Pack page |
| Fuel `OpenRobotics/Euro pallet` | CC0 1.0 | NS (CC0) | NS | Fuel API |
| Poly Haven | CC0 | Yes, stated | No | Licence page |
| Fuel `MovAi/shelf` | **CC BY-NC 4.0** | **No** | Yes | Fuel API: rejected |
| Fuel `pallet`, `pallet_box_mobile` (MovAi and copies) | **CC BY-NC-ND 4.0** | **No** | Yes | Fuel API: rejected |

**Licence discrepancy (open):** the Jetty repository is Apache-2.0 and its model folders carry no separate licence, while Fuel lists same-named models as CC BY 4.0. I did not check that the files are identical. [R] For any Jetty model used, keep the Apache-2.0 licence **and** credit the author named in `model.config` (Cole Biesemeyer) with a CC BY 4.0 note. Check the specific model's Fuel entry first; `Packing_Station` and `55gal_Drum` were not looked up.

No source page specifically addresses committing files to a source repository.

#### 3. Gazebo Jetty Demo models

- **Source:** https://github.com/gazebosim/jetty_demo (commit `b576ffc`, 2025-10-17)
- **Author:** `model.config`: Cole Biesemeyer (warehouse models)
- **Format:** SDF 1.6 model files, one `base_visual.glb` each; box and cylinder collisions
- **Harmonic:** the checked SDF files pass `gz sdf -k`. GLB loading is **untested** ([A] likely: the installed Gazebo mesh library uses Assimp). Embedded textures and polygon counts NM
- **Conversion:** set `<static>`, change `model://` names, check material appearance. Models have no mass

| Model | Size from collision boxes, m | File size | Intended use | Status |
|---|---|---|---|---|
| `Packing_Station` | 0.89 × 2.11 × 1.93 | 2.40 MB | Packing area visual and collision | **Proposed (B)** |
| `Pallet_Jack` | 0.54 × 1.30 × 1.20 | 1.39 MB | Static obstacle | Optional (B) |
| `55gal_Drum` | 0.60 × 0.60 × 0.86 | 1.79 MB | Static obstacle | Optional (B) |
| `Pallet_Standard` | 1.20 × 1.00 × 0.145 | 1.32 MB | – | **Not selected:** 1.0 m wide; collision has a solid 25 mm bottom plate that the lowered tines (10–45 mm) would hit |
| `Pallet_Rack`, `Pallet_Rack_Section` | about 2.59 × 1.37 × 3.05 | 1.15, 1.14 MB | Design reference only | **Not selected:** inner gap between beam collisions is 1.232 m, wider than a 1.2 m pallet; no deck collision; upper beams too high |
| `Distribution_Warehouse` | about 63 × 74 × 14.9 | 85.47 MB | – | Not selected: far too large |
| `Picking_Shelves` | 0.91 × 0.46 × 1.91 | 0.32 MB | – | Not needed |
| `Forklift` | 1.14 × 3.17 × 2.15 | not checked | – | Not selected: could be confused with LOLO |

#### 4. AWS RoboMaker Small Warehouse World

- **Source:** https://github.com/FLW-TUDO/small-warehouse-world (commit `c00ae8a`, 2025-06-02)
- **Author:** licence: Amazon.com, Inc. or affiliates
- **Format:** DAE visual and collision meshes, PNG textures; about 10.2 MB for 14 models
- **Harmonic:** 12 of 14 models pass `gz sdf -k`; `GroundB_01` and `RoofB_01` fail (invalid inertia). Worlds use Classic-era ODE physics settings; the launch file needs `gazebo_ros`. Not usable unchanged
- **Content:** shelves, clutter, desk, bucket, bin, pallet jack, lamp, walls. **No model named pallet, box, barrier, rack or column**
- **Dimensions, polygon counts:** NM
- **Status:** **not selected** now. Possible source of extra clutter later; collision meshes would need primitives

#### 5. Web assets

| Field | kernelCAD pallet | tevy wrapped pallet | Fuel Euro pallet |
|---|---|---|---|
| Source | https://kernelcad.com/catalog/props/pallet/ | https://tevy.dev/models/wrapped-pallet-load | https://fuel.gazebosim.org/1.0/OpenRobotics/models/Euro%20pallet |
| Author | NS | NS | OpenRobotics (owner) |
| Format | GLB, STEP | GLB, three detail levels | NS by API |
| Size, m | "1.2 × 0.144 × 0.8" | "0.8 × 1.3 × 1.2", axes not labelled | NS |
| Triangles | 240 | 2,414 (2,414 / 1,632 / 70) | NS |
| File size | NS | 269 KB (full) | 25,056 bytes |
| Attribution | NS | NS | NS |
| Use | Empty pallet visual | Loaded pallet visual | Empty pallet |
| Conversion | Check scale, axes, openings | Check scale and axes; no usable fork openings known | Check dimensions and collision |
| Harmonic | Untested | Untested | Untested |
| Status | Not selected: openings unverified | Not selected | Not selected |

None of these gives fork-opening dimensions on what was read, so none can replace our pallet collision. One could later be a visual skin if it matches.

#### 6. vinish.dev warehouse pack

- **Source:** https://vinish.dev/free-3d-models/warehouse
- **Author:** "All models are made by vinish.dev"; described as code-made designs
- **Formats:** GLB, glTF, OBJ, STL (STL in millimetres, Z up); no login
- **Required credit (example):** "Pallet Racking Bay" by vinish.dev (https://vinish.dev/free-3d-models/), CC BY 4.0. The page says each file and zip also carries a credit
- **Harmonic:** untested. Visual only; we would add primitive collisions

| Model | Page size (width × depth × height, m) | Triangles | Size | Status |
|---|---|---|---|---|
| Steel Safety Barrier | 3.94 × 1.12 × 1.20 | 1,674 | 79 KB | Optional (C) |
| Roller Conveyor Section | 0.76 × 3.00 × 1.12 | 2,730 | 139 KB | Optional (C) |
| Packing Station Bench | 1.80 × 0.80 × 1.90 | 1,479 | 180 KB | Alternative to Jetty station |
| Pallet Racking Bay | 3.00 × 1.24 × 4.60 | 25,748 | 1.9 MB | No: too tall and deep |
| Loading Dock Door | 4.40 × 1.08 × 4.75 | 1,113 | 87 KB | No: taller than the walls |
| Shrink-Wrapped Pallet | 1.23 × 0.82 × 1.38 | 5,836 | 481 KB | No: openings unverified |
| Wooden Pallet Stack | 2.43 × 1.27 × 1.16 | 9,680 | 1.1 MB | No: not our pallet size |

#### 7. Other sources

- **Poly Haven:** licence checked; no specific asset selected.
- **Sketchfab:** not researched. Licences vary per model.

#### 8. Rules for integration (after approval)

1. One folder per model in `lolo_gazebo/models/`, with `model.config` and `model.sdf`.
2. Each third-party folder holds `LICENSE` and `ATTRIBUTION.md`: source URL, version or date, author, licence, changes made.
3. Record file size and triangle count after download, then update this catalog.
4. No runtime Fuel URLs in worlds, so they load offline.
5. Reject any file whose licence at download differs from this catalog.

#### 9. Update after the user added the Jetty files (2026-11-30)

- Triangle counts and sizes for the models proposed for use are in design §17; they replace "NM" for those models. The 17 GLB-based model folders each contain one GLB; most have embedded textures.
- Fuel licence listing checked for 12 models, including `Packing_Station` and `55gal_Drum`: all **CC BY 4.0** (owner OpenRobotics). This completes the check noted as missing in §2.
- The 12 listed models pass `gz sdf -k`. Mesh loading and appearance in Harmonic are still untested.

#### 10. Integration status (2026-11-30)

| Model | Status | Triangles | GLB file | Loaded and rendered in Harmonic |
|---|---|---|---|---|
| `Packing_Station` | Integrated, 3 instances | 3,474 | 2.41 MB | Yes |
| `Pallet_Jack` | Integrated | 3,839 | 1.40 MB | Yes |
| `55gal_Drum` | Integrated | 468 | 1.79 MB | Yes |
| `Cable_Spool` | Integrated | 1,116 | 1.50 MB | Yes |
| `Ladder` | Integrated | 1,516 | 1.25 MB | Yes; collision reaches 29 mm below the floor |
| `Hand_Cart` | Integrated | 2,908 | 0.59 MB | Yes |

Source, author, licences and changes are in each folder's `ATTRIBUTION.md`, with `LICENSE`. Model files are unchanged; placement and `static` are set in the world. "Yes" means the world loaded without mesh errors in the log and the demo views showed the scene; the objects were reviewed at the screenshot scale only. All other candidates: not integrated. This replaces the "proposed" and "untested" statements in §1 and §3 for these six.
