# Step 07: ROS 2 Control

| Item | Value |
|---|---|
| Date | 2026-12-03 (consolidation) |
| Consolidates | `ROS2_CONTROL_ARCHITECTURE.md`, `CONTROL_INTERFACE_MAPPING.md`, `HARDWARE_ABSTRACTION_DESIGN.md`, `DRIVETRAIN_CONTROL_DESIGN.md`, `FORKLIFT_LIFT_CONTROL_DESIGN.md`, `CONTROL_SAFETY_CONTRACT.md`, `STEP_07_PHASE1_REPORT.md`, `STEP_07_PHASE2_REPORT.md`, `STEP_07_PHASE3_REPORT.md`, `STEP_07_PHASE4_REPORT.md` (superseded by this file) |
| Status | Each part keeps its own status and date. **Statuses were not updated:** some parts predate later work (see the table below) |
| Related | [Project overview](PROJECT_OVERVIEW.md), [System architecture](SYSTEM_ARCHITECTURE.md) |

This file merges closely related documents into one (documentation rule of 2026-12-03). Each part is the original document unchanged except for heading levels (one level deeper) and links (rewritten to this file). No measured value, status or source tag was edited.

| Part | Original file | Title | Status line of that part |
|---|---|---|---|
| [1](#part-1-step-07-ros-2-control-architecture) | `ROS2_CONTROL_ARCHITECTURE.md` | Step 07: ROS 2 Control Architecture | **Inspection and proposal only. Awaiting approval. Nothing was changed, built or run in this step** |
| [2](#part-2-step-07-control-interface-mapping) | `CONTROL_INTERFACE_MAPPING.md` | Step 07: Control Interface Mapping | **Current state [V] and proposals [R]. Nothing was changed** |
| [3](#part-3-step-07-hardware-abstraction-design) | `HARDWARE_ABSTRACTION_DESIGN.md` | Step 07: Hardware Abstraction Design | **Approved C4, C5. Implemented in Phase 1 ([report](#part-7-step-07-phase-1-interface-cleanup-report)). The estimated limits stay in the common `controllers.yaml`, because mock uses them too. `real` is refused** |
| [4](#part-4-step-07-drivetrain-control-design) | `DRIVETRAIN_CONTROL_DESIGN.md` | Step 07: Drivetrain Control Design | **Proposal. Awaiting approval. No file was changed** |
| [5](#part-5-step-07-forklift-lift-control-design) | `FORKLIFT_LIFT_CONTROL_DESIGN.md` | Step 07: Forklift Lift Control Design | **Option A approved (C3). Supervisor implemented in Phase 2 and accepted 2026-12-02: [report](#part-8-step-07-phase-2-lift-supervisor-report). §4 describes the design; the implemented interface is the standard `SingleJointPosition` action (per-stage height)** |
| [6](#part-6-step-07-control-safety-contract-timeout-start-up-shutdown-emergency-stop) | `CONTROL_SAFETY_CONTRACT.md` | Step 07: Control Safety Contract (timeout, start-up, shutdown, emergency stop) | **Contract and mock implementation (Phase 3), accepted 2026-12-02. Phase 4 adds `lolo_safety`** |
| [7](#part-7-step-07-phase-1-interface-cleanup-report) | `STEP_07_PHASE1_REPORT.md` | Step 07 Phase 1: Interface Cleanup Report | **Accepted by you, 2026-12-02** |
| [8](#part-8-step-07-phase-2-lift-supervisor-report) | `STEP_07_PHASE2_REPORT.md` | Step 07 Phase 2: Lift Supervisor Report | **Accepted by you, 2026-12-02** |
| [9](#part-9-step-07-phase-3-timeout-start-up-shutdown-and-emergency-stop-contract) | `STEP_07_PHASE3_REPORT.md` | Step 07 Phase 3: Timeout, Start-up, Shutdown and Emergency-Stop Contract | **Accepted by you, 2026-12-02** |
| [10](#part-10-step-07-phase-4-lolo_interfaces-lolo_safety-and-the-motion-gate) | `STEP_07_PHASE4_REPORT.md` | Step 07 Phase 4: `lolo_interfaces`, `lolo_safety` and the Motion Gate | **Implemented and tested. Awaiting your review** |

## Part 1: Step 07: ROS 2 Control Architecture

| Item | Value |
|---|---|
| Date | 2026-12-02 |
| Status | **Inspection and proposal only. Awaiting approval. Nothing was changed, built or run in this step** |
| Related | [Hardware abstraction](#part-3-step-07-hardware-abstraction-design), [drivetrain](#part-4-step-07-drivetrain-control-design), [lift](#part-5-step-07-forklift-lift-control-design), [interface mapping](#part-2-step-07-control-interface-mapping), [system architecture §8](SYSTEM_ARCHITECTURE.md) |

The brief names the workspace `lolo_arm_forklift`. That folder does not exist; the project is `lolo_amr_forklift`.

**Tags:** [V] verified by reading a file, source or an earlier test result (cited) · [R] proposed, not approved · [A] assumption · TBD unknown. Values for the simulation are ESTIMATED or PROVISIONAL; none is a hardware value.

### 1. Prerequisites (actual state)

| Step | State found | Formal approval |
|---|---|---|
| 04, 05 Robot description | Implemented and tested | You approved the look and moved on; the 05 report has no sign-off line |
| 05A Sensor frames | Implemented | Report says "awaiting user review" |
| 06A Gazebo and warehouse | Implemented and tested | Reports say "awaiting review" |
| 06B Drivetrain and lift | Implemented and tested; lift fix and colour fix included | **Accepted by you, 2026-12-01** |
| 06C Sensor simulation | Implemented and tested. Open: IMU forward acceleration is missing; `full` is slow in the large warehouse | **Not yet accepted.** You were asked to check the Gazebo lidar panel and the window closing |
| 06D Full-system integration | **Does not exist.** No report, no package, no launch file | – |

**Blockers:** none for the design in this step. Control design needs 06B only. Record your decision on 06C before implementation starts. The packages `lolo_bringup`, `lolo_interfaces` and the others in the approved list do **not exist yet** (the workspace has `lolo_description`, `lolo_gazebo`, `lolo_controller` and a third-party `jetty_demo`).

### 2. Existing control architecture [V]

```mermaid
flowchart LR
    subgraph GZ["Gazebo Sim 8 process"]
        PHY["physics (DART)"]
        PLG["gz_ros2_control::GazeboSimROS2ControlPlugin<br/>= controller_manager, 100 Hz, sim time"]
        SYS["hardware: gz_ros2_control/GazeboSimSystem<br/>'lolo_gazebo_system'"]
        PHY <--> SYS
        PLG --> SYS
    end
    JSB["joint_state_broadcaster"]
    TC["tricycle_controller"]
    FC["fork_controller<br/>(joint_trajectory_controller)"]
    PLG --- JSB & TC & FC
    CMD["/tricycle_controller/cmd_vel<br/>TwistStamped"] --> TC
    ACT["action /fork_controller/follow_joint_trajectory"] --> FC
    JSB --> JS["/joint_states"]
    TC --> OD["/tricycle_controller/odom + TF odom to base_footprint"]
    RSP["robot_state_publisher"] --> TF["/tf, /tf_static"]
```

| Item | Finding | Source |
|---|---|---|
| Controller manager | Hosted **inside Gazebo** by the system plugin; 100 Hz; `use_sim_time`; `enforce_command_limits: true` | `lolo_controller/config/controllers_sim.yaml` |
| Hardware | One `<ros2_control type="system">` with plugin `gz_ros2_control/GazeboSimSystem`, **only when `use_sim:=true`**. The display model has no ros2_control tag | `lolo_description/urdf/ros2_control.xacro`, `lolo.urdf.xacro` |
| Controllers | `joint_state_broadcaster`, `tricycle_controller`, `fork_controller` | same YAML |
| Start-up | `lolo_controller/launch/controllers.launch.py` (one spawner, order as above). With sensors on, `lolo_gazebo` uses its own spawner with longer time limits, because the renderer stalls the simulation for more than 5 s | launch files, 06C record |
| Odometry | Only `tricycle_controller` publishes `odom` to `base_footprint` | 06B P4 test |
| Package state | `lolo_controller` has **no source code**: YAML, one launch file, README | file listing |
| Safety | No emergency-stop, watchdog or command multiplexer in the code | search of `src` |

### 3. Installed software and compatibility [V, installed packages]

| Package | Version | Note |
|---|---|---|
| `controller_manager`, `hardware_interface`, `controller_interface` | 4.48.1 | |
| `ros2_controllers` set (`tricycle_controller`, `joint_trajectory_controller`, `joint_state_broadcaster`, `diff_drive_controller`, `ackermann_steering_controller`, ...) | 4.42.1 | Older than the manager (4.48.1). Works in all 06B tests; keep in mind when updating |
| `gz_ros2_control` | 1.2.20 | Plugin file lists `GazeboSimSystem` and **deprecated `ign_ros2_control/IgnitionSystem` classes: do not use** |
| `mock_components` | in `hardware_interface` 4.48.1 | Plugin description and library present; **not yet used or tested here** |
| Gazebo Sim | 8.15.0 (Harmonic) | |
| Not installed | `gz_ros2_control_demos`, `ros2_control_test_nodes`, `topic_based_ros2_control` | Not needed; nothing will be installed without approval |

No Gazebo Classic plugin is used.

### 4. Component design

#### A. Controller manager [R]

| Topic | Proposal |
|---|---|
| Simulation | Keep the controller manager inside Gazebo (the only supported way for `gz_ros2_control`) |
| Mock and hardware | Standalone `ros2_control_node` with the same controller YAML. **Hardware: TBD** (needs the real hardware plugin) |
| Update rate | 100 Hz kept. A real value depends on the drive electronics (TBD) |
| Start-up order | `joint_state_broadcaster`, then drive, then lift; all with zero commands. Keep the long timeouts when rendering sensors are on |

#### B. Joint state broadcaster [V]
Publishes `/joint_states` (position, velocity; effort where the interface exists). Interfaces in [04_ROS2_CONTROL.md](#part-2-step-07-control-interface-mapping). Effort exists only for the two lift joints in simulation; **real effort feedback is TBD**.

#### C. Drivetrain controller
Keep `tricycle_controller`. Reasons and alternatives: [04_ROS2_CONTROL.md](#part-4-step-07-drivetrain-control-design).

#### D. Lift controller
Keep `joint_trajectory_controller` for now, and add a small lift supervisor. Reasons and alternatives: [04_ROS2_CONTROL.md](#part-5-step-07-forklift-lift-control-design).

### 5. Gazebo Harmonic integration check [V by file and by 06B/06C tests]

| Check | Result |
|---|---|
| Plugin compatibility | `gz_ros2_control-system` with `GazeboSimROS2ControlPlugin` loads; used in every 06B/06C run |
| Controller manager integration | Three controllers activate in the order above; 06B regression 40 of 40 tests pass with sensors off and with all sensors on (06C R1) |
| Joint interface mapping | Table in the interface mapping document; `fork_carriage_joint` has its **own** command in simulation (no mimic) |
| Simulation clock | One `/clock` publisher (bridge); controller manager and nodes use simulation time |
| Position command in simulation | The plugin has two non-standard parameters, `position_proportional_gain` (0.1) and `hold_joints` (true): a **position command is turned into a velocity command by a proportional rule**. This is a simulation detail; see [04_ROS2_CONTROL.md](#part-3-step-07-hardware-abstraction-design) §3 |
| Robot description | Same xacro for both; the controller YAML path is passed as `controllers_file` |
| Open | Throttled log messages "Command of at least one joint is out of limits" (steering during turns; lift at its lower limit). Their origin was **not investigated** in 06B or 06C |

### 6. Recommended architecture (summary)

| Layer | Simulation | Mock (no Gazebo) | Real hardware |
|---|---|---|---|
| Hardware component | `gz_ros2_control/GazeboSimSystem` | `mock_components/GenericSystem`, labelled **MOCK** | **Not designed in detail: hardware unknown** |
| Controllers, joint names, units | identical | identical | identical |
| Limits | ESTIMATED, in YAML overlay | same as simulation | **From hardware data only** |
| Supervision (timeout, lift coupling) | LOLO nodes in `lolo_controller` | same | same, plus a drive-level watchdog |

Details, files and risks are in the other four documents.

### 7. Safety summary

Software in this design is **not a certified safety function**. A real forklift needs a hardware emergency stop and rated safety devices. The application layer (`lolo_safety`, later) must not depend on the web application. Control keeps these rules: commands time out to zero, start-up moves nothing, limits are enforced twice (command and controller), and no controller can reset an emergency stop. See [04_ROS2_CONTROL.md](#part-4-step-07-drivetrain-control-design) §5.

### 8. Missing information

Motors, drivers, encoders, gear ratios, steering and lift actuators, communication interface, embedded controller, emergency-stop and brake wiring, real speed and acceleration limits, lift travel and speed, steering range and zero direction: **all UNKNOWN** (see overview §12 questions 4, 6, 9, 11, 12). Nothing in the project confirms any of them.

### 9. Implementation phases [R]

| Phase | Content | Needs |
|---|---|---|
| 0 | Record the 06C decision; fix document status lines | Your answer |
| 1 | **DONE and accepted 2026-12-02 ([report](#part-7-step-07-phase-1-interface-cleanup-report)).** Interface cleanup, no behaviour change: hardware variant argument and common joint macro in the xacro; controller YAML split into a common file and a simulation overlay; MOCK variant; investigate the "out of limits" messages | Edits in `lolo_description`, `lolo_controller`, `lolo_gazebo` |
| 2 | **Implemented and accepted 2026-12-02 ([report](#part-8-step-07-phase-2-lift-supervisor-report)).** Lift supervisor: one height command, equal stage positions enforced, travel and speed checks | New code in `lolo_controller` |
| 3 | **Implemented and accepted 2026-12-02 ([report](#part-9-step-07-phase-3-timeout-start-up-shutdown-and-emergency-stop-contract), [contract](#part-6-step-07-control-safety-contract-timeout-start-up-shutdown-emergency-stop)).** Command-timeout, start-up and shutdown behaviour; emergency-stop **interface contract** (documentation and mock only) | Phase 2 |
| 4 (changed) | **Phase 4 as approved 2026-12-02: `lolo_interfaces`, `lolo_safety`, motion gate, `SetLiftHeight`; implemented, awaiting your review ([report](#part-10-step-07-phase-4-lolo_interfaces-lolo_safety-and-the-motion-gate)).** The real hardware plugin moves to a later phase | **Hardware specification first** |
| 5 | System launch in `lolo_bringup` | Your approval to create the package |

Each phase is validated by tests whose results are recorded (the 06B regression of 40 tests is the baseline) and is approved separately.

### 10. Decisions needed

| # | Decision | Recommendation |
|---|---|---|
| C1 | Accept Step 06C (prerequisite record) | After your two checks |
| C2 | Keep `tricycle_controller` for drive | Yes |
| C3 | Lift: JTC plus supervisor, or a custom coupling controller | JTC plus supervisor first |
| C4 | Add the MOCK variant; no real-hardware plugin yet | Yes |
| C5 | Split the controller YAML (common plus overlay) | Yes |
| C6 | Create `lolo_bringup` and `lolo_interfaces` | **Changed 2026-12-02:** you asked for `lolo_interfaces` and `lolo_safety` (created in Phase 4). `lolo_bringup` is still not created |
| C7 | Permit edits in `lolo_description`, `lolo_controller`, `lolo_gazebo`, build, isolated tests and documents for Step 07 (exception to `CLAUDE.md`) | Your choice, phase by phase |

### References

- [ros2_control documentation, Jazzy](https://control.ros.org/jazzy/index.html)
- [gz_ros2_control, Jazzy](https://control.ros.org/jazzy/doc/gz_ros2_control/doc/index.html)
- Installed package versions and files read on 2026-12-02 (see §3)

## Part 2: Step 07: Control Interface Mapping

| Item | Value |
|---|---|
| Date | 2026-12-02 |
| Status | **Current state [V] and proposals [R]. Nothing was changed** |
| Related | [ROS 2 control architecture](#part-1-step-07-ros-2-control-architecture), [drivetrain](#part-4-step-07-drivetrain-control-design), [lift](#part-5-step-07-forklift-lift-control-design) |

### 1. Joints, interfaces and controllers (current, simulation) [V]

Source: `lolo_description/urdf/ros2_control.xacro` (macro `lolo_joint_interfaces`), `lolo_controller/config/controllers.yaml` (common), overlays `controllers_sim.yaml` and `controllers_mock.yaml`. Phase 1 [report](#part-7-step-07-phase-1-interface-cleanup-report).

| Joint | Type | Command interface | State interfaces | Controller | Limits (ESTIMATED / PROVISIONAL) |
|---|---|---|---|---|---|
| `drive_wheel_joint` | continuous | velocity | position, velocity | `tricycle_controller` (traction) | 4.76 rad/s (0.5 m/s) |
| `steering_joint` | revolute | position | position, velocity | `tricycle_controller` (steering) | ±1.5708 rad, 1.0 rad/s |
| `load_wheel_left_joint` | continuous | none | position, velocity | none | passive |
| `load_wheel_right_joint` | continuous | none | position, velocity | none | passive |
| `mast_lift_joint` | prismatic | position (0 to 1.0 m) | position, velocity, effort | `fork_controller` | 0.05 m/s |
| `fork_carriage_joint` | prismatic | position (0 to 1.0 m) | position, velocity, effort | `fork_controller` | 0.075 m/s |

Joint state broadcaster publishes all joints. Castors are fixed joints.

### 2. ROS interfaces [V]

| Interface | Type | Direction | Owner |
|---|---|---|---|
| `/tricycle_controller/cmd_vel` | `geometry_msgs/TwistStamped` (simulation time; `linear.x`, `angular.z` only) | in | `tricycle_controller` |
| `/tricycle_controller/odom` | `nav_msgs/Odometry` | out | `tricycle_controller` |
| TF `odom` to `base_footprint` | `tf2_msgs/TFMessage` | out | `tricycle_controller` (only publisher) |
| `/fork_controller/follow_joint_trajectory` | action `control_msgs/FollowJointTrajectory`; both lift joints, same positions | in | `fork_controller` |
| `/joint_states` | `sensor_msgs/JointState` | out | `joint_state_broadcaster` |
| `/controller_manager/*` | services | – | controller manager |
| `/clock` | `rosgraph_msgs/Clock` | out | Gazebo bridge |

Sensor interfaces: see [02_SENSORS.md](02_SENSORS.md#part-4-step-06c-sensor-topic-mapping).

### 3. Mapping by hardware variant

| Joint interface | `gz` (now) | `mock` [R] | `real` |
|---|---|---|---|
| All joints in §1 | `GazeboSimSystem` | `GenericSystem`, same interfaces | **TBD** |
| Position command of steering and lift | Proportional velocity rule | Copied to state | TBD (actuator unknown) |
| Effort state | Physics | Not provided unless configured | UNKNOWN |
| Safety state (`estop_active`, brake) | Not simulated | Mock value, if approved | **Interface UNKNOWN**; read-only by design |

### 4. Proposed additions [R]

| Addition | Interface | Needs |
|---|---|---|
| Lift supervisor | Implemented (Phase 2): `/lift_supervisor/set_height` (`SingleJointPosition`), `/lift_supervisor/state`, `/lift_supervisor/clear_fault`. Phase 4 added `/lift_supervisor/set_fork_height` (`lolo_interfaces/action/SetLiftHeight`) and `/lift_supervisor/status` (`LiftStatus`); the motion gate publishes `/lolo_safety/state` | Phase 2 review |
| Command-loss behaviour | Timeout to zero (500 ms, PROVISIONAL) | Phase 3 |
| Safety state | Read-only `gpio` state in the interface macro, mock only | Hardware information |
| Controller state reporting | Diagnostics from controller manager | `lolo_diagnostics` (later) |

### 5. Rules

Names, units (m, rad, s, m/s, rad/s, N) and signs stay the same in every variant. A controller must not be given a command interface that the hardware component does not export. Limits come from one place per variant and are labelled with their class.

## Part 3: Step 07: Hardware Abstraction Design

| Item | Value |
|---|---|
| Date | 2026-12-02 |
| Status | **Approved C4, C5. Implemented in Phase 1 ([report](#part-7-step-07-phase-1-interface-cleanup-report)). The estimated limits stay in the common `controllers.yaml`, because mock uses them too. `real` is refused** |
| Related | [ROS 2 control architecture](#part-1-step-07-ros-2-control-architecture), [interface mapping](#part-2-step-07-control-interface-mapping) |

### 1. Goal

The controllers, joint names, units and ROS interfaces stay the same in simulation, with mock hardware, and on the real robot. Only the hardware component, its parameters and the limits change.

```mermaid
flowchart TB
    subgraph APP["Same everywhere"]
        CTRL["controllers: tricycle_controller, fork_controller,<br/>joint_state_broadcaster (+ lift supervisor)"]
        IF["joint interfaces (one common xacro macro)"]
        CTRL --- IF
    end
    IF --> GZ["gz: gz_ros2_control/GazeboSimSystem<br/>simulation only"]
    IF --> MK["mock: mock_components/GenericSystem<br/>labelled MOCK, no physics"]
    IF -.-> RL["real: LOLO SystemInterface plugin<br/>NOT DESIGNED: hardware unknown"]
    RL -.-> HW["motor drivers, encoders, lift actuator,<br/>embedded controller, safety I/O (all UNKNOWN)"]
```

### 2. Current state [V]

The hardware block is written directly in `ros2_control.xacro` with the Gazebo plugin, and it exists only with `use_sim:=true`. The controller YAML mixes controller settings, Gazebo plugin parameters and simulation estimates in `controllers_sim.yaml`.

### 3. Differences that the abstraction must hide or expose

| Item | Simulation (`gz`) | Real hardware |
|---|---|---|
| Position command (steering, lift) | Turned into a velocity command by a proportional rule (`position_proportional_gain` 0.1) with `hold_joints` | Behaviour of the real drive or valve: **UNKNOWN** |
| Feedback | Exact joint states from physics (optionally with noise later) | Encoder or sensor values with delay and quantisation: UNKNOWN |
| Effort feedback | Available for the lift joints | Maybe none (UNKNOWN) |
| Limits | Estimated values in the URDF and YAML | Datasheet values only |
| Clock | Simulation time | System time |

A controller tuned on the simulation proportional rule **must not** be assumed to work on hardware.

### 4. Proposed structure [R]

| Part | Proposal |
|---|---|
| Joint interfaces | One xacro macro `lolo_joint_interfaces` in `lolo_description`, used by every variant. The current joint list moves there unchanged |
| Hardware selection | New xacro argument `hardware` with values `gz` (default for `use_sim:=true`), `mock`; `real` is **rejected with a clear message** until a plugin exists |
| `mock` variant | `mock_components/GenericSystem`, which is installed and part of `hardware_interface`. It echoes commands to states. **Purpose:** test controller configuration, start-up and the supervisor without Gazebo. **It says nothing about real hardware** and is named and logged as MOCK |
| Controller files | `controllers.yaml` (types, joint names, kinematic parameters: common), `controllers_sim.yaml` (overlay: sim time, plugin parameters, estimated limits). Files are layered by listing several parameter files |
| Limits | Estimated limits live only in the overlay and the simulation xacro properties, marked ESTIMATED. A real overlay will come from data |
| Package ownership | `lolo_description`: interfaces macro and hardware selection. `lolo_controller`: controller YAML, supervisors. `lolo_gazebo`: Gazebo plugin parameters and launch |

No fake hardware interface is created that claims to represent real hardware.

### 5. Real hardware: what is missing

No component below is known. Each needs a specification before any plugin is written.

| Component | Needed information |
|---|---|
| Drive and steering motors, drivers | Model, interface (CAN, EtherCAT, serial, analogue), command and feedback units, limits |
| Encoders | Type, resolution, zero, absolute or incremental |
| Lift actuator | Hydraulic or electric, command type, speed, sensor for height, limit switches |
| Embedded controller / MCU | Type, firmware owner, protocol, update rate, watchdog |
| Power, brake, emergency stop | Wiring, which signals reach the computer, reset rules, battery data |
| Compute | Real-time capability, connection to the drives |

**Plan for later [R]:** a `hardware_interface::SystemInterface` plugin in `lolo_controller` (C++), with the transport hidden behind a small class so that the protocol can change. A safety state exposed as read-only `gpio` state (for example `estop_active`) and no command that can clear it. This is a **contract only**; there is no implementation and no simulation of it until the hardware is known.

### 6. Risks

| Risk | Effect |
|---|---|
| Simulation hides latency, slip, hydraulics and sensor faults | Good simulation results do not prove hardware behaviour |
| Mock states follow commands exactly | Tests with mock cannot find tuning problems |
| Splitting YAML changes working files | Regress the 40 baseline tests before and after; keep the old behaviour |
| Hardware spec arrives late | Phase 4 waits; nothing else depends on it |

### 7. Safety considerations

The read-only emergency-stop state contract and its mock-only implementation are in [04_ROS2_CONTROL.md](#part-6-step-07-control-safety-contract-timeout-start-up-shutdown-emergency-stop) (Phase 3).

Hardware safety interfaces (emergency stop, brake, safety controller) are outside software control. The abstraction may report them and must stop commanding when they are active. It must never reset them. Software here is not a certified safety function.

## Part 4: Step 07: Drivetrain Control Design

| Item | Value |
|---|---|
| Date | 2026-12-02 |
| Status | **Proposal. Awaiting approval. No file was changed** |
| Related | [ROS 2 control architecture](#part-1-step-07-ros-2-control-architecture), [interface mapping](#part-2-step-07-control-interface-mapping), [drivetrain physics (06B)](03_GAZEBO.md#part-3-step-06b-drivetrain-physics-design) |

Classes: CONFIRMED (from CAD), PROVISIONAL, ESTIMATED, UNKNOWN. A CAD value is not a hardware measurement.

### 1. Actual configuration

| Item | Finding | Class |
|---|---|---|
| Layout | One wheel at +X that is steered and driven; two passive load wheels on the axle at x = 0; two castors beside the drive unit. A **tricycle**, not differential drive and not Ackermann | PROVISIONAL (geometry; you described it as a swerve-like main wheel) |
| Joints | `steering_joint` (revolute, Z), `drive_wheel_joint` (continuous, Y), `load_wheel_left_joint`, `load_wheel_right_joint` (continuous, passive); castors are fixed joints | CONFIRMED in the model |
| Drive wheel | Ø210 × 80 mm; load wheels Ø200; castors Ø100 | CONFIRMED (CAD) |
| Wheelbase 0.804 m; load-wheel track 0.780 m | | PROVISIONAL |
| Steering range ±90° | | PROVISIONAL (user value; real range UNKNOWN) |
| Steering zero direction, axis offset (trail) | Trail assumed zero | UNKNOWN |
| Motors, gearbox, encoders, brake, drivers | A part named `Main_Wheel_Motor` exists in the CAD; nothing else is known | UNKNOWN |

### 2. Controller selection

| Candidate | Fits? | Reason |
|---|---|---|
| **`tricycle_controller`** (installed 4.42.1) | **Yes** | One steered traction wheel: commands drive velocity and steering position, publishes odometry. Its equations match the layout (`SYSTEM_ARCHITECTURE.md` §8.2, checked against its source in Step 04) |
| `diff_drive_controller` | No | Two independently driven wheels; does not describe a steered wheel |
| `ackermann_steering_controller` / `tricycle_steering_controller` | No | They expect traction wheels on a fixed axle plus a steered wheel; here the traction wheel is the steered one |
| LOLO-owned controller | Later, only if needed | Reason would be to hold the steering angle at zero speed (see §4); not needed to start |

Verified in simulation (06B, accepted): 2 m straight within 1 mm, arcs, 87° pivot, acceleration and braking at the set limits, 40 of 40 regression tests with sensors on and off.

### 3. Interfaces [V, `ros2_control.xacro`]

| Joint | Command | State |
|---|---|---|
| `drive_wheel_joint` | velocity | position, velocity |
| `steering_joint` | position | position, velocity |
| `load_wheel_left_joint`, `load_wheel_right_joint` | none | position, velocity |

Controller input: `/tricycle_controller/cmd_vel` (`geometry_msgs/TwistStamped`); only `linear.x` and `angular.z` are used. Output: `/tricycle_controller/odom`, TF `odom` to `base_footprint` (the only publisher).

### 4. Limits and behaviour

All values are for **simulation**. None may be reused on hardware.

| Parameter | Value | Class | Needed to confirm |
|---|---|---|---|
| Maximum speed | 0.5 m/s (wheel 4.76 rad/s at r = 0.105 m) | ESTIMATED | Motor and drive data, safety assessment |
| Acceleration / deceleration | 0.3 / 0.5 m/s² (wheel 2.86 / 4.76 rad/s²) | ESTIMATED | Braking tests on the real machine, with and without load |
| Steering range | ±1.5708 rad | PROVISIONAL | Mechanical stops, sensor zero |
| Steering speed | 1.0 rad/s | ESTIMATED | Actuator data |
| Wheel radius for odometry | 0.105 m (CAD design radius) | PROVISIONAL | Loaded rolling radius, measured |
| Wheel torque and steering torque limits | 100 N·m, 150 N·m (physics only; not in the controller) | ESTIMATED | Motor data |
| Command timeout | 500 ms | PROVISIONAL | Stopping-distance analysis |

Known behaviour of the controller (06B):

| Behaviour | Effect | Handling |
|---|---|---|
| A zero command steers the wheel back to 0° | Stopping in a curve straightens the path (6 mm sideways in D11) | Accept for now; reconsider a LOLO controller if the stopping footprint matters |
| Odometry from four 90° pivots: 383 mm and 21° error | Pivot slip is a likely cause; **not isolated** | Do not rely on wheel odometry alone |
| Drive speed is scaled down while the steering error is large | Slower response to big steering changes | Planner must know it |
| Drive and steering limits are applied independently | Inconsistent motion when one clamps | Keep requests inside limits upstream |
| In simulation, steering at its 1.0 rad/s limit trails its command by about 0.1 rad | "Command of at least one joint is out of limits" messages for `steering_joint` during fast turns | See Part 7 section 1a (cause partly open); not a fault |

### 5. Safety considerations

Phase 3 measured the timeout, start-up and shutdown behaviour in simulation and defined the emergency-stop contract: see [04_ROS2_CONTROL.md](#part-6-step-07-control-safety-contract-timeout-start-up-shutdown-emergency-stop). The drive command gate is **not implemented** (needs `lolo_safety`).

| Item | Design [R] |
|---|---|
| Command timeout | Keep the controller timeout at 500 ms; later add a drive-level watchdog (hardware). A software timeout alone does not cover a frozen computer |
| Single command source | Only one node may publish to the controller. The motion gate now exists in `lolo_safety` (Phase 4, optional, simulation and mock); a multiplexer does not |
| Start-up | Controllers start with zero velocity and the steering held where it is; nothing moves until a command arrives |
| Shutdown | Zero command first, then deactivate. On real hardware a brake or a hold must be defined (UNKNOWN) |
| Emergency stop | **Hardware function.** The control layer may read its state and must refuse to move while it is active; it must never clear it. Interface: UNKNOWN |
| Limits | Enforced in the controller and again by `enforce_command_limits`. **Not a certified safety function** |

### 6. Open questions

Real steering range, zero and axis offset; which motors drive and steer; encoder type and resolution; brake behaviour; real speed and braking limits; castor behaviour (overview §12 questions 3–5, 11–12).

## Part 5: Step 07: Forklift Lift Control Design

| Item | Value |
|---|---|
| Date | 2026-12-02 |
| Status | **Option A approved (C3). Supervisor implemented in Phase 2 and accepted 2026-12-02: [report](#part-8-step-07-phase-2-lift-supervisor-report). §4 describes the design; the implemented interface is the standard `SingleJointPosition` action (per-stage height)** |
| Related | [ROS 2 control architecture](#part-1-step-07-ros-2-control-architecture), [interface mapping](#part-2-step-07-control-interface-mapping), [lifting simulation design (06B)](03_GAZEBO.md#part-4-step-06b-forklift-lifting-simulation-design) |

### 1. Actual mechanism

| Item | Finding | Class |
|---|---|---|
| Outer mast fixed to the chassis; inner mast moves; carriage moves on the inner mast | Two stages | PROVISIONAL (CAD geometry; you confirmed a two-stage fork) |
| Joints | `mast_lift_joint` (prismatic, Z, `base_link` to `mast_inner_link`), `fork_carriage_joint` (prismatic, Z, `mast_inner_link` to `fork_carriage_link`) | CONFIRMED in the model |
| Travel | 0 to 1.0 m **per stage** (forks 0 to 2.0 m) | PROVISIONAL (your value) |
| Chain reeving | CAD suggests 2:1; stages are probably linked | PROVISIONAL |
| Fork height | tine top above floor = 0.045 m + `mast_lift_joint` + `fork_carriage_joint` | Model formula |
| Actuator type (hydraulic or electric), speed, force, sensing, limit switches | – | **UNKNOWN** |
| Tilt, reach, side shift | None seen in CAD | UNKNOWN |

### 2. Current implementation [V]

| Item | Value |
|---|---|
| Simulation model | **No mimic.** Both joints have a position command (0 to 1.0 m) and their own state. A mimic made one overload fail without notice (06B lift fix) |
| Controller | `joint_trajectory_controller` named `fork_controller`, both joints, command `position`, states `position` and `velocity` |
| Command | Action `/fork_controller/follow_joint_trajectory`; **every goal must give both joints the same positions**; nothing enforces it |
| Following-error limits | Mast 0.05 m, carriage 0.015 m; goal tolerance 0.005 m |
| Speed | The controller does **not** limit speed; the caller must allow enough time (full 1.0 m about 35 s) |
| Overload | The goal aborts when a stage cannot follow; nothing lowers the forks; the check works only during a goal |
| Results | 130 kg lifts; 136, 140 and 150 kg abort and recover; stage difference 0.48 mm unloaded |

### 3. Options

| Option | For | Against |
|---|---|---|
| **A. JTC (kept) plus a lift supervisor node** [R] | Standard action, interpolation and tolerances already tested; the supervisor adds what is missing; no controller code | Two layers; the supervisor must not be bypassed |
| B. Custom chainable controller owning both joints | One height reference; coupling enforced at 100 Hz | New C++ code and tests; loses the standard action unless rebuilt |
| C. `forward_command_controller` / position controllers | Very simple | No profiling or goal checking |
| D. Re-introduce the mimic joint | One command | Failed the overload test; hides a stalled stage; the real linkage is unconfirmed |
| E. Effort or velocity command | Closer to some real actuators | Actuator unknown; no basis to choose |

Do not choose by habit: the lift is not a wheel, and the real actuator may be hydraulic, where position or velocity commands through a valve behave differently.

### 4. Proposed lift supervisor (Phase 2) [R]

| Function | Behaviour |
|---|---|
| Single command | Height `h` per stage, or fork height with the 0.045 m offset; always sends the **same position to both joints** |
| Speed profile | Time computed from the speed limit (rule in the README), so goals cannot be too fast |
| Checks | Travel limits 0 to 1.0 m; stage difference limit; following error (already in JTC) |
| Fault | Overload or stalled stage: stop the goal, report, **hold**; lowering only on a new command (current behaviour; automatic lowering would be a safety decision) |
| Interface | First the standard `FollowJointTrajectory` action (no new package); the custom `SetLiftHeight` action now exists in `lolo_interfaces` (Phase 4, next to the standard action) |
| Feedback | Height, both stage positions, state (idle, moving, fault) |

Interlocks with driving (no driving while the forks are high, speed limits with load) belong to `lolo_safety` and `lolo_task_manager` later. Their limits are UNKNOWN.

### 5. Control limits

| Parameter | Value (simulation) | Class | Needed to confirm |
|---|---|---|---|
| Travel per stage | 0 to 1.0 m | PROVISIONAL | Real stroke and stops |
| Lift speed | 0.05 m/s mast, 0.075 m/s carriage (headroom) | ESTIMATED | Actuator data |
| Effort | 3000 N and 2000 N (physics) | ESTIMATED | Actuator and mass data |
| Stage difference allowed | tested 0.48 mm; limit not defined | TBD | Mechanical tolerance |
| Rated payload and load centre | – | **UNKNOWN** | Do not state a capacity |
| Hold at power loss | – | UNKNOWN | Hydraulic or brake design |

The 130 kg result is a simulation result with estimated mass, friction and limits. It is not a load capacity.

### 6. Safety considerations

A lowered or lifted fork under load is hazardous. The software lift check is **not an overload protection** and not a certified safety function. A real lift needs hardware limits and rated protection (valve, brake or relief; exact devices UNKNOWN). The supervisor must not hide a stalled stage, as the mimic joint did.

### 7. Open questions

Actuator type and sensing; real stroke; linkage ratio and whether stages are driven separately; speed limits; behaviour on stop and power loss; payload rating.

## Part 6: Step 07: Control Safety Contract (timeout, start-up, shutdown, emergency stop)

| Item | Value |
|---|---|
| Date | 2026-12-02 |
| Status | **Contract and mock implementation (Phase 3), accepted 2026-12-02. Phase 4 adds `lolo_safety`** |
| Related | [Phase 3 report](#part-9-step-07-phase-3-timeout-start-up-shutdown-and-emergency-stop-contract), [drivetrain design §5](#part-4-step-07-drivetrain-control-design), [lift design](#part-5-step-07-forklift-lift-control-design), [hardware abstraction](#part-3-step-07-hardware-abstraction-design) |

**This is not a safety function.** Software here cannot replace a hardware emergency stop, brake or rated safety devices. A web or network failure must never disable low-level protection. All numbers are simulation values (ESTIMATED), not hardware values.

Tags: [V] verified by a test run in this phase (simulation or mock, as stated) · [R] proposed contract · UNKNOWN needs hardware information.

### 1. Command timeout (drive) [V in Gazebo, 2026-12-02]

`tricycle_controller` `cmd_vel_timeout` = 500 ms (PROVISIONAL). Measured in Gazebo from 0.5 m/s:

| Quantity | Value (simulation) |
|---|---|
| Wheel starts to slow after the last command | 0.57 s |
| Wheel below 0.05 rad/s | 1.50 s after the last command |
| Distance travelled after the last command | 0.507 m |
| Steering at the end | 0 degrees (zero command steers the wheel straight) |

These come from the estimated 0.5 m/s² deceleration limit and the timeout. A real stopping distance needs the real drive, brake and load: **UNKNOWN**. A software timeout does not cover a frozen computer; a drive-level watchdog needs the hardware (UNKNOWN).

### 2. Start-up [V in mock and Gazebo]

With the controllers active and **no command**, nothing moves: over 10 s every joint position change was 0.000000 and every speed 0.000000; odometry did not change; the lift supervisor reports `IDLE` (`test/startup_check.py`). The lift supervisor starts in `IDLE` and moves only on a goal.

### 3. Shutdown and loss of components

| Situation | Behaviour | Source |
|---|---|---|
| Safe stop | `safe_stop.py`: zero command until the wheel has stopped, refuse while the lift is `MOVING` (unless `--force`), then deactivate `tricycle_controller`, `fork_controller`, `joint_state_broadcaster` | mock and Gazebo [V] |
| Controller deactivated while driving (Gazebo) | The wheel went to 0 rad/s within 1 s (the simulation holds zero) | [V] |
| Hardware behaviour at deactivation or power loss | Brake, hold or coast: **UNKNOWN** | – |
| Lift supervisor stops during a move | `fork_controller` finishes its trajectory and holds (0.3 m goal reached and held after the supervisor was killed) | [V] Gazebo |
| Fault of the lift supervisor | Hold, report `FAULT`; **no automatic lowering** | [V] |
| **Re-activating `tricycle_controller` in Gazebo** | **Crashes the simulation** (segmentation fault in `TricycleController::update`, 4 of 4 tries; deactivation alone is fine; works with mock hardware). Installed ros2_controllers 4.42.1 with gz_ros2_control 1.2.20; root cause not isolated. **Do not re-activate in Gazebo; restart the simulation** | [V] |

### 4. Emergency-stop interface contract [R], mock only

| Item | Contract |
|---|---|
| Signal | `safety/estop_active` (a `gpio` state interface), value 1.0 = emergency stop active, 0.0 = released |
| Direction | **Read only** for all software. No controller or node may write it, and no software command clears it. Release is done on the hardware |
| Source | Real source: **UNKNOWN** (wiring, which signals reach the computer, reset rules). Today it exists in the **mock** hardware only; the Gazebo variant has none |
| Publication | `joint_state_broadcaster` publishes it on `/dynamic_joint_states` |
| Unknown or stale | If the state has never been received, or was not received for 1 s, it counts as **active** (fail-safe) |
| While active | Control refuses new motion commands and holds what it can |
| After release | **No automatic restart.** A deliberate clear is needed (`/lift_supervisor/clear_fault`) |
| Test only | `mock.launch.py estop_test:=true` starts `estop_test_controller` (a `GpioCommandController`) that can set the MOCK value. This exists **only for tests**. Real hardware has no such command |

Implemented now: the **lift supervisor** (`estop_enabled:=true`) refuses goals, cancels a running goal, holds, reports `FAULT: emergency stop active`, refuses to clear while the stop is active or the state is lost, and never writes the signal (32 mock checks, `test/lift_supervisor_check.py --estop`).

**Drive command gate:** implemented in Phase 4 (§4a), optional (`safety_gate`), simulation and mock only. Without the gate the drive is **not covered** in software; only its 500 ms command timeout applies.

### 4a. Motion gate and SafetyState (Phase 4) [V in mock and Gazebo, 2026-12-02]

`lolo_safety/motion_gate` closes the drive gap of §4. **Not a certified safety function.**

```
your node -> /lolo_safety/cmd_vel_in -> motion_gate -> drive controller
                      emergency-stop state (read only) ->  /lolo_safety/state (SafetyState)
```

| Rule | Behaviour (tested) |
|---|---|
| Motion not allowed (zero is sent) | State unknown or older than 1 s (counts as active), stop active, reset required, or input older than 0.5 s |
| Reset | After a stop (active, or state lost after it was known) the gate stays blocked until a deliberate `/lolo_safety/reset`. Refused while active or not valid. A start-up "unknown" before the first reading does not latch |
| Never | The gate and the supervisor never write or clear the stop signal |
| Sources | `mock` (gpio of the mock hardware) and `sim` (the SIMULATED `sim_estop` node, a test tool). `SOURCE_HARDWARE` exists in the message but has **no implementation**: signal UNKNOWN |
| Lift supervisor | With `safety_state_enabled` it reads `SafetyState` and refuses and faults when motion is not allowed. Its fault must be cleared on purpose after the gate reset |
| Bypass | The drive controller can still be commanded directly unless `robot_sim.launch.py safety_gate:=true` is used, which remaps the controller input behind the gate (tested: a direct command has no effect). Default is off |

Still not covered: protective fields, speed limits, a command multiplexer, `safety_supervisor`, and a drive-level hardware watchdog. The web application plays no part in any of this.

### 5. Open questions

Real emergency-stop wiring and reset rules; brake or hold at power-down; real stopping distance and load effect; lift behaviour at power loss; drive watchdog; whether the controller crash on re-activation is a controller or plugin defect (and whether a newer ros2_controllers fixes it; nothing was installed).

## Part 7: Step 07 Phase 1: Interface Cleanup Report

| Item | Value |
|---|---|
| Date | 2026-12-02 |
| Status | **Accepted by you, 2026-12-02** |
| Scope | `lolo_description`, `lolo_controller`, `lolo_gazebo` (approved C7, Phase 1 only) |
| Related | [Control architecture](#part-1-step-07-ros-2-control-architecture), [hardware abstraction](#part-3-step-07-hardware-abstraction-design), [interface mapping](#part-2-step-07-control-interface-mapping) |
| Backups | `~/lolo_backups/step07_phase1/` (changed files, baseline models, baseline parameters, SHA-256 manifest) |

### 1. Step 1.0: the "Command of at least one joint is out of limits" messages [V, run in isolated Gazebo and mock]

| Finding | Evidence |
|---|---|
| The message is printed by the controller manager when the joint limiter reports that it changed **anything** about a command: position, velocity or acceleration | `hardware_interface` `resource_manager.cpp` (Jazzy branch): `limiter.enforce(...)` returned true; message throttled to once per second |
| Lift joints: tiny position clamps at the travel ends | `mast_lift_joint` command -0.000003 to 0.000000, 1.000125 to 1.000000 (test F6) |
| Lift joints: the **speed limit is really enforced** | In mock, a goal of 0.5 m in 5 s (0.1 m/s) made the mast follow at 0.05 m/s (its limit) while the carriage (limit 0.075 m/s) ran ahead; the 0.015 m tolerance aborted the goal. With 15 s the goal passed |
| Steering: printed command equals the limited position | 7 messages in P2, F2, D5, D6; the printed value is only the position part, so the part that was limited (velocity or acceleration) is not shown |
| No behaviour change was needed or made | All motion tests still pass |

**Conclusion:** the messages are the speed and acceleration limits working, not a fault. They confirm the rule "give each lift goal enough time". The steering cause (velocity or acceleration part) is **not isolated**; it does not affect any result.

#### 1a. Steering messages during Nav2 driving (2026-12-17, user's log, simulation)

Two messages from one Nav2 goal in the v2 warehouse (the goal ended with "Reached the goal!"):

| | Actual position | Actual velocity | Command | Command minus actual |
|---|---|---|---|---|
| Message 1 | -1.0010 rad | 0.039 rad/s | -1.0075 rad | -0.0065 rad |
| Message 2 | -0.3344 rad | **0.9997 rad/s** | -0.2345 rad | **+0.0999 rad** |

- **Message 2 [D, calculated from the logged numbers].** The steering is moving at 1.0 rad/s, the speed limit of `steering_joint` (`sim_limits.yaml`, `controllers.yaml`), while the command is 0.1 rad ahead. The simulated plugin turns a position error into a velocity: 0.1 (`position_proportional_gain`) x 100 Hz x error, so 10 x error. At 1 rad/s the steering therefore trails its command by about 0.1 rad, which matches the log. The limiter then reports the command as limited. The checked limit is probably the velocity limit, but that part is **not confirmed**, because the message prints only the position.
- **Message 1 [A].** The lead is only 0.0065 rad at 0.04 rad/s, so the velocity limit does not explain it. An acceleration limit or the controller's own limiter may. **Not isolated.**
- **Effect.** No fault and no stop: the command is clamped, as in section 1 above, and the goal succeeded. The steering follows a fast turn request late, so tight turns are tracked less well. Whether this adds to the path-following problems in the navigation recordings is **not shown**; see [08_NAVIGATION.md](08_NAVIGATION.md) section 11.
- **Do not hide it by switching `enforce_command_limits` off.** It is the approved simulation limit (C2). A live test with `ros2 param set /controller_manager enforce_command_limits false` only shows whether the message goes away; set it back to `true` afterwards.

Options to reduce it [R, not approved, none tested]:

| Option | Change | Expected effect / risk |
|---|---|---|
| A | Lower `steering.max_velocity` in `controllers.yaml` (now 1.0 rad/s), for example to 0.6 | Smaller lead; slower steering |
| B | Raise `position_proportional_gain` in `controllers_sim*.yaml` (now 0.1), for example to 0.3 | The simulated steering follows closer. Check for oscillation. Simulation detail only; the real actuator is unknown |
| C | Raise the steering velocity in `sim_limits.yaml` (now 1.0 rad/s, ESTIMATED) | Limit and controller must stay consistent; the real value is TBD |

To isolate the cause, record `/joint_states` (steering position and velocity) and the steering command during a turn, and compare the three values per 0.01 s cycle.

### 2. Changes

| File | Change |
|---|---|
| `lolo_description/urdf/ros2_control.xacro` | Joint list moved unchanged into macro `lolo_joint_interfaces`. Hardware block chosen by `hardware`: `gz` (`GazeboSimSystem`) or `mock` (`mock_components/GenericSystem`, `calculate_dynamics`) |
| `lolo_description/urdf/lolo.urdf.xacro` | New args `hardware` (default `gz`) and `controllers_common_file`. `real` and unknown values stop with a clear message. `mock` needs `use_sim:=true`. Gazebo files included only for `gz` |
| `lolo_description/urdf/gazebo.xacro` | Plugin loads `controllers_common_file` first (if given), then `controllers_file` |
| `lolo_controller/config/controllers.yaml` (new) | Common settings. Values copied unchanged |
| `lolo_controller/config/controllers_sim.yaml` | Now an overlay: `use_sim_time`, `gz_ros_control` settings |
| `lolo_controller/config/controllers_mock.yaml` (new) | Overlay: system time |
| `lolo_controller/launch/mock.launch.py` (new) | MOCK launch without Gazebo |
| `lolo_controller/test/mock_controller_check.py` (new) | 11 checks |
| `lolo_gazebo/launch/robot_sim.launch.py` | Passes `hardware:=gz` and the two YAML files |
| READMEs | `lolo_controller`, `lolo_description` |

Not changed: meshes, CAD, controller values, lift behaviour, packages. No supervisor. No real hardware plugin.

### 3. Test results

| # | Test | Result |
|---|---|---|
| 1 | Generated models `use_sim` with sensors `off`, `light`, `full`, and the display model, compared with the saved baseline (ignoring the generator header line) | **Identical** |
| 2 | `check_urdf` for the simulation and mock models | Pass |
| 3 | Error cases: `hardware:=real`, `hardware:=foo`, `hardware:=mock` without `use_sim` | Each stops with a clear message |
| 4 | Gazebo launch: parameters of `controller_manager`, `tricycle_controller`, `fork_controller`, `joint_state_broadcaster`, `gz_ros_control` dumped and compared with the baseline dump | **All five identical** |
| 5 | Mock launch, `mock_controller_check.py` | **11 of 11 pass**; clean shutdown |
| 6 | 06B baseline in Gazebo, sensors `off`, isolated (see note) | **38 PASS, 0 FAIL**, 3 INFO (P2 joints, D11, F4 tilt) |

Note on test 6: the runs covered P2, P4, D1, D3–D7, D9, D11, F1–F6, F8, H1–H4, H7, H9 and H10 (H5, H6 and H8 are reported inside H3/H4; H10 needs the spawn `x:=-7.4 y:=2.064 yaw:=1.5708`). The earlier record says "40 pass"; the old logs were lost in a restart, so the count of 40 **cannot be reproduced line by line** and may have been counted differently. Every test ID ran with no failure. Test 6 with sensors `full` was **not rerun**: the `full` model and all controller parameters are identical to the baseline (tests 1 and 4).

Tool issue found (not fixed, outside this phase): `validate_physics.py` hides the Python traceback when a test name does not exist (`os._exit` in `finally`), so a wrong name ends the run silently.

### 4. Limits of this result

- MOCK states follow commands exactly. The mock tests show configuration and start-up work. They say nothing about real hardware, tuning or physics.
- The mock lift ignores effort; the `enforce_command_limits` speed limit applies in mock as in Gazebo.
- No real hardware readiness is claimed. Motors, drivers, encoders and actuators are unknown.

### 5. Documents to update when you accept

`04_ROS2_CONTROL.md` (phase table), `04_ROS2_CONTROL.md` (limits stay in the common file because mock uses them too), `04_ROS2_CONTROL.md` (file names). Status lines were updated now.

## Part 8: Step 07 Phase 2: Lift Supervisor Report

| Item | Value |
|---|---|
| Date | 2026-12-02 |
| Status | **Accepted by you, 2026-12-02** |
| Scope | `lolo_controller`, `lolo_gazebo` (approved C3, C7; Phase 2 only). `lolo_interfaces` was **not** created (C6) |
| Related | [Lift control design](#part-5-step-07-forklift-lift-control-design), [Phase 1 report](#part-7-step-07-phase-1-interface-cleanup-report) |
| Backups | `~/lolo_backups/step07_phase2/` (files changed in this phase, SHA-256 manifest) |

### 1. What was built

`lolo_controller/scripts/lift_supervisor.py` (Python, `rclpy`). It keeps `joint_trajectory_controller` (`fork_controller`) and adds one command that always sends the **same position to both stages**. The mimic joint was not reintroduced.

| Interface | Content |
|---|---|
| Action `/lift_supervisor/set_height` | Standard `control_msgs/action/SingleJointPosition`. `position` = height of **each stage**, 0 to 1.0 m. Fork tine top = 0.045 m + 2 x position |
| Topic `/lift_supervisor/state` (latched) | `IDLE`, `MOVING`, `FAULT: reason` |
| Service `/lift_supervisor/clear_fault` | `std_srvs/Trigger`; only in FAULT; does not move the forks |

| Function | Behaviour | Values (all ESTIMATED) |
|---|---|---|
| Position limits | Goals outside travel, NaN, or no fresh joint states are **rejected** | 0 to 1.0 m per stage (PROVISIONAL, your value) |
| Velocity limit | Goal time = 1.875 x distance / peak speed, at least 2 s. The factor is the worst-case peak of the controller's spline over its average. `max_velocity` in a goal can only slow the move | 0.04 m/s peak (1.0 m takes about 47 s) |
| Coordination | Stage difference above the limit while moving: cancel, hold, FAULT. If the stages already differ (after a stall), only **lowering** is accepted, so the forks can always be brought down | 0.02 m |
| Fault handling | Stage difference, joint states lost (0.5 s), or `fork_controller` abort: cancel, **hold**, FAULT with reason, goals refused until cleared. **No automatic lowering** (that would be a safety decision) | |
| Feedback | Height, speed, error | |

Other changes: `config/lift_supervisor.yaml`, `launch/lift_supervisor.launch.py`, `test/lift_supervisor_check.py`, `CMakeLists.txt`, `package.xml`, READMEs, and `lolo_gazebo/launch/robot_sim.launch.py` (new argument `lift_supervisor`, default **false**). No controller YAML value, URDF or package was changed.

A design flaw was found by reviewing my own first version: after a real stall the stages can stay more than 0.02 m apart, and a strict check would then refuse even a lowering goal. This is fixed (lowering is always allowed; only new divergence faults).

### 2. Test results

| # | Test | Result |
|---|---|---|
| 1 | Mock, no Gazebo (`lift_supervisor_check.py`): rejects above, below and NaN; goal 0.3 m with equal stages; goal time follows the speed rule (14.1 s expected and measured); feedback; faster `max_velocity` does not speed up; cancel holds; faked stalled carriage faults, holds and refuses new goals; clear; raising refused while stages differ; lowering works after clearing; clear without a fault refused | **19 of 19 pass** |
| 2 | Gazebo, `lift_supervisor_check.py --gz` | **12 of 12 pass** |
| 3 | Gazebo, 06B tests F2, F4, F5, H3, H4 (with H5, H6, H8), H7, H9 with every lift command sent through the supervisor | **All pass.** Peak mast speed 0.032 m/s (limit 0.05). H7: 150 kg overload faulted the supervisor (`fork_controller` abort -4), forks held at their position, goal 0.2 m also faulted, after clearing the fault the forks were lowered and a new lift worked without restart |
| 4 | Baseline, supervisor off (default), sensors off | See §3 |

### 3. Default behaviour unchanged

The robot model and controller YAML files were not changed in Phase 2, and `lift_supervisor` defaults to `false`, so the default launch starts the same nodes as after Phase 1. The 06B baseline was rerun with the supervisor off (sensors off, isolated): **38 PASS, 0 FAIL, 3 INFO**, the same count as after Phase 1 (P2, P4, D1, D3-D7, D9, D11, F1-F6, F8, H1-H4, H7, H9 and H10, with H10 run at its own spawn point). The earlier record of "40" cannot be reproduced line by line (see the Phase 1 report). Sensors `full` was not rerun; nothing in its model or parameters changed.

### 4. Limits of this result

- The supervisor is **not an overload protection** and not a certified safety function. It does not lower the forks on a fault.
- `fork_controller` can still be commanded directly, so the supervisor can be bypassed.
- Speed (0.04 m/s peak), stage difference (0.02 m) and travel are ESTIMATED or PROVISIONAL. Real actuator, stroke and tolerance are UNKNOWN. No payload capacity is stated.
- The mock fault test fakes the stalled stage in the test's relay; it shows the logic, not real behaviour. The real stall was tested in Gazebo only (H7).
- Fork height as a command, driving interlocks and a custom action need `lolo_interfaces` and `lolo_safety` later.
- No real-hardware readiness is claimed.

### 5. Documents to update when you accept

[04_ROS2_CONTROL.md](#part-5-step-07-forklift-lift-control-design) §2 and §4 (status updated now), `04_ROS2_CONTROL.md` phase table, `04_ROS2_CONTROL.md` §2 and §4.

## Part 9: Step 07 Phase 3: Timeout, Start-up, Shutdown and Emergency-Stop Contract

| Item | Value |
|---|---|
| Date | 2026-12-02 |
| Status | **Accepted by you, 2026-12-02** |
| Scope | `lolo_controller`, `lolo_description` (approved C7, Phase 3 only). `lolo_gazebo` needed no change. No new package |
| Related | [Safety contract](#part-6-step-07-control-safety-contract-timeout-start-up-shutdown-emergency-stop), [Phase 2 report](#part-8-step-07-phase-2-lift-supervisor-report) |
| Backups | `~/lolo_backups/step07_phase3/` (changed files, baseline models and YAML, SHA-256 manifest) |

### 1. Step 3.1 measurements (isolated Gazebo, before any change)

| Measurement | Result (simulation) |
|---|---|
| Start-up, 10 s, no command | No joint moves; odometry unchanged |
| Commands stop at 0.5 m/s | Wheel starts to slow 0.57 s later, below 0.05 rad/s after 1.50 s, 0.507 m travelled, steering back to 0 |
| Drive controller deactivated while driving | Wheel at 0 rad/s within 1 s |
| Lift supervisor killed mid-move | `fork_controller` finishes the 0.3 m move and holds |
| **Re-activating `tricycle_controller`** | **Crashes Gazebo** (segmentation fault). 4 of 4 tries (deactivate all three or only the tricycle controller; activate together or one by one). Deactivation alone: no crash. With mock hardware: works |

The crash was found by the safe-stop test. It cannot be fixed here (installed packages were not changed). Cause not isolated. It is documented, and Gazebo tests do not re-activate.

### 2. Changes

| File | Change |
|---|---|
| `lolo_controller/scripts/safe_stop.py`, `launch/safe_stop.launch.py` (new) | Safe stop: zero command until stopped, refuse while the lift moves, deactivate the controllers |
| `lolo_controller/scripts/lift_supervisor.py`, `config/lift_supervisor.yaml`, `launch/lift_supervisor.launch.py` | Optional read-only emergency-stop input (`estop_enabled`, default false) |
| `lolo_controller/launch/mock.launch.py`, `config/controllers_mock.yaml` | Optional `estop_test:=true` (test-only controller that sets the MOCK value) |
| `lolo_controller/test/startup_check.py`, `safe_stop_check.py` (new), `lift_supervisor_check.py` (`--estop` cases) | Tests |
| `lolo_description/urdf/ros2_control.xacro` | **Mock block only**: read-only gpio `safety/estop_active` (initial 0.0) and `mock_gpio_commands` (test only). The Gazebo block and the joint macro are unchanged |
| `lolo_controller/CMakeLists.txt`, `package.xml`, READMEs | Install and dependencies |
| Docs | `04_ROS2_CONTROL.md` (new), status updates |

Not changed: controller YAML values (`controllers.yaml`, `controllers_sim.yaml` byte-identical to the backup), the tricycle drive, meshes, `lolo_gazebo`, the Gazebo hardware block. The generated Gazebo model is identical to the saved baseline.

### 3. Test results

| # | Test | Result |
|---|---|---|
| 1 | Mock start-up (`startup_check.py`) | 5 of 5 |
| 2 | Mock lift supervisor incl. emergency stop (`lift_supervisor_check.py --estop`): estop active while idle gives FAULT; goals and clear refused while active; released but not cleared still FAULT; deliberate clear works; stop during a move aborts and holds; supervisor never writes the signal; lost state counts as active | 32 of 32 |
| 3 | Mock safe stop (`safe_stop_check.py`): refuses while the lift moves; wheel stopped and controllers deactivated; re-activation works; nothing moves after | 5 of 5 |
| 4 | Gazebo start-up (`--sim`) | 6 of 6 |
| 5 | Gazebo safe stop: refuses while the lift moves; stops and deactivates (re-activation skipped, known crash) | 3 of 3, no crash |
| 6 | Generated Gazebo model vs baseline; `controllers.yaml`, `controllers_sim.yaml` vs backup | Identical |
| 7 | 06B baseline (default, supervisor off) | See §4 |

### 4. Default behaviour unchanged

The Gazebo model is identical to the saved baseline, `controllers.yaml` and `controllers_sim.yaml` are byte-identical to the backup, and the new emergency-stop gpio exists in the mock block only. The 06B baseline was rerun with default settings (supervisor off, sensors off, isolated): **38 PASS, 0 FAIL, 3 INFO**, the same count as after Phases 1 and 2 (P2, P4, D1, D3-D7, D9, D11, F1-F6, F8, H1-H4, H7, H9, H10; H10 at its own spawn point). The Phase 1 mock check (`mock_controller_check.py`) was rerun on the mock model with the new gpio: 11 of 11. The earlier record of "40" cannot be reproduced line by line (see the Phase 1 report). Sensors `full` was not rerun; nothing in its model or parameters changed.

### 5. Limits of this result

- **The drive is not covered by the emergency-stop contract in software yet.** The drive command gate needs `lolo_safety` and your approval. Only the 500 ms timeout applies.
- The emergency-stop signal exists in **mock only**. The real signal, wiring and reset rules are UNKNOWN. The Gazebo variant has none.
- All timing and distance numbers are simulation values with ESTIMATED limits. They are not hardware stopping distances.
- Safe stop is a test and simulation procedure, not an emergency stop.
- The tricycle controller re-activation crash in Gazebo is open (cause and fix unknown).
- No real-hardware readiness is claimed.

### 6. Documents to update when you accept

`04_ROS2_CONTROL.md` (phase table), `04_ROS2_CONTROL.md` §5 and `04_ROS2_CONTROL.md` (links to the contract), `04_ROS2_CONTROL.md` §7. Status lines were updated now.

## Part 10: Step 07 Phase 4: `lolo_interfaces`, `lolo_safety` and the Motion Gate

| Item | Value |
|---|---|
| Date | 2026-12-02 |
| Status | **Implemented and tested. Awaiting your review** |
| Scope | New packages `lolo_interfaces` and `lolo_safety` (your request, approved as proposed); edits in `lolo_controller`, `lolo_gazebo`. `lolo_description` unchanged in this phase. `lolo_bringup` was **not** created |
| Related | [Safety contract §4a](#part-6-step-07-control-safety-contract-timeout-start-up-shutdown-emergency-stop), [Phase 3 report](#part-9-step-07-phase-3-timeout-start-up-shutdown-and-emergency-stop-contract) |
| Backups | `~/lolo_backups/step07_phase4/` (files edited in this phase, SHA-256 manifest). New files have no backup |

### 1. What was built

| Part | Content |
|---|---|
| `lolo_interfaces` (`ament_cmake`, rosidl) | `action/SetLiftHeight` (fork height above the floor), `msg/SafetyState`, `msg/LiftStatus` |
| `lolo_safety` (`ament_python`, as you approved) | `motion_gate` (drive command gate), `sim_estop` (a **SIMULATED** stop source for Gazebo tests), config, launch file, README, `test/motion_gate_check.py` |
| Lift supervisor | New action `/lift_supervisor/set_fork_height` (`SetLiftHeight`) next to the standard action; `/lift_supervisor/status` (`LiftStatus`); optional `safety_state_enabled` to read `SafetyState`. Start-up "unknown" no longer latches a FAULT (only a real stop event does) |
| `robot_sim.launch.py` | New argument `safety_gate` (default **false**): starts the gate and the simulated source, remaps the drive controller input behind the gate, and lets the supervisor read `SafetyState`. Spawner conditions were extended; the default start is unchanged |
| Docs | Contract §4a, architecture and design status notes, READMEs |

**Design:** the gate sends zero unless the stop state is known, fresh and released, no reset is required and the input is fresh (0.5 s). After a stop it stays blocked until a deliberate `/lolo_safety/reset`. It only reads the signal. Sources: `mock` and `sim`. `SOURCE_HARDWARE` exists in the message but is **not implemented** (signal unknown).

`lolo_safety` deviates from the C++ proposal in `SYSTEM_ARCHITECTURE.md` §6 (Python, as you approved); C++ stays open if latency requires.

### 2. Test results

| # | Test | Result |
|---|---|---|
| 1 | Build of `lolo_interfaces`, `lolo_safety`, `lolo_controller`, `lolo_gazebo` | Pass |
| 2 | Mock, motion gate: passes while allowed; input stop gives zero; stop blocks motion; reset refused while active; released still blocked; deliberate reset; reset without need refused; state lost counts as active and needs a reset; gate never writes the signal | **16 of 16** |
| 3 | Mock, lift supervisor through the gate (`--estop --gate`) incl. `SetLiftHeight` (rejects, 0.445 m reached, feedback, `LiftStatus`) | **40 of 40** |
| 4 | Mock, Phase 3 suite again (start-up, supervisor with raw signal, safe stop) | 5 of 5, 40 of 40, 5 of 5 |
| 5 | Gazebo, `safety_gate:=true`: gate with the SIMULATED source, drive behind the gate (a **direct command to the drive controller has no effect**) | **13 of 13** |
| 6 | Gazebo, start-up check | 6 of 6 |
| 7 | Gazebo, lift supervisor through the gate (fork height, status, stop while idle and during a move, reset, clear) | **31 of 31**; no simulator crash |
| 8 | Defaults unchanged | See §3 |

Bugs found and fixed by testing: the supervisor latched a FAULT on the gate's start-up "unknown" (now only a real stop event does); two test-side threading mistakes.

### 3. Default behaviour unchanged

With default arguments (`safety_gate:=false`, `lift_supervisor:=false`): the controller parameters of all five nodes (`controller_manager`, `tricycle_controller`, `fork_controller`, `joint_state_broadcaster`, `gz_ros_control`) are **identical** to the Phase 1 baseline dump; `sensors:=light` still starts all three controllers (5 of 5 start-up checks, so the changed spawner conditions work); the Gazebo model and `controllers.yaml` / `controllers_sim.yaml` are unchanged in this phase; and the 06B baseline (sensors off, isolated) gives **38 PASS, 0 FAIL, 3 INFO**, the same count as after Phases 1 to 3 (P2, P4, D1, D3-D7, D9, D11, F1-F6, F8, H1-H4, H7, H9, H10; H10 at its own spawn point). The earlier record of "40" cannot be reproduced line by line (see the Phase 1 report). Sensors `full` was not rerun; its model and parameters did not change.

### 4. Limits of this result

- The emergency stop in Gazebo is **SIMULATED** and in mock is a **MOCK** value. No real signal, wiring or reset rule is known. Nothing here is a hardware emergency stop, and the gate is **not a certified safety function**.
- The gate protects the drive only when it is used (`safety_gate:=true`, or commands sent to `/lolo_safety/cmd_vel_in` with the drive input remapped). The lift is protected through the supervisor only. Direct commands to the controllers still bypass both unless remapped.
- Not implemented: protective fields (collision monitor), speed limits tied to fork height or load, a command multiplexer, `safety_supervisor`, a hardware watchdog.
- The 0.045 m fork offset and the 0.045 to 2.045 m range are PROVISIONAL. Speeds, timeouts (1.0 s state, 0.5 s input) and the 0.02 m stage difference are ESTIMATED.
- The Gazebo `tricycle_controller` re-activation crash (Phase 3) is still open; the new tests avoid it.
- No real-hardware readiness is claimed.

### 5. Documents to update when you accept

`SYSTEM_ARCHITECTURE.md` §5.8, §5.11, §6 (language and status), `04_ROS2_CONTROL.md` phase table, `PROJECT_OVERVIEW.md` package table.


## Update 2026-12-03: namespace support for `lolo_controller` and `lolo_safety` (multi-robot Phase 3)

| Item | Value |
|---|---|
| Status | **Implemented and tested in headless Gazebo** (single robot and two robots). Mock hardware path not re-run. Design: [Multi-robot namespace architecture](MULTI_ROBOT_NAMESPACE_ARCHITECTURE.md) |
| Backup | `~/lolo_backups/phase3_ns/` (12 files, SHA-256 list) |

Rule applied: every topic, service, action and parameter default that began with `/` is now **relative**, so it resolves inside the node's namespace. With an empty namespace a relative name resolves to the same absolute name as before, so the single-robot interface is unchanged. Changed names: `lift_supervisor.py` (`joint_states`, `dynamic_joint_states`, `lift_supervisor/{state,status,set_fork_height,set_height,clear_fault}`, `lolo_safety/state`, `fork_controller/follow_joint_trajectory`), `safe_stop.py` (`joint_states`, `lift_supervisor/state`, `tricycle_controller/cmd_vel`, `controller_manager/switch_controller`), `motion_gate.py` (`lolo_safety/{cmd_vel_in,sim_estop,state,reset}`, `tricycle_controller/cmd_vel`, `dynamic_joint_states`), `sim_estop.py` (`lolo_safety/sim_estop`, `lolo_safety/sim_estop/set`).

Parameter files: `config/lift_supervisor.yaml` and `lolo_safety/config/motion_gate.yaml` now use the node key `/**` (instead of the node name) so one file serves a node in any namespace, and their topic parameters are relative. Launch files `controllers`, `lift_supervisor`, `safe_stop` and `motion_gate` gained an argument `robot_id` (default empty = single robot) that sets the node namespace; `controllers.launch.py` also builds `/<robot_id>/controller_manager`. `controllers.yaml`, `controllers_sim.yaml`, `controllers_mock.yaml` and `controllers_sim_ekf.yaml` are **not** changed: for namespaced robots `lolo_gazebo` rewrites their node keys at launch.

Test results [T, 2026-12-03, `ROS_DOMAIN_ID=77`, `GZ_PARTITION=lolo_ns_test`, headless, `safety_gate:=true lift_supervisor:=true`, kit `~/lolo_tests/ns_feasibility_gz/xcheck5.py`]:

| Check | Single robot (`robot_sim.launch.py`) | Two robots (`multi_robot_sim.launch.py`) |
|---|---|---|
| Result | 9 of 9 PASS | 14 of 14 PASS |
| Drive through the gate (`lolo_safety/cmd_vel_in`) | peak vx 0.200 | `lolo_01` 0.200; `lolo_02` 3.3e-19 |
| Lift goal `fork_height` 0.145 m | succeeded, final 0.1444, carriage 0.0500 m | `lolo_01` 0.1443 and 0.0500 m; `lolo_02` carriage unchanged |
| Simulated stop on one robot | that robot blocked (tail vx 0.0000), `motion_allowed` false, reason "emergency stop active" | `lolo_01` blocked and `motion_allowed` false; **`lolo_02` still drives (peak 0.200) with `motion_allowed` true**; `lolo_01` stays stopped |
| Topics outside a namespace | n/a | none |
| Nodes | `/motion_gate`, `/lift_supervisor`, `/sim_estop`, ... | `/lolo_0N/motion_gate`, `/lolo_0N/lift_supervisor`, `/lolo_0N/sim_estop`, ... |

The stop test uses the SIMULATED stop source, not a real signal; it shows that the per-robot gates are independent in simulation and says nothing about a hardware emergency stop. Not tested: `safe_stop.py` and `safe_stop.launch.py` under a namespace (changed, not run; the Gazebo re-activation crash from Step 07 remains open), mock hardware with the new files, `lolo_teleop` and the EKF under namespaces (next phase), more than two robots.
