# LOLO AMR Forklift — ROS 2 System Architecture

**Date:** 2026-11-27  
**Status:** Design proposal from Step 03, written before implementation and kept as written. Much of it has since been built, sometimes differently: `lolo_perception` was added, and `lolo_web_bridge` and `lolo_diagnostics` do not exist yet. For what is implemented and tested, see the status of each step document (`01_` to `13_`).  
**Related:** [PROJECT_OVERVIEW.md](PROJECT_OVERVIEW.md), [CLAUDE.md](../CLAUDE.md)

## Classification

| Tag | Meaning |
|---|---|
| **[V]** | Verified from a cited file, source or document. Source references are listed in §1.1. Not verified by running it. |
| **[D]** | Derived from verified data; unconfirmed |
| **[R]** | Recommended, not yet approved |
| **[A]** | Assumption |
| **TBD** | Unknown |

**Default:** unless tagged otherwise, every design element (node, module, interface, file name, frame, state) is **[R]**. The package list and the ownership of `lolo_controller` and `lolo_task_manager` are already approved in `CLAUDE.md`.

---

## 1. Introduction

This document defines how the 14 approved packages fit together: responsibilities, interfaces, transforms, control, navigation, task execution, web access, safety and startup. It guides later stages. The user performs all implementation.

### 1.1 Sources

Nothing was built, launched or simulated for this design.

| ID | Source |
|---|---|
| S1 | Installed ROS 2 Jazzy under `/opt/ros/jazzy`: package versions, headers, action definitions, plugin lists, library strings, Nav2 launch and parameter files |
| S2 | [ros2_controllers, tag 4.42.1](https://github.com/ros-controls/ros2_controllers/tree/4.42.1/tricycle_controller): `tricycle_controller.cpp`, `odometry.cpp`, parameter YAML |
| S3 | [tricycle_controller documentation, Jazzy](https://control.ros.org/jazzy/doc/ros2_controllers/tricycle_controller/doc/userdoc.html) and [tricycle_steering_controller](https://control.ros.org/jazzy/doc/ros2_controllers/tricycle_steering_controller/doc/userdoc.html) |
| S4 | [gz_ros2_control documentation, Jazzy](https://control.ros.org/jazzy/doc/gz_ros2_control/doc/index.html) |
| S5 | [Nav2 documentation source](https://github.com/ros-navigation/docs.nav2.org), commit `9ca9a28`. It tracks a newer release than the installed Nav2 in places. |
| S6 | [REP-105](https://github.com/ros-infrastructure/rep/blob/master/rep-0105.rst) (commit `11ca24a`) and [REP-103](https://github.com/ros-infrastructure/rep/blob/master/rep-0103.rst) |
| S7 | [ROS 2 QoS documentation source, `jazzy` branch](https://github.com/ros2/ros2_documentation/blob/jazzy/source/Concepts/Intermediate/About-Quality-of-Service-Settings.rst) |
| S8 | [autonomous-mini-forklift](https://github.com/ROS2-AMR-Manipulation-Course/autonomous-mini-forklift), commit `82d219f` |
| S9 | [trailobot_amr](https://github.com/ROS2-AMR-Manipulation-Course/trailobot_amr), commit `12aeafd` |
| S10 | [Reeman product page](https://reemanbot.com/products/rhinoceros-autonomous-forklift). Marketing reference only; see overview §3.1. No LOLO value comes from it. |

### 1.2 Installed versions [V, S1]

| Component | Version | Component | Version |
|---|---|---|---|
| Gazebo Sim (recorded in Step 01) | 8.15.0 | Nav2, opennav_docking | 1.3.13 |
| ros2_controllers | 4.42.1 | controller_manager | 4.48.1 |
| gz_ros2_control | 1.2.20 | slam_toolbox | 2.8.5 |
| robot_localization | 3.8.3 | BehaviorTree.CPP | 4.10.0 |
| teleop_twist_joy | 2.6.5 | rosbridge_server | 2.7.1 |

**Not installed:** `twist_mux`, `diagnostic_aggregator`, `twist_stamper`. FastAPI and uvicorn did not appear in the Step 01 `pip list` check. Installing anything is a user task.

### 1.3 Findings that shape this design

| # | Finding | Effect |
|---|---|---|
| F1 | [V, S2] `tricycle_controller` places its odometry reference on the unsteered axle, with the driven and steered wheel `wheelbase` ahead. `wheelbase` must be positive [S3]. | `base_link` belongs on the load-wheel axle, and **+X must point toward the drive wheel** |
| F2 | [V, S2] For `v = 0, ω ≠ 0` it steers to ±90° and pivots about the reference point. | Pivoting is possible only if the real steering reaches ±90° |
| F3 | [V, S2] For `v = 0, ω = 0`, including command timeout, the steering target is 0. | [D] The wheel re-centres during a stop. If drive speed is still ramping down, the stopping path can differ from the planned curve. See §8.4. |
| F4 | [V, S2] Drive and steering limiters act independently. | [D] If the steering limit clamps the angle, drive speed still reflects the unclamped angle. Upstream limits must prevent this. |
| F5 | [V, S1] In the stock Nav2 1.3.13 `navigation_launch.py`, `docking_server` has no `cmd_vel` remapping, unlike the controller and behaviour servers. | [D] **Docking velocity would bypass the smoother and collision monitor.** Do not use that launch file unchanged. |
| F6 | [V, S1] Nav2's `enable_stamped_cmd_vel` defaults to `false`. `tricycle_controller` subscribes to `TwistStamped` [S2]. | Set the parameter on every Nav2 velocity node |
| F7 | [V, S1] The installed docking library contains `dock_backwards`; the strings `dock_direction` and `rotate_to_dock` were not found. S5 documents these newer options. | [D] Plan for one docking direction per docking server. Check documentation against the installed version. |

---

## 2. System Requirements

### 2.1 Functional

| ID | Requirement |
|---|---|
| FR-01 | Map a warehouse and localize in the saved map |
| FR-02 | Navigate to stations and waypoints while avoiding obstacles |
| FR-03 | Control drive, steering and fork height, with feedback |
| FR-04 | Detect, approach, pick up and drop off pallets |
| FR-05 | Create, queue, schedule, execute, pause, resume and cancel tasks and missions |
| FR-06 | Recover from failures or request operator action |
| FR-07 | Monitor and command the robot from a web application |
| FR-08 | Support manual operation |
| FR-09 | Report status and diagnostics |
| FR-10 | Run in simulation, with a defined path to real hardware |

### 2.2 Non-functional

| ID | Requirement |
|---|---|
| NR-01 | Every velocity command passes through one enforced safety path |
| NR-02 | Loss of any command source stops motion within a bounded time (value TBD) |
| NR-03 | Safety does not depend on the web application, network or task manager |
| NR-04 | One publisher for each transform, and one owner of the active mission |
| NR-05 | Simulation and hardware differ only below a defined contract (§15, TD-08) |
| NR-06 | No hard-coded user paths |

### 2.3 Performance targets: all TBD

Payload, load centre, lift height, travel and lift speeds, acceleration, stopping distance, aisle width, localization and docking accuracy, operating hours, and command latency. Payload stability remains unresolved (overview §3.5).

---

## 3. Overall System Architecture

### 3.1 Layers

| Layer | Packages | Role |
|---|---|---|
| Application | `lolo_web_bridge` (plus a web frontend outside `src/`) | Operator access |
| Orchestration | `lolo_task_manager` | Decides what the robot does |
| Capability | `lolo_navigation`, `lolo_docking`, `lolo_slam`, `lolo_localization`, `lolo_teleop` | Performs behaviours and estimates pose |
| Protection and monitoring | `lolo_safety`, `lolo_diagnostics` | Constrains motion and reports health |
| Control | `lolo_controller` | Moves wheels and forks |
| Platform | `lolo_description`, `lolo_gazebo`, hardware drivers (TBD) | Robot model, simulation, devices |
| Cross-cutting | `lolo_interfaces`, `lolo_bringup` | Contracts and startup |

### 3.2 Diagram 1: overall system

Solid arrows are requests or data. The thick path is the velocity chain.

```mermaid
flowchart TB
    UI["Web frontend"] <-->|"HTTPS and WebSocket"| WEB["lolo_web_bridge"]
    WEB <-->|"services and status"| TM["lolo_task_manager"]

    TM -->|"actions"| NAV["lolo_navigation"]
    TM -->|"actions"| DOCK["lolo_docking"]
    TM -->|"fork height action"| CTRL["lolo_controller"]

    SLAM["lolo_slam"] -->|"map, map to odom"| NAV
    LOC["lolo_localization"] -->|"map, map to odom, odometry"| NAV
    TEL["lolo_teleop"]

    NAV ==>|"velocity"| SAFE["lolo_safety"]
    DOCK ==>|"velocity"| SAFE
    TEL ==>|"velocity"| SAFE
    SAFE ==>|"gated velocity"| CTRL

    CTRL <-->|"ros2_control"| HW["Gazebo or real hardware"]
    HW -->|"sensor data"| SAFE
    HW -->|"sensor data"| LOC
    HW -->|"sensor data"| NAV

    CTRL -->|"fork and joint state"| SAFE
    SAFE -->|"safety state"| TM
    DIAG["lolo_diagnostics"] -->|"health summary"| TM
    DIAG -->|"health summary"| WEB
```

`lolo_description` supplies the model to Gazebo, `robot_state_publisher` and ros2_control. `lolo_bringup` starts everything. `lolo_interfaces` defines the custom contracts. During mapping `lolo_slam` provides `map → odom`; during operation `lolo_localization` does. They never run together.

### 3.3 Interaction rules

1. Only `lolo_task_manager` starts autonomous missions.
2. Only `lolo_safety`'s velocity gate publishes to the drive controller.
3. Only `lolo_controller` commands joints.
4. The web bridge never publishes velocity, joint or safety-reset commands directly to low-level components. A safety reset request goes through `lolo_safety`'s checked service.
5. Capability packages do not call each other's code. They use ROS interfaces.

---

## 4. ROS 2 Package Architecture

### 4.1 Language and build type

| Package | Content and language | Build type | Reason | Stage (§17) |
|---|---|---|---|---|
| `lolo_description` | Xacro, meshes; no nodes | ament_cmake | Data only (exists) | 1 |
| `lolo_gazebo` | SDF, Python launch; C++ only if a plugin proves necessary | ament_cmake | Mostly assets | 2 |
| `lolo_controller` | **C++**, YAML | ament_cmake | ros2_control controllers and hardware interfaces are C++ plugins; timing matters | 3 |
| `lolo_safety` | **C++** | ament_cmake | In the command path; predictable latency | 3 |
| `lolo_teleop` | Config; Python only for custom logic | ament_cmake while config-only | Standard nodes cover joystick input | 3 |
| `lolo_bringup` | Python launch | ament_cmake | Orchestration | 3 |
| `lolo_interfaces` | `.msg`, `.srv`, `.action` | ament_cmake with rosidl | Required for interface generation | 3 onward |
| `lolo_slam` | Config, launch | ament_cmake | Uses slam_toolbox | 4 |
| `lolo_localization` | Config, launch | ament_cmake | Uses Nav2 AMCL and robot_localization | 4 |
| `lolo_navigation` | Config, behaviour trees, **Python** footprint node; C++ for any Nav2 plugin | ament_cmake with ament_cmake_python | Nav2 plugins are C++; the footprint node is low-rate | 5 |
| `lolo_task_manager` | **Python** | ament_python | Low-rate orchestration, easy unit testing (TD-05) | 6 |
| `lolo_docking` | **C++**; Python for early perception experiments | ament_cmake | Closed-loop control and opennav_docking plugins | 7 |
| `lolo_diagnostics` | **Python** | ament_python | Low-rate monitoring | 8 |
| `lolo_web_bridge` | **Python** (rclpy, FastAPI) | ament_python | Approved web stack | 8 |

Components may publish basic diagnostics from their first version, before `lolo_diagnostics` exists.

### 4.2 Diagram 2: package dependencies

An arrow means "depends on". Solid arrows are build or code dependencies. Dashed arrows are runtime-only needs (`exec_depend` or ROS interfaces).

```mermaid
flowchart BT
    CTRL["lolo_controller"] --> IF["lolo_interfaces"]
    SAFE["lolo_safety"] --> IF
    NAV["lolo_navigation"] --> IF
    DOCK["lolo_docking"] --> IF
    TM["lolo_task_manager"] --> IF
    WEB["lolo_web_bridge"] --> IF

    GZ["lolo_gazebo"] -.-> DESC["lolo_description"]
    GZ -.-> CTRL
    NAV -.-> LOC["lolo_localization"]
    DOCK -.-> NAV
    TM -.-> DOCK
    TM -.-> NAV
    TM -.-> CTRL
    WEB -.-> TM
    TEL["lolo_teleop"] -.-> SAFE

    BR["lolo_bringup (exec depends on the packages it launches)"] -.-> GZ
    BR -.-> TM
    BR -.-> WEB
    BR -.-> SLAM["lolo_slam"]
    BR -.-> DIAG["lolo_diagnostics"]
```

Rules:
- `lolo_interfaces` and `lolo_description` depend on no other LOLO package.
- `lolo_description` must not depend on `lolo_controller` or `lolo_gazebo`. Pass the controller YAML path into Xacro as an argument from the launching package.
- Dashed arrows between capabilities describe who must be running. They need not appear in `package.xml`.
- Only launch and system-test code may depend on `lolo_bringup`; no runtime package does.

---

## 5. Package Responsibility and Dependency

Node, module, file and launch names are proposals. "Deps" lists LOLO dependencies, with main external ones in brackets.

### 5.1 `lolo_description`
- **Responsibility:** robot model, meshes, joints, frames and ros2_control description tags.
- **Nodes:** none of its own; launches `robot_state_publisher` and, for inspection only, `joint_state_publisher_gui` and RViz.
- **Modules:** Xacro files for constants, inertia, chassis, drive and steering, wheels, fork and mast, sensors, ros2_control, Gazebo tags.
- **In:** CAD-derived data; Xacro arguments (simulation or hardware, controller YAML path). **Out:** `robot_description`.
- **Deps:** none (xacro, robot_state_publisher).
- **Config:** RViz view; one source for dimensions. **Launch:** `display.launch.py`.

### 5.2 `lolo_gazebo`
- **Responsibility:** worlds, pallets, racks, spawning, ROS–Gazebo bridge, simulated sensors.
- **Nodes:** Gazebo, `ros_gz_sim` spawner, `ros_gz_bridge`.
- **Modules:** worlds, models, bridge config; later a load-attach mechanism.
- **In:** `robot_description`. **Out:** `/clock`, sensor topics, simulation ground truth for tests only.
- **Deps:** description, controller at runtime (ros_gz, gz_ros2_control).
- **Config:** `bridge.yaml`, worlds. **Launch:** `sim.launch.py`, `spawn.launch.py`.
- The bridge must **not** carry drive velocity or odometry TF; ros2_control owns both.

### 5.3 `lolo_controller`
- **Responsibility:** all drive, steering, wheel and fork control and feedback.
- **Nodes:** `controller_manager` (inside Gazebo in simulation), `joint_state_broadcaster`, `tricycle_controller` (candidate), a fork ros2_control controller, `fork_supervisor`.
- **Modules:** fork action server, homing, limits, fault state, fork state publisher; future `lolo` hardware interface plugin and drive protocol.
- **In:** gated velocity, fork goals, safety state. **Out:** odometry, joint states, fork state.
- **Deps:** interfaces (ros2_control, ros2_controllers).
- **Config:** `controllers.yaml`, `fork.yaml`, hardware parameters. **Launch:** `controllers.launch.py` (spawners).

### 5.4 `lolo_bringup`
- **Responsibility:** compose and order system startup.
- **Nodes:** none, except a small readiness check if needed.
- **Modules:** launch files and robot or site profiles.
- **In:** launch arguments. **Out:** running system.
- **Deps:** exec dependencies on launched packages.
- **Config:** `profiles/sim.yaml`, `profiles/real.yaml` (TBD). **Launch:** §13.

### 5.5 `lolo_localization`
- **Responsibility:** pose estimation in a saved map, and optional odometry fusion.
- **Nodes:** `map_server`, `amcl`, lifecycle manager; `ekf_node` if an IMU exists (TBD).
- **Modules:** configuration; localization health check if needed.
- **In:** map files, scan, odometry, IMU, initial pose. **Out:** `map → odom`, pose; with EKF, filtered odometry and `odom → base_footprint`.
- **Deps:** none (nav2_amcl, nav2_map_server, robot_localization).
- **Config:** `amcl.yaml`, `ekf.yaml`. **Launch:** `localization.launch.py`, `ekf.launch.py`.

### 5.6 `lolo_slam`
- **Responsibility:** mapping.
- **Nodes:** `slam_toolbox` (mapping mode), map saver.
- **Modules:** configuration and map-save procedure.
- **In:** scan, odometry TF. **Out:** `/map`, `map → odom`, saved map and pose graph.
- **Deps:** none (slam_toolbox).
- **Config:** `mapping.yaml`. **Launch:** `slam.launch.py`.
- Maps are site data. Pass the directory as a parameter; do not write into an installed package share.

### 5.7 `lolo_navigation`
- **Responsibility:** path planning, path following, obstacle-aware navigation, waypoints and routes.
- **Nodes:** Nav2 planner, controller, smoother, behaviour, BT navigator, waypoint follower, route and velocity smoother servers; costmaps; `footprint_manager`; lifecycle manager.
- **Modules:** behaviour trees, costmap filters, route graphs, footprint profiles.
- **In:** map, TF, odometry, sensors, load state, goals. **Out:** velocity requests, paths, action feedback.
- **Deps:** interfaces, localization at runtime (Nav2).
- **Config:** `nav2.yaml`, behaviour trees, `footprints.yaml`, filter masks, route graph. **Launch:** project-owned `navigation.launch.py` (see F5).

### 5.8 `lolo_interfaces`
- **Status (Step 07 Phase 4, 2026-12-02):** created with `SafetyState`, `LiftStatus` and `SetLiftHeight` only; see [04_ROS2_CONTROL.md](04_ROS2_CONTROL.md#part-10-step-07-phase-4-lolo_interfaces-lolo_safety-and-the-motion-gate). The rest of §6.4 is not implemented.
- **Responsibility:** custom messages, services and actions (§6.4).
- **Nodes, modules, config, launch:** none.
- **In/Out:** type definitions only.
- **Deps:** no LOLO packages (rosidl, standard message packages).

### 5.9 `lolo_task_manager`
- **Responsibility:** all task and mission management and operating mode.
- **Nodes:** `task_manager` (one node).
- **Modules:** API, mission model, queue and scheduler, mission state machine, task state machine, step executors, recovery policy, station registry, persistence.
- **In:** mission requests, safety state, health, fork and load state. **Out:** action goals, mission and task status, events, operating mode, load state.
- **Deps:** interfaces (nav2_msgs).
- **Config:** `task_manager.yaml`, `stations.yaml`, recovery policy. **Launch:** `task_manager.launch.py`.

### 5.10 `lolo_docking`
- **Responsibility:** precise approach, alignment, fork insertion path and retreat.
- **Nodes:** `docking_coordinator`, Nav2 `docking_server`, `pallet_pose_detector` (method TBD).
- **Modules:** dock database, pallet pose filtering, approach control, insertion checks.
- **In:** camera or scan data, TF, dock and station IDs, fork state. **Out:** velocity requests, docking feedback, detected pallet pose.
- **Deps:** interfaces, navigation at runtime (opennav_docking).
- **Config:** `docking.yaml`, `docks.yaml`, detector parameters. **Launch:** `docking.launch.py`.
- It does **not** command the fork. The task manager sequences fork motion.
- The task manager owns travel to the staging pose. Send `DockRobot` with `navigate_to_staging_pose: false` [V, S1 field], so docking does not start a second navigation goal.
- If perception grows large, propose `lolo_perception` separately. It is **not approved**.

### 5.11 `lolo_safety`
- **Status (Step 07 Phase 4, 2026-12-02):** created with `motion_gate` and a SIMULATED `sim_estop` source only, as an **`ament_python`** package (you approved Python for this phase; the table in §6 proposed C++, which stays open for later if latency requires). Not yet: `safety_supervisor`, command multiplexer, collision monitor, speed limits. See [04_ROS2_CONTROL.md](04_ROS2_CONTROL.md#part-10-step-07-phase-4-lolo_interfaces-lolo_safety-and-the-motion-gate).
- **Responsibility:** application-level motion safety (§12). It is not a certified safety system.
- **Nodes:** `velocity_gate`, `safety_supervisor`; configured instances of a command multiplexer and Nav2 `collision_monitor`.
- **Modules:** state aggregation, watchdogs, speed-limit policy, stop and reset logic, collision zone profiles.
- **In:** multiplexed velocity, scan, fork and load state, hardware safety status. **Out:** gated velocity, safety state, speed limit.
- **Deps:** interfaces (nav2_collision_monitor; twist_mux if installed).
- **Config:** `safety.yaml`, `velocity_mux.yaml`, `collision_monitor.yaml`. **Launch:** `safety.launch.py`.
- The mux and collision monitor are launched here, so the protection chain starts with teleop alone, without Nav2.

### 5.12 `lolo_diagnostics`
- **Responsibility:** health aggregation and system monitoring.
- **Nodes:** `diagnostic_aggregator` (needs installation), `system_monitor`.
- **Modules:** topic-rate and age checks, node liveness, battery and compute monitoring, fault log.
- **In:** `/diagnostics`, key topics. **Out:** `/diagnostics_agg`, health summary.
- **Deps:** none (diagnostic_updater, diagnostic_msgs).
- **Config:** `aggregator.yaml`, `monitors.yaml`. **Launch:** `diagnostics.launch.py`.

### 5.13 `lolo_web_bridge`
- **Responsibility:** ROS 2 communication layer for the web application.
- **Nodes:** `web_gateway` (rclpy node and FastAPI application).
- **Modules:** ROS adapter, REST routers, WebSocket hub, authentication, map encoder, schemas, audit log.
- **In:** HTTP and WebSocket requests; status topics. **Out:** task manager service calls; JSON events.
- **Deps:** interfaces, task manager at runtime (FastAPI, uvicorn, to be installed).
- **Config:** `web.yaml`; secrets outside the repository. **Launch:** `web.launch.py`.

### 5.14 `lolo_teleop`
- **Responsibility:** manual operation.
- **Nodes:** `joy_node`, `teleop_twist_joy`; a custom node only for fork jog or mode buttons.
- **Modules:** button mapping, deadman.
- **In:** joystick. **Out:** teleop velocity request, fork jog requests.
- **Deps:** safety at runtime; interfaces only if a custom node needs them (joy, teleop_twist_joy).
- **Config:** `joystick.yaml`. **Launch:** `teleop.launch.py`.
- Fork jog goes through `fork_supervisor`, never directly to the fork controller.

---

## 6. ROS 2 Communication Architecture

> **Update 2026-12-01 (Steps 06B and 06C, simulation only):** the single `fork_lift_joint` named in this document was replaced by `mast_lift_joint` and `fork_carriage_joint` (both commanded in simulation). Simulated sensor topics exist as listed in [02_SENSORS.md](02_SENSORS.md#part-4-step-06c-sensor-topic-mapping): `/scan`, `/scan_front_left`, `/scan_front_right`, `/imu/data`, `/camera_fork/...` and `/safety/bumper_contact`. Hardware topics remain TBD.

### 6.1 Principles

| Use | For |
|---|---|
| Topic | Continuous data and state |
| Service | Short request with an immediate answer, such as queue operations |
| Action | Long, cancellable work with feedback |
| Parameter | Configuration. Not a channel for runtime commands or state. |
| TF | Spatial relationships only |

### 6.2 Diagram 3: communication

```mermaid
flowchart LR
    subgraph APP["Orchestration"]
        WEB["web_gateway"]
        TM["task_manager"]
    end
    subgraph CAP["Capabilities"]
        NAV["Nav2 servers"]
        SM["velocity_smoother"]
        DOCK["docking nodes"]
        JOY["teleop"]
    end
    subgraph PROT["Velocity chain"]
        MUX["velocity mux"]
        CM["collision_monitor"]
        GATE["velocity_gate"]
    end
    subgraph CTL["Control"]
        TRI["tricycle_controller"]
        FORK["fork_supervisor"]
    end

    WEB -->|"srv: submit, control"| TM
    TM -->|"topic: status, events"| WEB
    TM -->|"action: navigate"| NAV
    TM -->|"action: engage, place, retreat"| DOCK
    TM -->|"action: set fork height"| FORK
    DOCK -->|"action: dock"| NAV

    NAV -->|"cmd_vel_nav"| SM
    SM -->|"cmd_vel_smoothed"| MUX
    DOCK -->|"cmd_vel_dock"| MUX
    JOY -->|"cmd_vel_teleop"| MUX
    MUX -->|"cmd_vel_mux"| CM
    CM -->|"cmd_vel_monitored"| GATE
    GATE -->|"tricycle_controller/cmd_vel"| TRI
```

(`DockRobot` is served by Nav2's docking server, which `lolo_docking` configures. It is drawn under Nav2 because `opennav_docking` is part of that stack.)

### 6.3 Interface table

Names are proposals except where marked [V]. Custom types use the `lolo_interfaces/` prefix. Sensor names, rates and counts are TBD.

#### Motion, state and sensors

| Interface | Type | Publisher/Server | Subscriber/Client | Purpose |
|---|---|---|---|---|
| `/tricycle_controller/cmd_vel` | topic `geometry_msgs/TwistStamped` ([V] type and `~/cmd_vel`) | `velocity_gate` only | `tricycle_controller` | Final drive command |
| `/cmd_vel_nav` | topic `TwistStamped` | controller and behaviour servers | `velocity_smoother` | Raw navigation command |
| `/cmd_vel_smoothed` | topic `TwistStamped` | `velocity_smoother` | mux | Smoothed navigation command |
| `/cmd_vel_dock` | topic `TwistStamped` | docking nodes | mux | Docking command (remap, F5) |
| `/cmd_vel_teleop` | topic `TwistStamped` | teleop | mux | Manual command |
| `/cmd_vel_mux` | topic `TwistStamped` | mux | `collision_monitor` | Selected source |
| `/cmd_vel_monitored` | topic `TwistStamped` | `collision_monitor` | `velocity_gate` | Obstacle-limited command |
| `/tricycle_controller/odom` | topic `nav_msgs/Odometry` ([V] `~/odom`) | `tricycle_controller` | EKF, or Nav2 through a remap to `/odom` | Wheel odometry |
| `/odom` | topic `Odometry` | EKF or remapped controller output (one only) | Nav2, collision monitor, docking, web | System odometry |
| `/scan` | topic `sensor_msgs/LaserScan` | sensor driver, simulation or merger (layout TBD) | SLAM, AMCL, costmaps, collision monitor | Obstacles and localization |
| `/imu/data` | topic `sensor_msgs/Imu` (existence TBD) | driver or simulation | EKF | Inertial data |
| `/camera/...` | image, `CameraInfo`, point cloud (TBD) | driver or simulation | pallet detector | Pallet perception |
| `/joint_states` | topic `sensor_msgs/JointState` | `joint_state_broadcaster` | `robot_state_publisher`, fork supervisor | Joint feedback |
| `/amcl_pose` | topic `PoseWithCovarianceStamped` | AMCL | monitoring, web | Localized pose and uncertainty |
| TF `map → base_footprint` | TF lookup | localization and odometry | Nav2, web, docking | Current robot pose |
| `/initialpose` | topic `PoseWithCovarianceStamped` | RViz or web gateway (operator role) | AMCL | Initial pose |

#### Navigation and docking

| Interface | Type | Publisher/Server | Subscriber/Client | Purpose |
|---|---|---|---|---|
| `/navigate_to_pose` | action `nav2_msgs/NavigateToPose` | BT navigator | task manager, RViz in development | Goal and feedback ([V] pose, distance, time, recoveries) |
| `/navigate_through_poses`, `/follow_waypoints` | Nav2 actions | Nav2 | task manager | Multi-point motion |
| `/dock_robot`, `/undock_robot` | actions `nav2_msgs/DockRobot`, `UndockRobot` [V] | `docking_server` | `docking_coordinator` | Dock approach and exit |
| `/docking/engage_pallet` | action `EngagePallet` | `docking_coordinator` | task manager | Align and insert |
| `/docking/place_approach` | action `PlacePalletApproach` | `docking_coordinator` | task manager | Align at destination |
| `/docking/retreat` | action `Retreat` | `docking_coordinator` | task manager | Straight, checked withdrawal |
| `/detected_dock_pose` | topic `PoseStamped` | pallet or dock detector | `docking_server` | Perceived target |
| `/local_costmap/footprint`, `/global_costmap/footprint` | topic `geometry_msgs/Polygon` (confirm names at implementation) | `footprint_manager` | costmaps | Loaded or unloaded footprint |
| `/speed_limit` | topic `nav2_msgs/SpeedLimit` | `safety_supervisor` | Nav2 controller server | Planner-side limit; the gate also enforces it |

#### Fork

| Interface | Type | Publisher/Server | Subscriber/Client | Purpose |
|---|---|---|---|---|
| `/fork/set_height` | action `SetForkHeight` | `fork_supervisor` | task manager | Lift or lower with feedback |
| `/fork/state` | topic `ForkState` | `fork_supervisor` | task manager, safety, docking, web | Height, motion, limits, homed, fault |
| `/fork/jog` | topic `ForkJog` (with deadman) | teleop | `fork_supervisor` | Manual fork motion |
| `/fork/stop` | service `std_srvs/Trigger` | `fork_supervisor` | task manager, safety | Stop and hold |
| fork controller command | controller-specific | `fork_supervisor` only | fork controller | Low-level setpoint |

#### Tasks, status, safety and diagnostics

| Interface | Type | Publisher/Server | Subscriber/Client | Purpose |
|---|---|---|---|---|
| `/tasks/submit_mission` | service `SubmitMission` | task manager | web gateway, CLI | Create and queue a mission or single task; returns ID or rejection |
| `/tasks/control_mission` | service `ControlMission` | task manager | web gateway, CLI | Pause, resume, cancel, retry, skip where safe |
| `/tasks/list`, `/tasks/get_mission` | services `ListMissions`, `GetMission` | task manager | web gateway | Queue and history |
| `/tasks/mission_status` | topic `MissionStatus` | task manager | web, diagnostics | Active mission, task and step progress |
| `/tasks/queue_state` | topic `QueueState` | task manager | web | Queue snapshot |
| `/tasks/events` | topic `MissionEvent` | task manager | web, logger | Ordered state changes and errors |
| `/robot/status` | topic `RobotStatus`, periodic | task manager | web, `safety_supervisor` | Operating mode, load state, summary; its freshness is the autonomy heartbeat (§12.2) |
| `/robot/load_state` | topic `LoadState` | task manager | footprint manager, safety | UNLOADED, LOADED, UNKNOWN |
| active velocity source | topic or arbiter state, format TBD | command arbiter | `velocity_gate`, task manager | Identifies which source the arbiter selected |
| `/robot/set_mode` | service `SetOperatingMode` | task manager | web, teleop | Request mode change |
| `/safety/state` | topic `SafetyState` | `safety_supervisor` | gate, task manager, fork supervisor, web | Includes emergency-stop status and causes |
| `/safety/request_stop` | service `std_srvs/Trigger` | `safety_supervisor` | operator tools, task manager | Software stop request |
| `/safety/reset` | service `ResetSafety` | `safety_supervisor` | authorised operator tool | Checked reset; never resumes motion |
| hardware safety status | topic or hardware state interface, **TBD** | safety hardware interface | `safety_supervisor` | Read-only mirror of the hardware chain |
| `/battery_state` | topic `sensor_msgs/BatteryState` (source TBD) | driver or simulation | diagnostics, task manager, web | Battery |
| `/diagnostics` | topic `diagnostic_msgs/DiagnosticArray` | all components | aggregator | Component health |
| `/diagnostics_agg` | topic `DiagnosticArray` | aggregator | web, task manager | Grouped health |

### 6.4 Custom interface set

Add each type only when first needed. Check standard packages first.

| Kind | Proposed types |
|---|---|
| Actions | `SetForkHeight`, `EngagePallet`, `PlacePalletApproach`, `Retreat` |
| Services | `SubmitMission`, `ControlMission`, `ListMissions`, `GetMission`, `SetOperatingMode`, `ResetSafety` |
| Messages | `MissionSpec`, `TaskSpec`, `MissionStatus`, `QueueState`, `MissionEvent`, `RobotStatus`, `LoadState`, `ForkState`, `ForkJog`, `SafetyState` |

- Every long operation returns a stable ID, a numeric error code and a readable message.
- Status messages carry a timestamp and a sequence number.
- There is no public `ExecuteTask` or `ExecuteMission` action between separate nodes. Tasks and missions are internal to one package (TD-05, TD-06).

### 6.5 QoS profiles

[V, S7] A connection forms only when profiles are compatible. A transient-local subscriber needs a transient-local publisher to receive anything. [V, S2] `tricycle_controller` uses the system default profile for its command and odometry.

| Data | Reliability | Durability | History | Notes |
|---|---|---|---|---|
| Scans, images, IMU | best effort | volatile | keep last, small | Sensor-data profile. Subscribers must match. |
| Velocity chain | reliable | volatile | keep last 1 | Never latch motion commands |
| Odometry, joint states | reliable | volatile | keep last 10 | Confirm against publisher defaults |
| `/map`, `robot_description`, `/tf_static` | reliable | transient local | keep last 1 (static TF uses the tf2 profile) | Late joiners need them |
| Mission status, queue, robot status, load state | reliable | transient local | keep last 1 | Current state for late joiners |
| `/safety/state` | reliable | transient local | keep last 1 | Publish periodically too. Consumers check message age; deadline or liveliness is optional extra detection. |
| `/fork/state` | reliable | volatile | keep last 1 | Periodic; check age |
| Mission events | reliable | volatile | keep last 50 or more | Persistence, not QoS, provides history |
| Diagnostics | reliable | volatile | keep last 10 or more | |

QoS does not replace application timeouts. A latched message can be old.

### 6.6 Parameters

- Each package owns its YAML. Launch files select profiles.
- Wheel radius, wheelbase, joint limits and footprints appear in several consumers. Keep one specification and validate the copies against it.
- Safety limits are read at startup and are not changeable from the web.

---

## 7. TF Tree Design

### 7.1 Conventions

- [V, S6] REP-105 defines `map → odom → base_link` as a tree. Odometry is continuous but drifts; the map frame may jump. Localization publishes `map → odom`, not `map → base_link`.
- REP-103 axes: X forward, Y left, Z up.
- `base_footprint` is a project choice between `odom` and `base_link`.
- [D] `base_link` is at the load-wheel axle centre (CAD origin). +X points to the drive wheel (F1). [D] This makes **pallet pickup a reverse motion**. The forward direction needs your confirmation.

### 7.2 Diagram 4: TF tree

> **Update 2026-11-30 (Step 05A):** `laser_frame`, `camera_link` and `camera_optical_frame` below are replaced by `lidar_nav_frame`, `lidar_front_left_frame`, `lidar_front_right_frame`, `camera_fork_link` and `camera_fork_optical_frame`. Proposed scan topics: `/scan` (top LiDAR), `/scan_front_left`, `/scan_front_right`; how to combine them is TBD. See `02_SENSORS.md`.

Dashed edges are conditional on unverified mechanics or sensors.

```mermaid
flowchart TB
    map -->|"SLAM or AMCL"| odom
    odom -->|"controller or EKF"| base_footprint
    base_footprint -->|"static"| base_link

    base_link -->|"static in v1"| load_wheel_left_link
    base_link -->|"static in v1"| load_wheel_right_link
    base_link -->|"revolute"| steering_link
    steering_link -->|"continuous"| drive_wheel_link
    base_link -.->|"static in v1"| castor_left_link
    base_link -.->|"static in v1"| castor_right_link

    base_link -.->|"static"| mast_link
    mast_link -.->|"prismatic"| fork_carriage_link
    fork_carriage_link -->|"static"| fork_tip_frame

    base_link -.->|"static"| laser_frame
    base_link -.->|"static"| imu_link
    base_link -.->|"mount TBD"| camera_link
    camera_link -.->|"static"| camera_optical_frame
```

### 7.3 Publishers

| Transform | Kind | Publisher | Notes |
|---|---|---|---|
| `map → odom` | dynamic | `slam_toolbox` **or** `amcl` | Never both |
| `odom → base_footprint` | dynamic | `tricycle_controller` (`enable_odom_tf: true`, `base_frame_id: base_footprint`) **or** EKF | [V, S3] Controller default is off, with `base_link`. Choose one publisher. |
| `base_footprint → base_link` | static | `robot_state_publisher` | [D] z ≈ +0.100 m |
| `base_link → steering_link` | dynamic (revolute) | `robot_state_publisher` from joint states | [D] x ≈ 0.804 m, y = 0 |
| `steering_link → drive_wheel_link` | dynamic (continuous) | same | Height and lateral or trail offset TBD |
| load wheels, castors | static in v1 | `robot_state_publisher` | See below |
| mast and fork joints | dynamic (prismatic) | same | Stage count TBD |
| `fork_tip_frame`, sensor frames | static | same | Poses TBD. Add one frame for each real sensor. |
| detected pallet frame | dynamic, optional | pallet detector | Prefer a stamped pose topic; publish TF only if consumers need it |

- Any non-fixed joint needs a joint state, or its transform is missing. Unactuated wheels have no controller feedback. Model them as fixed in version 1, or add simulated state interfaces if rotation or castor swivel must be modelled. Physics may need a separate low-friction contact model.
- A camera mounted on the carriage would be a child of `fork_carriage_link`. Its location is TBD.
- A two-stage mast may add `mast_inner_link`. [V, S4] gz_ros2_control supports mimic joints; a mimic joint must not declare command interfaces. Confirm the whole chain before relying on it.

### 7.4 Localization and odometry

1. The odometry source publishes the smooth `odom → base_footprint` motion.
2. SLAM or AMCL compares sensor data with the map and publishes the correction `map → odom`.
3. Local control and costmaps work in `odom`; global planning works in `map`.
4. With an EKF, set `enable_odom_tf: false` and fuse the wheel odometry with IMU data. The EKF then publishes the transform and `/odom`.
5. All nodes use the same time source. Simulation uses `use_sim_time` everywhere. A mismatched clock also breaks command timeouts, which compare message stamps [V, S2].

---

## 8. Robot Controller Architecture

### 8.1 Drive configuration

[D] CAD geometry indicates one steered drive wheel near +X, two fixed load wheels on the rear reference axle, and two castors (overview §3.3). **This is not confirmed.** Powered wheels, steering range and axis offsets are TBD. Confirm them before building the controller. If the confirmed layout differs, revisit this section.

### 8.2 Kinematics (valid only for the confirmed single steered-wheel layout)

With wheelbase `L`, wheel radius `r`, steering angle `α` and wheel angular speed `ws`:

```
Forward:  v = ws·r·cos α          ω = ws·r·sin α / L
Inverse:  α = atan(ω·L / v)       ws = v / (r·cos α)        (v ≠ 0)
Pivot:    α = ±90°                ws = |ω|·L / r            (v = 0, ω ≠ 0)
Minimum turning radius at base_link: R = L / tan(α_max)
```

[V, S2] These match the installed controller's source. They assume the steering axis passes through the wheel contact centreline, with no trail or lateral offset.

[D] With L ≈ 0.804 m:

| Maximum steering angle (hypothetical) | 90° | 75° | 60° | 45° |
|---|---|---|---|---|
| Minimum radius at `base_link` | 0 | 0.22 m | 0.46 m | 0.80 m |

[D] The unloaded fork tip corner is about 1.29 m from `base_link`. Even a zero-radius pivot sweeps at least that radius, before margin. A pallet may increase it.

### 8.3 ros2_control structure

| Joint (proposed) | Command | State | Controller |
|---|---|---|---|
| `steering_joint` | position | position | `tricycle_controller` |
| `drive_wheel_joint` | velocity | velocity (position for diagnostics) | `tricycle_controller` |
| `fork_lift_joint` | position (or velocity if hardware requires) | position, velocity | fork controller |

| Fork controller option | For | Against |
|---|---|---|
| `joint_trajectory_controller` with one joint **(recommended to evaluate first)** | Standard trajectory action, interpolation, tolerances | More configuration; real hydraulic behaviour may not follow position trajectories |
| `forward_command_controller` or position forwarder | Very simple | No profiling or goal checking; supervisor must do both |
| Custom controller | Fits hydraulics, interlocks | Most code and testing |

`fork_supervisor` adds homing, travel limits, goal acceptance, stall and timeout detection, interlocks with motion and safety state, and one `/fork/set_height` interface independent of the controller chosen.

### 8.4 Controller behaviour that needs design work

| Behaviour [V, S2 unless noted] | Consequence | Action |
|---|---|---|
| Drive speed is scaled down while the steering error exceeds 30° | Response lags during large steering changes | Model realistic steering rate; tune planner limits |
| A zero command targets steering angle 0 (F3) | [D] Stopping in a curve may straighten the path while still moving; the wheel moves while stationary | Test braking footprint. Option A: accept, with margins. Option B: LOLO-owned controller derived from or replacing it, holding steering angle at zero speed. Decide at stage 3. |
| `v` near zero with nonzero `ω` produces angles near ±90° | Sudden large steering motion | Limit in the gate; apply minimum-speed and radius rules |
| Independent drive and steering limiters (F4) | [D] Inconsistent motion when clamped | Keep requests within steering limits upstream. If scaling, scale `v` and `ω` by the same factor. |
| Command timeout, default 500 ms; zero stamps are replaced with the current time | Stops on a silent publisher | Always stamp commands; set the timeout from stopping-distance analysis |

[V, S1] The sample Nav2 velocity smoother sets `scale_velocities: false`. Evaluate `true` to preserve path curvature.

### 8.5 From Nav2 to the wheels

`controller_server` → `/cmd_vel_nav` → `velocity_smoother` → mux → `collision_monitor` → `velocity_gate` → `tricycle_controller` → steering position and drive velocity.

Only `linear.x` and `angular.z` are used [V, S3]. Nav2 must be configured so it never needs lateral velocity.

[V, S3] `tricycle_steering_controller` is **not** the matching candidate: it expects two traction wheels on a fixed axle and a separate steered wheel.

### 8.6 Simulation and hardware

| Item | Simulation | Hardware (future) |
|---|---|---|
| ros2_control plugin | `gz_ros2_control/GazeboSimSystem` [V, S4] | LOLO hardware interface in `lolo_controller` |
| controller_manager host | Gazebo system plugin `gz_ros2_control::GazeboSimROS2ControlPlugin` [V, S4] | `ros2_control_node` |
| Controllers, joint names, units, ROS interfaces | Same | Same |
| Feedback | Simulated, optionally with noise | Encoders and fork sensors (TBD) |
| Command-loss protection | Controller timeout | Controller timeout **plus drive-level watchdog** |

Simulation physics will not reproduce hydraulic dynamics, tyre slip or load deflection without extra modelling.

---

## 9. Autonomous Navigation Architecture

### 9.1 Mapping

1. Start the platform, controllers, safety chain, teleop and `slam_toolbox`. No AMCL and no map server.
2. Drive manually through the site, closing loops.
3. Save the occupancy map and slam_toolbox pose graph to the site data directory, with a version and date.
4. Review and, if needed, clean a copy of the map. Keep the original.

### 9.2 Localization

1. Start `map_server` and AMCL (or evaluate slam_toolbox localization mode).
2. Set the initial pose by operator, or from a known home station that has been verified.
3. Treat localization as ready only after pose covariance and sensor-match checks pass (thresholds TBD).
4. If localization is lost or jumps beyond a limit, pause the mission and require recovery.

AMCL alone is unlikely to give pallet insertion accuracy. [R] Use relative perception during docking.

### 9.3 Nav2 configuration direction

| Item | Recommendation | Condition or risk |
|---|---|---|
| Global planner | Evaluate Smac Hybrid-A* with `REEDS_SHEPP` [V, S5 option] and the minimum radius from §8.2; State Lattice as alternative | Asymmetric footprint needs full footprint checking |
| Path follower | Evaluate MPPI with its Ackermann motion model if steering is below 90°. [V, S1] `Ackermann` and `DiffDrive` models exist in the installed library. | Configuration syntax differs between S5 and the installed release. Verify against Jazzy. DiffDrive is justified only if full pivoting works well. |
| Reversing | Allow where planned; use maneuver-specific limits | Rearward (−X) sensing must cover the forks and any load |
| Footprint | Polygon from CAD plus margin; loaded variant | `base_link` is not the geometric centre |
| Local costmap | Rolling window in `odom` with obstacle or voxel and inflation layers | Sensor layout TBD |
| Global costmap | Static, obstacle, inflation, keepout and speed filters | |
| Behaviour tree | Project-owned trees | [D] Generic spin and backup recoveries can be unsafe: the forks sweep widely, and backing up moves **toward the forks** |
| Waypoints and routes | Start with named stations; evaluate `route_server` for fixed aisle lanes | [V, S1] `nav2_route` is installed |

Remove or restrict the Spin behaviour when it is kinematically impossible, loaded, or near racks.

### 9.4 Obstacle avoidance: three levels

| Level | Component | Reaction |
|---|---|---|
| Planning | Global and local costmaps | Replan around obstacles |
| Reactive software | `collision_monitor` | Slow or stop. [V, S5] It stops when a source is older than `source_timeout`, unless disabled with 0. It is not a certified safety function. Confirm behaviour in 1.3.13. |
| Hardware (future) | Safety scanners and safety controller | Rated protective stop, independent of ROS |

Never set `source_timeout: 0.0` on a protective source.

### 9.5 Footprint and load

`footprint_manager` selects a polygon from `/robot/load_state`. `UNKNOWN` selects the largest approved footprint. Collision monitor zones must change consistently. Load state is task knowledge until a load sensor exists (TBD).

### 9.6 Failure handling

| Failure | Detection | First response | Escalation |
|---|---|---|---|
| No path | Planner error | Wait, clear costmaps once, replan | Hold; report blocked route |
| Path blocked | Collision monitor or progress checker | Stop and wait for a bounded time | Reroute, then operator |
| Robot not progressing | Progress checker | Stop, replan | Operator; no repeated blind recovery |
| Localization uncertain | Covariance or consistency checks | Pause mission | Operator relocalization |
| Sensor stale | Collision monitor, watchdog | Stop | Fault until restored and acknowledged |
| Controller inactive or odometry stale | Watchdog | Stop | Fault |
| Action server lost or timeout | Task manager | Request cancel; verify stationary | Hold mission |

Retry counts and times are TBD and must be bounded.

---

## 10. Task and Mission Management Architecture

### 10.1 Terms

| Term | Meaning | Example |
|---|---|---|
| Mission | Ordered tasks with priority and schedule. Every request is a mission, even with one task. | Move three pallets, then charge |
| Task | One operator-meaningful unit | Transport pallet from A to B |
| Step | One executable action in a task | Navigate, engage, lift, retreat |

One package and one node own all three. There is no `lolo_mission_manager`.

### 10.2 Modules

| Module | Responsibility |
|---|---|
| API | Validate requests, reject duplicates by request ID, serve queue operations |
| Queue and scheduler | Priority, FIFO within priority, earliest start time, battery gate (thresholds TBD) |
| Mission state machine | Task sequencing and mission result |
| Task state machine | Step sequencing, preconditions, postconditions |
| Step executors | Adapters for navigation, docking, fork and wait |
| Recovery policy | Per-step retries, safe hold, operator requirements |
| Operating mode | Authoritative mode and its interlocks |
| Persistence | Journal state transitions; SQLite is the first candidate |
| Station registry | Station names mapped to navigation poses and dock IDs. Dock geometry stays in `lolo_docking`. |

Only one mission is active. A new urgent mission waits for a safe boundary; it does not silently preempt a carried load. The state machines must be testable without ROS.

### 10.3 States

**Operating mode:** `BOOT`, `IDLE`, `MANUAL`, `AUTONOMOUS`, `PAUSED`, `FAULT`, `ESTOP`. The task manager reports `ESTOP` by mirroring safety state; it cannot clear it. `lolo_safety` works even if the task manager is stopped.

**Mission:**

```mermaid
stateDiagram-v2
    [*] --> QUEUED
    QUEUED --> ACTIVE : scheduled and ready
    QUEUED --> CANCELLED : cancel
    ACTIVE --> PAUSING : pause or interruption
    PAUSING --> PAUSED : verified stationary
    PAUSED --> ACTIVE : resume checks pass
    ACTIVE --> HELD : recovery exhausted
    PAUSED --> HELD : resume checks fail
    HELD --> ACTIVE : operator approves retry
    ACTIVE --> CANCELLING : cancel
    PAUSED --> CANCELLING : cancel
    HELD --> CANCELLING : cancel
    CANCELLING --> CANCELLED : safe state reached
    CANCELLING --> HELD : cannot reach safe state
    ACTIVE --> SUCCEEDED : all tasks done
    HELD --> FAILED : operator closes
    SUCCEEDED --> [*]
    FAILED --> [*]
    CANCELLED --> [*]
```

**Task:** `PENDING → PREPARING → EXECUTING → VERIFYING → SUCCEEDED`, with `PAUSED`, `RECOVERING`, `HELD`, `CANCELLED` and `FAILED` as side states. The task records its current step index, attempt count and load state.

**Step:** `NOT_STARTED → RUNNING → DONE`, or `INTERRUPTED`, `FAILED` or `OUTCOME_UNKNOWN`. Never assume an interrupted physical step completed.

### 10.4 Diagram 5: pallet transport workflow

```mermaid
flowchart TB
    R["1 Receive and validate request"] --> P{"Preconditions met?"}
    P -->|"no"| REJ["Reject or keep queued with reason"]
    P -->|"yes"| N1["2 Navigate to pickup staging pose"]
    N1 --> PRE["Set fork to entry height"]
    PRE --> AL1["3 Detect and align with pallet"]
    AL1 --> INS["4 Insert forks"]
    INS --> CK1{"Insertion verified?"}
    CK1 -->|"yes"| LIFT["5 Lift to transport height"]
    LIFT --> CK2{"Load verified?"}
    CK2 -->|"yes"| EXIT["Apply LOADED footprint and limits, then retreat clear"]
    EXIT --> N2["6 Navigate to destination staging pose"]
    N2 --> AL2["7 Align with destination"]
    AL2 --> LOW["8 Lower forks"]
    LOW --> CK3{"Pallet seated?"}
    CK3 -->|"yes"| REL["9 Release: retreat straight until clear"]
    REL --> DONE["10 Verify, mark UNLOADED, report completion"]

    N1 -.->|"failure"| REC["Per-step recovery or HELD"]
    AL1 -.->|"failure"| REC
    CK1 -->|"no"| REC
    CK2 -->|"no"| REC
    N2 -.->|"failure"| REC
    AL2 -.->|"failure"| REC
    CK3 -->|"no"| REC
```

The loaded footprint and load speed limits take effect **before** the first motion that moves the pallet, including the retreat. Rack handling requires different height steps; floor or rack operation is TBD.

### 10.5 Step contract

| Step | Interface | Success evidence | On failure | Pause or interruption |
|---|---|---|---|---|
| 1 Request | `SubmitMission` service | Valid stations and constraints | Reject with code | Not applicable |
| 2 Navigate | `NavigateToPose` action | Arrival within tolerance, with the forks (−X) facing the pallet | Bounded retry, then HELD | Cancel goal, confirm stationary, resend on resume |
| Entry height | `SetForkHeight` action | Height feedback | HELD | Stop and hold fork |
| 3–4 Align and insert | `EngagePallet` action | Pose error and insertion depth within limits (sensors TBD) | Controlled retreat only if verified safe | Stop. Resume by re-detecting; do not replay the old path. |
| 5 Lift | `SetForkHeight` action | Height plus load verification (TBD) | HELD; no automatic lowering | Hold height |
| Retreat | `Retreat` action | Clearance reached | HELD | Stop; recompute remaining motion |
| 6 Navigate loaded | `NavigateToPose` action | Arrival | HELD with load | Stop and hold load; never auto-lower |
| 7 Align destination | `PlacePalletApproach` action | Pose within limits | HELD with load | Re-detect |
| 8 Lower | `SetForkHeight` action | Height and seating evidence | HELD | Stop and hold |
| 9 Release | `Retreat` action | Forks clear | HELD; no navigation | Stop |
| 10 Complete | status and event topics | Postconditions recorded | Operator reconciliation | Not applicable |

Topics carry status. Services manage the queue. Actions perform physical work.

### 10.6 Cancellation, errors and restart

- **Cancel is not "go home".** It stops the active step and reaches a defined safe hold. With a pallet loaded or forks inserted, the robot holds and asks the operator.
- A cancel request is not complete until downstream actions confirm termination and motion is verified stopped.
- Errors carry a category (navigation, docking, fork, safety, localization, system), a code and recoverability.
- A safety stop interrupts the active step. Clearing it never restarts motion; the operator must resume.
- Manual override pauses the mission. Resume requires pose, fork and load reconciliation.
- After restart, an active mission becomes `HELD`, load state becomes `UNKNOWN`, and the operator confirms the physical state.

---

## 11. Web Bridge Architecture

### 11.1 Structure

One gateway process hosts FastAPI and an rclpy node. ROS callbacks and the web event loop run on separate executors or threads, with a thread-safe queue between them. Do not block either loop. The frontend (React or Next.js, TBD) lives outside `src/`.

### 11.2 Diagram 6: web communication

```mermaid
sequenceDiagram
    participant U as Browser
    participant G as Web gateway
    participant T as Task manager
    participant R as Robot subsystems

    U->>G: Sign in over HTTPS
    G-->>U: Session
    U->>G: Open authenticated WebSocket
    G-->>U: State snapshot
    U->>G: POST mission with request ID
    G->>G: Check role and schema
    G->>T: SubmitMission service
    T-->>G: Accepted with mission ID, or rejected
    G-->>U: HTTP result
    T->>R: Action goals
    R-->>T: Feedback and results
    T-->>G: Status and events
    G-->>U: WebSocket events
    Note over U,R: If the link drops, safety continues unchanged
    U->>G: Reconnect
    G-->>U: Fresh snapshot, then events
```

### 11.3 REST API (proposed, under `/api/v1`)

| Method and path | Role | Purpose |
|---|---|---|
| `POST /auth/login`, `POST /auth/logout` | any | Session |
| `GET /robot` | viewer | Status, pose, mode, load, battery, data age |
| `GET /maps/current`, `GET /maps/current/image` | viewer | Metadata and rendered map |
| `GET /stations` | viewer | Selectable destinations |
| `POST /missions` | operator | Create mission or single task |
| `GET /missions`, `GET /missions/{id}` | viewer | Queue, history, detail |
| `POST /missions/{id}/pause`, `/resume`, `/cancel` | operator | Control |
| `POST /missions/{id}/retry` | operator | Retry a held step when allowed |
| `POST /robot/stop` | operator | **Software stop request**, labelled as not an emergency stop |
| `POST /robot/safety-reset` | supervisor, policy TBD | Forward checked reset; may be disabled remotely |
| `GET /diagnostics`, `GET /errors` | viewer | Health and faults |
| `PUT /robot/initial-pose` | supervisor | Relocalize while stationary |
| `GET /health` | monitoring | Gateway health and ROS readiness |

Report outcomes honestly: `201` or `202` with an ID means the **task manager accepted** the request, not that work finished. Use explicit errors: invalid, unauthorised, conflict, unavailable, timeout. A timeout means the outcome is unknown; the client re-queries using the request ID.

### 11.4 WebSocket events

```json
{ "v": 1, "type": "mission.status", "seq": 1042, "stamp": "…", "data": {} }
```

| Event | Rate guidance (targets TBD) |
|---|---|
| `robot.pose` | Throttled, for example 5–10 Hz |
| `robot.status`, `fork.state`, `safety.state` | On change plus heartbeat |
| `mission.status`, `queue.state`, `mission.event` | On change |
| `diagnostics.summary`, `error` | On change |
| `map.updated` | On change; fetch image by REST |
| `nav.path`, downsampled scan | Optional, throttled |

Commands use REST, so authorisation, validation and auditing share one path. The browser shows data age and a disconnected state. It never shows old data as current.

### 11.5 Map visualization

Convert the occupancy grid to an image, with resolution, origin and version. The frontend transforms map poses to pixels, including origin yaw. Never stream raw sensor data at full rate.

### 11.6 Security

- TLS (through a reverse proxy is acceptable), isolated robot network, no direct internet exposure.
- Roles: viewer, operator, supervisor or admin. Check them on the server.
- Short-lived sessions or tokens; hashed passwords or an external identity provider (TBD). Authenticate WebSocket connections and recheck expiry. Avoid tokens in URLs.
- Restrict CORS and WebSocket origins. Use CSRF protection with cookie sessions. Rate-limit login and commands.
- Audit every command with user, time and result.
- No generic topic, service or parameter passthrough, and no exposed rosbridge in production.
- Securing the ROS graph itself (network isolation, SROS 2) is a separate decision; web login does not protect DDS.
- **No web driving in the first release.**

---

## 12. Safety and Diagnostics Architecture

> **Software in this design is not a certified safety function.** A software emergency stop alone is not sufficient for industrial hardware.

### 12.1 Interaction

```mermaid
flowchart LR
    HW["Hardware safety chain (future, independent of ROS)"] -->|"removes motion power or triggers rated stop"| ACT["Drive, steering, lift actuators"]
    HW -.->|"status mirror only"| SUP["safety_supervisor"]
    SENS["Sensors and watchdogs"] --> SUP
    FORK["fork and joint state"] --> SUP
    SUP --> GATE["velocity_gate"]
    SUP --> FSUP["fork_supervisor"]
    SUP -->|"safety state"| TM["task_manager"]
    SUP -->|"speed limit"| NAV["Nav2"]
    DIAG["lolo_diagnostics"] -->|"health"| TM
    GATE --> CTL["drive controller"]
    CTL --> ACT
    FSUP --> ACT
```

(`fork_supervisor` reaches the actuators through its ros2_control controller.)

### 12.2 Velocity gate rules

1. It is the only publisher of the drive controller command. Verify this in tests; a ROS graph does not enforce it by itself.
2. It starts blocked and opens only with fresh safety state and healthy required inputs.
3. It never repeats an old nonzero command or gives stale input a new timestamp.
4. When blocked it publishes zero. If it dies, the controller timeout stops commands. If the controller manager or computer fails, only a hardware watchdog helps.
5. It limits speed from mode, fork height, load state, steering state and zone. It scales `v` and `ω` together to keep curvature (§8.4).
6. Protective stopping never depends on the task manager or web bridge. **Autonomous** motion additionally requires fresh `/robot/status` in `AUTONOMOUS` mode; losing it only blocks motion. Manual operation works without the task manager. Unknown load state means the most restrictive loaded limits. Testing navigation before stage 6 needs an explicit simulation-only override, disabled in the hardware profile.
7. Manual mode keeps these limits.

**Command arbitration:** candidate priority is teleop with deadman, then docking, then navigation. After arbitration, one velocity topic no longer shows which source sent a command. Mode-based blocking therefore needs the arbiter to apply mode locks, or to report the active source in step with its output. `twist_mux` is a candidate (it needs installation, and its stamped-message and locking behaviour must be confirmed). A small arbiter in `lolo_safety` is the alternative if `twist_mux` cannot meet this.

**Docking exception:** the forks must enter a pallet that protective zones see as an obstacle. Use dedicated docking zone profiles only during the verified insertion phase, with a very low speed cap, expected-geometry checks and time limit, and automatic restoration. **Never disable the whole collision monitor.** [V, S1] The installed monitor offers a toggle service; do not use it to enable insertion. Mechanism and risk assessment: TBD.

### 12.3 Safety states and reactions

| State | Meaning |
|---|---|
| `OK` | Motion permitted within limits |
| `LIMITED` | Reduced speed or restricted motion |
| `PROTECTIVE_STOP` | Stop from obstacle or condition; clears according to policy, with no automatic mission resume after a latched case |
| `FAULT` | Latched fault; reset after cause is removed |
| `ESTOP` | Emergency stop active or reported; reset after hardware or simulated release |

| Condition | Drive | Fork | Mission | Recovery |
|---|---|---|---|---|
| Emergency stop | Stop | Stop and hold (hardware must define safe behaviour) | Pause or hold | Physical release, checked reset, operator resume |
| Obstacle protective stop | Stop or slow | Policy by phase | Wait, then pause | Zone clear |
| Required sensor stale | Stop | Hold | Pause | Restore and verify |
| Fork limit | Restrict if unsafe | Block motion further into the limit; allow a verified way back | Hold if unexpected | Inspect |
| Fork sensor fault or mismatch | Stop | Stop | Hold | Service and re-home |
| Controller or steering tracking fault | Stop | Hold | Hold | Reset after cause fixed |
| Localization lost | Stop autonomy | Hold | Pause | Relocalize |
| Teleop link loss | Stop teleop motion | Stop jog | Remain paused | Fresh deadman input |
| Web link loss | No safety change | No change | Continue or pause by configured policy (TBD) | Reconnect |
| Task manager failure | Autonomous motion blocked when `/robot/status` goes stale (§12.2) | Supervisor stops fork if goal ownership is lost | Restart into HELD | Operator |
| Safety supervisor silent | Gate closes | Fork supervisor stops | Pause | Restore |
| Low battery | Limit by threshold | Restrict lifting by threshold | Finish safely or charge | Thresholds TBD |
| Critical diagnostic | According to fault mapping | According to mapping | Hold | By fault |

The task-manager row matters because [A] Nav2 may continue an accepted goal after its client dies; verify this. On restart, the task manager must cancel outstanding navigation, docking and fork goals, confirm the robot is stationary, and only then leave `BOOT` for `IDLE` or `HELD`. The gate stays closed to autonomous sources until the mode is `AUTONOMOUS` again.

### 12.4 Diagnostics

- Components publish through `diagnostic_updater`; the aggregator groups results.
- Monitor: topic rates and ages, TF age, controller state, tracking errors, sensor status, localization, compute load, storage, temperatures, communications and battery, as data exists.
- Diagnostics **report**. Time-critical stops use direct watchdogs in `lolo_safety`, not the aggregated summary.
- Define a fault catalogue with code, severity, response and reset condition.

### 12.5 Simulation versus real hardware

| Aspect | Simulation | Real hardware requirement |
|---|---|---|
| Emergency stop | Simulated input and state | Hardwired devices and safety-rated circuit that act without ROS |
| Obstacle protection | Simulated scan and collision monitor | Rated protective devices with validated fields and muting |
| Stopping | Software zero and timeout | Validated brakes, drive stop function and stopping distances, loaded and unloaded |
| Lift | Joint limits | Physical stops, limit devices, load holding, overload protection |
| Stability | Not proven by simulation | Mass and centre-of-mass analysis and testing |
| Reset | Software | Deliberate reset by an authorised person; no automatic restart |
| Approval | Tests | Risk assessment and competent review. Assess ISO 3691-4 (driverless industrial trucks) and local rules; the standard was not reviewed for this document. |

No simulation result authorizes hardware motion.

---

## 13. System Bringup Architecture

### 13.1 Launch files (in `lolo_bringup`)

| Launch | Composes |
|---|---|
| `platform.launch.py` | Description; simulation **or** hardware drivers; controllers |
| `base.launch.py` | Platform, safety chain, teleop; diagnostics when available |
| `mapping.launch.py` | Base and SLAM |
| `autonomy.launch.py` | Base, localization, navigation, docking, task manager |
| `web.launch.py` (include) | Web gateway |
| `rviz.launch.py` (include) | Developer view |

Arguments: `use_sim`, `world` or `robot_profile`, `map`, `site_data_dir`, `use_web`, `use_rviz`, `use_ekf`. Derive `use_sim_time` from `use_sim` so they cannot disagree. Mapping and localization are mutually exclusive.

### 13.2 Diagram 7: startup sequence (simulation, autonomy)

```mermaid
sequenceDiagram
    participant B as bringup
    participant G as Gazebo and model
    participant C as controllers
    participant S as safety chain
    participant L as localization
    participant N as navigation and docking
    participant T as task manager
    participant W as web gateway

    B->>G: Start world, clock, robot_state_publisher
    B->>G: Spawn robot and start sensor bridge
    G-->>B: Spawned, clock and sensors active
    B->>S: Start safety chain (gate blocked)
    B->>C: Spawn joint_state_broadcaster, drive and fork controllers
    C-->>B: Controllers active
    C-->>S: Joint, odometry and fork data healthy
    B->>L: Start map server and AMCL
    Note over L: Wait for initial pose and quality check
    L-->>B: map to odom valid
    B->>N: Configure and activate lifecycle nodes
    N-->>B: Action servers ready
    B->>T: Start in BOOT
    T->>T: Restore journal, run readiness checks
    T-->>B: IDLE, or HELD mission needing operator
    B->>W: Start gateway
    W-->>B: Reports readiness
```

### 13.3 Readiness rules

- Order by **observed readiness** (process events, controller spawner exit, lifecycle state, topic and TF freshness), not by fixed delays alone. Launch order does not guarantee readiness.
- The safety chain starts early and blocked. Teleop works only after controller and gate readiness.
- On real hardware, controllers activate with zero drive and hold behaviour, with no unintended steering or fork movement.
- The web gateway may start earlier and report "not ready".
- Starting or restarting any node never starts motion by itself.

---

## 14. Reference Repository Comparison

Static reading of source; neither project was run.

| Topic | Reference 01 (S8) | Reference 02 (S9) | LOLO decision |
|---|---|---|---|
| Platform | Humble, Fortress | Jazzy, Harmonic | **Adopt** Reference 02's platform |
| Robot | Small differential forklift | Differential AMR | **Avoid** copying kinematics or values |
| Packages | Fine-grained, with separate mission, remote, traffic and vision packages | Compact description-to-navigation set | **Adapt** to the approved 14 |
| Description | Xacro with lift | Modular Xacro | **Adopt** Reference 02's structure |
| Simulation | Gazebo-native plugins; ros2_control plugin commented out | Native DiffDrive plugin and bridge | **Avoid** native drive plugins; use ros2_control |
| ros2_control | Configuration present, not the active simulation path | Hardware branch only, legacy plugin name | **Adapt**: same controllers in both modes |
| SLAM and localization | slam_toolbox, AMCL, optional EKF | Same family, with TF ownership notes | **Adopt** TF ownership |
| Navigation | Nav2, routes, MPPI, virtual layer | Nav2 with selectable controllers, route graph | **Adapt** configuration layout; retune |
| Virtual walls | Custom layer (directory empty in the shallow clone) | Third-party virtual layer | Evaluate standard keepout filters first |
| Task management | Task queue, step expansion, retries, actions | Not present | **Adopt** step expansion and action clients |
| Mission management | Separate package calling an action; no queue | Not present | **Adapt** into `lolo_task_manager` |
| Pause and resume | Message constants only; no logic found in the task or mission packages | Not present | Design new (§10) |
| Docking | opennav_docking, ArUco, dock database, fork workflow in docking; task manager calls docking server directly | Not present | **Adapt**: one orchestrator; docking never commands the fork |
| Safety | Advisory outputs, not enforced, not in bringup | Not present as a package | **Avoid**; enforce in the command path |
| Web | FastAPI, rosbridge, video; JSON in `String` topics; "accepted" means published; open CORS | Not present | **Adapt** FastAPI; **avoid** the rest |
| Diagnostics | Dedicated package and custom messages | Not present | **Adapt** using standard diagnostic messages |
| Interfaces | Large message set | None specific | **Avoid** bulk copying |
| Sensors | Lidar, IMU, RGB-D | Two lidars with scan merger, cameras, ultrasonics | Reuse merger idea only if the sensor layout needs it |
| Paths | Hard-coded user paths in places | Not audited | **Avoid** |

**Useful packages to study:** Reference 01's `forklift_task_manager`, `forklift_docking`, `forklift_controller` and `forklift_web_bridge`; Reference 02's `trailobot_description`, `trailobot_gazebo`, `trailobot_slam`, `trailobot_localization` and `trailobot_navigation`. Check licences and record attribution before reuse.

---

## 15. Technical Decisions and Trade-offs

All entries are **[R]** and await approval.

### TD-01 ROS 2 and Gazebo
| | |
|---|---|
| Recommended | Jazzy with Gazebo Harmonic; pin and record versions |
| Alternatives | Humble with Fortress (matches Reference 01); a newer ROS 2 release |
| Pros / cons | Installed here and matches Reference 02. Newer online docs and Humble examples may not apply (F7). |
| Risks | API and parameter drift after package updates |
| Needed | Target onboard computer and OS; required support period |

### TD-02 C++ and Python
| | |
|---|---|
| Recommended | §4.1: C++ for controller, safety and docking; Python for orchestration, diagnostics, web and launch |
| Alternatives | All C++; mostly Python |
| Pros / cons | Fits timing needs and iteration speed, but needs two toolchains. All C++ slows web and workflow work; Python cannot implement ros2_control plugins. |
| Risks | C++ and Linux alone do not give real-time or safety guarantees |
| Needed | Team skills; hardware timing requirements |

### TD-03 ros2_control
| | |
|---|---|
| Recommended | One ros2_control path for simulation and hardware; evaluate `tricycle_controller`; supervised standard fork controller |
| Alternatives | Gazebo drive plugin; custom LOLO controller; vendor controller outside ros2_control |
| Pros / cons | Standard and portable. The tricycle controller has stop-time steering behaviour and independent limiters (§8.4). A custom controller gives control but needs more testing. |
| Risks | Wrong kinematic assumption; offset steering geometry unsupported by the simple model |
| Needed | Confirmed wheel layout, steering geometry and limits, actuator interfaces, fork actuation. Also check the controller's maintenance status at adoption. |

### TD-04 Navigation integration
| | |
|---|---|
| Recommended | Project-owned Nav2 launch; one stamped velocity chain (§6.2); kinematically feasible planner |
| Alternatives | Stock bringup with remaps; Nav2 directly to controller; custom controller server |
| Pros / cons | Covers every source including docking, but we maintain the launch file and added latency |
| Risks | A missed remap bypasses protection (F5); stopping distance grows with chain latency |
| Needed | Steering range, speeds, stopping data, sensor coverage |

### TD-05 Task state management
| | |
|---|---|
| Recommended | Python hierarchical state machines (mission, task, step), explicit transition tables, journaled in SQLite |
| Alternatives | BehaviorTree.CPP (installed); a state machine library; Reference 01's two-node C++ design |
| Pros / cons | Pause, hold and persistence states are explicit and testable. Complex recovery can make state tables large; behaviour trees compose retries well but need separate lifecycle and persistence design, and C++. |
| Risks | Asynchronous action races; duplicate or lost results; incorrect restore |
| Needed | Workflow variants, scheduling rules, recovery policy |

### TD-06 Custom interfaces and mission API
| | |
|---|---|
| Recommended | Small set (§6.4); queue through services; progress through state and event topics |
| Alternatives | `ExecuteMission` action per submission; JSON strings; VDA 5050 model |
| Pros / cons | Queued work survives client disconnects and is easy to query. It needs explicit IDs, status and cancel logic that an action would partly provide. Physical steps still use actions, consistent with `CLAUDE.md`. |
| Risks | Interface churn; status and service responses becoming inconsistent |
| Needed | Fleet or VDA 5050 requirement; external system integration |

### TD-07 Web protocol
| | |
|---|---|
| Recommended | REST for commands and queries; WebSocket for server events |
| Alternatives | rosbridge; WebSocket-only; MQTT for fleet integration |
| Pros / cons | Clear authorisation and auditing, with typed schemas. The gateway needs an explicit adapter for each feature. |
| Risks | rclpy and async threading errors; slow clients; stale views |
| Needed | Users, roles, deployment network, offline need, database, frontend choice |

### TD-08 Simulation and hardware abstraction
| | |
|---|---|
| Recommended | Contract: same joint names, ros2_control interfaces, topics, types, frames and units. Only hardware plugin, sensor drivers, safety adapter, clock and parameters differ. |
| Alternatives | Separate simulation and hardware stacks; vendor SDK directly under Nav2 |
| Pros / cons | Reuses most software. A fully vendor-controlled drive or lift may need an adapter that weakens the abstraction. |
| Risks | Idealized simulation hides latency, slip, hydraulics and sensor faults |
| Needed | Motors, drivers, bus, encoders, fork sensors, safety controller, sensor models |

---

## 16. Risks and Open Questions

### 16.1 Architecture risks

Project risks R1–R13 are in overview §11. Additional or sharpened risks:

| ID | Risk | Mitigation |
|---|---|---|
| AR-01 | Docking or another source bypasses the safety chain (F5) | Own launch; automated check of drive-command publishers |
| AR-02 | Steering re-centring changes the stop path (F3) | Stage 3 braking tests; custom hold behaviour if needed |
| AR-03 | One docking direction in installed docking server (F7) | Confirm charger side; use separate arrangement or custom maneuver if directions differ |
| AR-04 | Collision zones conflict with pallet insertion | §12.2 profiles with a risk assessment |
| AR-05 | Blind reverse travel and insertion | Sensor coverage study before choosing poses |
| AR-06 | Load state wrong without a sensor | Conservative UNKNOWN handling; require load verification design |
| AR-07 | Nav2 continues after task manager failure | Mode-aware heartbeat and test |
| AR-08 | Message type or QoS mismatch silently blocks data | Interface tests; stale-input stop |
| AR-09 | Installed behaviour differs from newer documentation | Check parameters against version 1.3.13 and test |
| AR-10 | Payload stability unresolved | No load-capacity or loaded-hardware claim until resolved |

### 16.2 Open questions

| Priority | Questions | Blocks |
|---|---|---|
| Now | CAD completeness; full assembly; powered wheels; steering range, rate and axis offsets; drive-wheel height; castor type; mast stages, ratio and travel; forward direction; mass and centre of mass | Description, controller (overview §12, 1–8) |
| Before stage 3 | Actuators, drivers, encoders; fork actuation (hydraulic or electric) and sensing; speed and acceleration limits; stopping data; may `twist_mux` be installed or should arbitration be built? | Controller, safety |
| Before stages 4–5 | Sensor types, count, poses and coverage; IMU; aisle and site layout; localization accuracy | Localization, navigation |
| Before stage 7 | Pallet types; floor or rack; pose and load sensing; markers permitted; charger type and docking side; docking accuracy | Docking |
| Before stage 8 | Users and roles; frontend; web-loss mission policy; remote safety reset policy; deployment network | Web |
| Before hardware | Compute, bus, safety hardware, applicable standards, responsible safety reviewer | Hardware |

---

## 17. Recommended Development Sequence

"Stage" matches the phase numbers in overview §10. These are separate from the "Step" numbers of the design assignments. The user implements each stage; the assistant plans, reviews evidence and documents results. Each stage needs approval.

| Stage | Scope | Package(s) created | Validation evidence |
|---|---|---|---|
| 0 | Answer blocking questions; robot specification (joints, frames, limits); version control and asset policy; corrected derived meshes | none | Approved specification; scale checked in RViz |
| 1 | Robot description | (`lolo_description` exists) | URDF check, TF tree, joint-axis review |
| 2 | Simulation physics and sensors | `lolo_gazebo` | Stable model; sensor frames and clock correct |
| 3 | ros2_control, fork, velocity chain, teleop, base bringup | `lolo_controller`, `lolo_safety`, `lolo_teleop`, `lolo_bringup`, `lolo_interfaces` | Straight, arc, reverse, pivot if supported; **braking-path test (AR-02)**; publisher check; node-kill stop tests; fork limits |
| 4 | Mapping and localization | `lolo_slam`, `lolo_localization` | Saved map; measured localization error; single TF publishers |
| 5 | Navigation | `lolo_navigation` | Loaded and unloaded footprints; failure injection |
| 6 | Task and mission core with mock action servers | `lolo_task_manager` | State-transition, cancel, pause and restart tests |
| 7 | Docking and pallet workflow | `lolo_docking` | Repeated transport cycles; alignment statistics; recovery tests |
| 8 | Diagnostics, web, system integration | `lolo_diagnostics`, `lolo_web_bridge` | End-to-end mission; link-loss and security tests |
| 9 | Hardware, under a separate approved plan | hardware additions | Safety review before any motion |

**Early spikes**, in simulation and each approved separately: tricycle controller behaviour (stage 3); reverse planning in a narrow aisle (stage 5); pallet insertion perception and load simulation (before stage 7).

**Next step:** approve or amend this architecture, then start stage 0 by writing `docs/ROBOT_SPECIFICATION.md` from your answers to the "Now" questions.
