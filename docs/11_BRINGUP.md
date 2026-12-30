# 11 — Bringup (`lolo_bringup`)

**Status: written 2026-12-08; partly validated by the user.** Simulation only, single robot.

User-reported runs (2026-12-08) of the bringup in front of pallet 8 with `dock_verified.py`: one run refused after 3 attempts (+0.84° to +0.91°), a later run verified on attempt 1 (-0.45°, side -12.7 mm). The other checks in section 4 have not been reported.

## 1. Design

One launch file, `launch/bringup.launch.py`, includes the existing launch files. It does not copy their configuration. With `navigation:=true` (default) it uses `lolo_navigation/navigation_bringup.launch.py` for AMCL, Nav2 and RViz; with `navigation:=false` it starts only `lolo_localization`.

```mermaid
flowchart LR
  B[bringup.launch.py] --> R[lolo_gazebo robot_sim<br/>world, robot, controllers, EKF, motion gate]
  B -- after startup_delay --> T[lolo_teleop mux]
  B -- after startup_delay --> N[lolo_navigation navigation_bringup<br/>AMCL, Nav2, RViz]
  B -- after startup_delay --> P[lolo_perception ArUco] --> D[lolo_docking server]
  B -- mode:=mapping --> S[lolo_slam]
```

| Choice | Reason |
|---|---|
| `sensors` is `vision` with docking, else `light` | the camera is needed only for the markers |
| `ekf` and `safety_gate` always on | Nav2 and docking depend on them |
| AMCL start pose calculated from the spawn pose and the **map origin of the world** (table `WORLDS`, below) | dev: map = world + (9.75, 6.75) [V: lolo_localization launch description]; v2: the map origin is the world origin (2026-12-21) |
| Everything except Gazebo starts after `startup_delay` (15 s) | simple wait for the robot and TF; a slower machine may need more |
| `lift_supervisor` defaults to `true` | the pick workflow (`/dock_pallet`, see [10_DOCKING.md](10_DOCKING.md) 8.10) needs the lift; the docking launch starts `docking_manager` |
| `docking_drive` defaults to `true` | the system is for simulation and moves only when a goal is sent |

### Worlds table and arguments removed (2026-12-21, requested by the user; the table was checked by a script, the launch NOT run)

`bringup.launch.py` has a table `WORLDS`: for each world the world pose of the home position (= the map origin) and the map file. `x`, `y`, `initial_x`, `initial_y` and `map` are empty by default and are filled from the table, so the world name alone selects the pose and the map. Explicit values still win.

| World | Home position and map origin | Map |
|---|---|---|
| `lolo_warehouse_v2.sdf` (**default**) | (0, 0) | `lolo_slam/maps/warehouse_v2_sim.yaml` |
| `lolo_warehouse_dev.sdf` | (-9.75, -6.75) | the default warehouse map of `navigation_bringup.launch.py` |
| any other name | as the dev world | as the dev world |

The default world changed from the dev world to v2. The argument `target_marker_id` was removed: `/dock_pallet` and `/charge_dock` set the ArUco target themselves ([10_DOCKING.md](10_DOCKING.md) section 12.3), and the ArUco node now starts with no target. A command that passes `target_marker_id:=` to the bringup is refused. `dock_verified.py` run by hand needs `ros2 param set /aruco_node target_marker_id <n>` first. Needs `colcon build --symlink-install --packages-select lolo_bringup lolo_slam` (the v2 map is installed from `lolo_slam`).

### Task manager in the bringup (2026-12-16, requested by the user; NOT run)

`bringup.launch.py` now also starts `lolo_task_manager` (`task_manager.launch.py`) after the startup delay, in navigation mode with docking. `task_manager:=false` leaves it out; mapping, `navigation:=false` or `docking:=false` leave it out too. It moves nothing until the load state is confirmed and a mission is sent ([12_TASK_MANAGER.md](12_TASK_MANAGER.md)). Do not start `task_manager.launch.py` separately as well: two nodes would share one name. Checked: the launch plan for the five argument cases and the package build; no live launch.

## 2. Use

```bash
colcon build --symlink-install --packages-select lolo_navigation
colcon build --packages-select lolo_bringup
source install/setup.bash

ros2 launch lolo_bringup bringup.launch.py                       # full system, warehouse v2, home position (0, 0)
ros2 launch lolo_bringup bringup.launch.py task_manager:=false   # the same without the missions
ros2 launch lolo_bringup bringup.launch.py world:=lolo_warehouse_dev.sdf                    # dev world, home position
ros2 launch lolo_bringup bringup.launch.py world:=lolo_warehouse_dev.sdf x:=6.7 y:=-1.0 yaw:=3.14159   # in front of pallet 8
ros2 launch lolo_bringup bringup.launch.py mode:=mapping         # SLAM
```

Dock from a second terminal: see [10_DOCKING.md](10_DOCKING.md). Arguments: `ros2 launch lolo_bringup bringup.launch.py --show-args` or the file header.

## 3. Limits

- Do not send a navigation goal and a docking goal at the same time: both write to `lolo_teleop/nav/cmd_vel`.
- Docking bypasses the Nav2 collision monitor. Nothing here is a safety function.
- No real-hardware bringup, no multi-robot (use `lolo_gazebo/multi_robot_sim.launch.py` and per-robot launches).
- The keyboard teleop still needs its own terminal.

## 4. Validation (to do)

| Check | Expected |
|---|---|
| Default launch | Gazebo and RViz open; all lifecycle managers report "Managed nodes are active" |
| `ros2 control list_controllers` | three controllers active |
| Nav2 Goal in RViz | robot drives to it |
| Launch in front of pallet 8, run `dock_verified.py` | exit code 0 or 1 with a printed reason |
| `mode:=mapping` | map grows while driving with teleop |
| Ctrl+C | all processes stop |
