# lolo_bringup

*Starts the whole simulated system with one command.*

[← Main README](../../README.md) · [Bringup](../../docs/11_BRINGUP.md) · [Multi-robot](../../docs/MULTI_ROBOT_NAMESPACE_ARCHITECTURE.md)

| Gazebo warehouse | Nav2 in RViz |
|---|---|
| ![Gazebo warehouse](../../docs/images/readme/navigation_gazebo.jpg) | ![Nav2 in RViz](../../docs/images/readme/navigation_rviz.jpg) |

## Build

```bash
colcon build --symlink-install --packages-up-to lolo_bringup
source install/setup.bash
```

## Run

```bash
ros2 launch lolo_bringup bringup.launch.py
```

Gazebo starts first. Localization, Nav2, perception, docking and RViz follow after `startup_delay` (15 s). Then set a goal with **Nav2 Goal** in RViz.

| Argument | Default | Meaning |
|---|---|---|
| `mode` | `navigation` | `navigation` or `mapping` |
| `world` | `lolo_warehouse_v2.sdf` | or `lolo_warehouse_dev.sdf` |
| `controller_type` | `rpp` | `rpp`, `mppi`, `vp` |
| `use_route_server` | `false` | Follow the lane graph |
| `docking` | `true` | Marker detection and docking |
| `task_manager` | `true` | Mission queue |
| `teleop` | `true` | Command mux. Without it the robot does not move |
| `ps4` | `true` | PS4 controller nodes |
| `gui`, `rviz` | `true` | Windows |

Do not send a navigation goal and a docking goal at the same time: both drive the robot.

### Several robots

```bash
ros2 launch lolo_bringup multi_robot_bringup.launch.py
```

Robots are listed in `config/robots_v2.yaml`. **Partly verified:** driving works; navigation, docking and missions are not fully verified, and the simulation can pause. The robots do not coordinate with each other.

With many nodes, Cyclone DDS can run out of participants; source [`lolo_env.sh`](../../lolo_env.sh) in every terminal.
