# LOLO AMR Forklift

A ROS 2 autonomous forklift: robot model, Gazebo warehouse, localization, mapping, Nav2 navigation, ArUco pallet docking and task management.

> **Simulation only.** Nothing has run on hardware, all values are provisional, and nothing here is a certified safety function.

## Requirements

- Ubuntu 24.04
- ROS 2 Jazzy
- Gazebo Harmonic
- [Git LFS](https://git-lfs.com) for the robot meshes

## Build

```bash
git lfs install
git clone https://github.com/ROS2-AMR-Manipulation-Course/lolo_amr_forklift.git
cd lolo_amr_forklift
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install
source install/setup.bash
```

## Run

Navigation in the warehouse (Gazebo, localization, Nav2, docking, RViz):

```bash
ros2 launch lolo_bringup bringup.launch.py
```

The robot moves only when you send a goal. Use **Nav2 Goal** in RViz.

| Option | Effect |
|---|---|
| `mode:=mapping` | SLAM instead of navigation |
| `task_manager:=false` | Turn off missions (on by default), see [Task manager](docs/12_TASK_MANAGER.md) |
| `controller_type:=rpp\|mppi\|vp` | Choose the Nav2 controller |
| `gui:=false` | Run Gazebo without its window |

Several robots in one world (partly verified: driving works; navigation, docking and missions are not fully verified, and the simulation can pause):

```bash
ros2 launch lolo_bringup multi_robot_bringup.launch.py
```

With many nodes, Cyclone DDS can run out of participants. [`lolo_env.sh`](lolo_env.sh) raises the limit.

## Packages

| Package | Contents |
|---|---|
| `lolo_bringup` | System launch files |
| `lolo_controller` | Drive, steering and fork lift control |
| `lolo_description` | URDF/Xacro model and meshes |
| `lolo_docking` | Pallet pick, drop and charging dock |
| `lolo_gazebo` | Warehouse worlds, models and spawning |
| `lolo_interfaces` | Messages, services and actions |
| `lolo_localization` | EKF and AMCL |
| `lolo_navigation` | Nav2 configuration and route graph |
| `lolo_perception` | ArUco marker detection |
| `lolo_safety` | Software motion gate |
| `lolo_slam` | Mapping and saved maps |
| `lolo_task_manager` | Mission queue and execution |
| `lolo_teleop` | Keyboard and PS4 control |

## Demo videos

Recorded in simulation, cut and sped up. The speed is shown in each video.

| Topic | Videos |
|---|---|
| Task manager mission | [Route navigation (RPP)](docs/videos/edited/lolo_taskmanager_Route_Navigation_rpp.mp4) |
| Navigation | [RPP](docs/videos/edited/lolo_navigation_with_rpp.mp4), [MPPI](docs/videos/edited/lolo_navigation_with_mppi.mp4), [DWB](docs/videos/edited/lolo_navigation_with_dwb.mp4) |
| Mapping | [Warehouse](docs/videos/edited/mapping-warehouseV2.mp4) |
| Floor pallet | [Pick](docs/videos/edited/lolo_PickPallet_docking_with_RPP.mp4), [Drop](docs/videos/edited/lolo_DropPallet_docking_RPP.mp4) |
| Rack pallet | [Pick](docs/videos/edited/lolo_PickPalletRack_docking_with_MPPI.mp4), [Drop](docs/videos/edited/lolo_DropPalletRack_docking_MPPI.mp4) |

## Documentation

| Document | Topic |
|---|---|
| [Project overview](docs/PROJECT_OVERVIEW.md) | Analysis, risks and roadmap |
| [System architecture](docs/SYSTEM_ARCHITECTURE.md) | Original design proposal |
| [Robot description](docs/01_ROBOT_DESCRIPTION.md) | Model and meshes |
| [Sensors](docs/02_SENSORS.md) | Sensor layout |
| [Gazebo](docs/03_GAZEBO.md) | Simulation |
| [ROS 2 control](docs/04_ROS2_CONTROL.md) | Controllers and lift |
| [Teleoperation](docs/05_TELEOPERATION.md) | Manual driving |
| [Localization](docs/06_LOCALIZATION.md) | EKF and AMCL |
| [SLAM](docs/07_SLAM.md) | Mapping |
| [Navigation](docs/08_NAVIGATION.md) | Nav2 |
| [Perception](docs/09_PERCEPTION.md) | ArUco |
| [Docking](docs/10_DOCKING.md) | Pick, drop and charging |
| [Bringup](docs/11_BRINGUP.md) | System launch |
| [Task manager](docs/12_TASK_MANAGER.md) | Missions |
| [Warehouse](docs/13_WAREHOUSE_V2.md) | Warehouse layout |
| [Multi-robot](docs/MULTI_ROBOT_NAMESPACE_ARCHITECTURE.md) | Namespaces and several robots |
