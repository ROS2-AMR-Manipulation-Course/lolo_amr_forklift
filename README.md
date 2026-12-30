# LOLO AMR Forklift

*A ROS 2 Jazzy / Gazebo Harmonic stack for an autonomous warehouse forklift: simulation, teleoperation, SLAM, localization, Nav2 navigation, pallet docking and missions.*

**[Requirements](#requirements) | [Packages](#packages) | [Build](#build) | [Quick start](#quick-start) | [Workflow](#workflow) | [Troubleshooting](#troubleshooting)**

![ROS 2](https://img.shields.io/badge/ROS%202-Jazzy-blue)
![Gazebo](https://img.shields.io/badge/Gazebo-Harmonic-orange)
![Nav2](https://img.shields.io/badge/Nav2-RPP%20%7C%20MPPI%20%7C%20VP-green)
![License](https://img.shields.io/badge/License-Apache%202.0-blue)

<p align="center">
  <img src="docs/images/readme/lift_rack.jpg" alt="LOLO forklift lifting a pallet" width="85%">
  <br><em>LOLO lifting a pallet at a rack</em>
</p>

---

**LOLO is a tricycle-drive forklift with a two-stage mast, three 2D LiDARs, a fork camera and an IMU. This repository simulates it in a warehouse, maps with `slam_toolbox`, localizes with an EKF and AMCL, navigates with Nav2, and picks and drops pallets using ArUco markers.**

> **Simulation only.** Nothing has run on hardware, all values are provisional, and nothing here is a certified safety function.

## The robot

| Fork end | Drive end | Fork end, other side |
|---|---|---|
| ![LOLO seen from the fork end](docs/images/readme/render_L5.png) | ![LOLO seen from the drive end](docs/images/readme/render_L7.png) | ![LOLO seen from the fork end, other side](docs/images/readme/render_L8.png) |

*3D renders of the forklift.*

## It does things

| Mapping | Navigation |
|---|---|
| ![Mapping](docs/images/readme/slam_mapping.jpg) | ![Navigation](docs/images/readme/navigation_rviz.jpg) |
| **SLAM Toolbox** | **Nav2 planning and obstacle avoidance** |

| Pallet pick | Rack handling |
|---|---|
| ![Pallet pick](docs/images/readme/docking_pick_floor.jpg) | ![Rack pick](docs/images/readme/docking_pick_rack.jpg) |
| **ArUco-guided docking** | **Picking from a rack level** |

| Missions | Warehouse world |
|---|---|
| ![Mission](docs/images/readme/task_route.jpg) | ![Warehouse](docs/images/warehouse_v2_world_w1.png) |
| **Route graph navigation in a mission** | **Racks, lanes, pick and drop zones** |

## Demo videos

Recorded in simulation, cut and sped up. Click a picture to open the video.

| | |
|---|---|
| [![Mission with route navigation](docs/images/readme/task_carry.jpg)](docs/videos/edited/lolo_taskmanager_Route_Navigation_rpp.mp4)<br>**▶ Mission with route navigation** | [![Mapping](docs/images/readme/slam_map.jpg)](docs/videos/edited/mapping-warehouseV2.mp4)<br>**▶ Mapping** |
| [![Navigation: RPP](docs/images/readme/navigation_gazebo.jpg)](docs/videos/edited/lolo_navigation_with_rpp.mp4)<br>**▶ Navigation: RPP** | [![Navigation: MPPI](docs/images/readme/navigation_rviz.jpg)](docs/videos/edited/lolo_navigation_with_mppi.mp4)<br>**▶ Navigation: MPPI** |
| [![Pick from the floor](docs/images/readme/docking_pick_floor.jpg)](docs/videos/edited/lolo_PickPallet_docking_with_RPP.mp4)<br>**▶ Pick from the floor** | [![Drop on the floor](docs/images/readme/docking_drop_floor.jpg)](docs/videos/edited/lolo_DropPallet_docking_RPP.mp4)<br>**▶ Drop on the floor** |
| [![Pick from a rack](docs/images/readme/docking_pick_rack.jpg)](docs/videos/edited/lolo_PickPalletRack_docking_with_MPPI.mp4)<br>**▶ Pick from a rack** | [![Drop in a rack](docs/images/readme/lift_rack.jpg)](docs/videos/edited/lolo_DropPalletRack_docking_MPPI.mp4)<br>**▶ Drop in a rack** |

Also: [navigation with DWB](docs/videos/edited/lolo_navigation_with_dwb.mp4), an earlier comparison run.

## Requirements

- Ubuntu 24.04
- ROS 2 Jazzy ([install](https://docs.ros.org/en/jazzy/Installation.html))
- Gazebo Harmonic ([install](https://gazebosim.org/docs/harmonic/install/))
- A PS4 controller (optional)

```bash
sudo apt update
sudo apt install -y git git-lfs python3-colcon-common-extensions python3-rosdep
```

## Packages

| Package | Purpose | README |
|---|---|---|
| `lolo_bringup` | System launch files | [README](src/lolo_bringup/README.md) |
| `lolo_controller` | Drive, steering and fork lift control | [README](src/lolo_controller/README.md) |
| `lolo_description` | URDF/Xacro model, meshes, TF | [README](src/lolo_description/README.md) |
| `lolo_docking` | Pallet pick, drop and charger docking | [README](src/lolo_docking/README.md) |
| `lolo_gazebo` | Worlds, models, spawning | [README](src/lolo_gazebo/README.md) |
| `lolo_interfaces` | Messages, services, actions | [README](src/lolo_interfaces/README.md) |
| `lolo_localization` | EKF and AMCL | [README](src/lolo_localization/README.md) |
| `lolo_navigation` | Nav2 and route graph | [README](src/lolo_navigation/README.md) |
| `lolo_perception` | ArUco marker detection | [README](src/lolo_perception/README.md) |
| `lolo_safety` | Software motion gate | [README](src/lolo_safety/README.md) |
| `lolo_slam` | Mapping and saved maps | [README](src/lolo_slam/README.md) |
| `lolo_task_manager` | Mission queue | [README](src/lolo_task_manager/README.md) |
| `lolo_teleop` | Keyboard and PS4 driving | [README](src/lolo_teleop/README.md) |

## Build

```bash
git lfs install
git clone https://github.com/ROS2-AMR-Manipulation-Course/lolo_amr_forklift.git
cd lolo_amr_forklift

source /opt/ros/jazzy/setup.bash
sudo rosdep init      # only once per computer
rosdep update
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install
source install/setup.bash
```

## Quick start

```bash
ros2 launch lolo_bringup bringup.launch.py
```

This starts the warehouse, robot, localization, Nav2, docking and RViz. Set a goal with **Nav2 Goal** in RViz.

## Workflow

| Step | Command | Guide |
|---|---|---|
| 1. Simulate | `ros2 launch lolo_gazebo robot_sim.launch.py sensors:=light` | [gazebo](src/lolo_gazebo/README.md) |
| 2. Teleoperate | `ros2 launch lolo_teleop teleop.launch.py` | [teleop](src/lolo_teleop/README.md) |
| 3. Map | `ros2 launch lolo_bringup bringup.launch.py mode:=mapping` | [slam](src/lolo_slam/README.md) |
| 4. Navigate | `ros2 launch lolo_bringup bringup.launch.py controller_type:=mppi` | [navigation](src/lolo_navigation/README.md) |
| 5. Pick and drop | `ros2 action send_goal /dock_pallet ...` | [docking](src/lolo_docking/README.md) |
| 6. Missions | `ros2 service call /task_manager/submit_mission ...` | [task manager](src/lolo_task_manager/README.md) |
| 7. Multiple robots | `ros2 launch lolo_bringup multi_robot_bringup.launch.py` | [bringup](src/lolo_bringup/README.md) |

## TF tree

```text
map -> odom -> base_footprint -> base_link -> wheels, mast, forks, sensors
```

| Transform | Publisher |
|---|---|
| `map -> odom` | AMCL, or `slam_toolbox` when mapping |
| `odom -> base_footprint` | EKF (`ekf:=true`) or the drive controller (one source only) |
| `base_footprint -> ...` | `robot_state_publisher` |

With several robots, frames and topics are prefixed with the robot name.

## Key topics

| Topic | Type |
|---|---|
| `/tricycle_controller/cmd_vel` | `geometry_msgs/TwistStamped` |
| `/odom` | `nav_msgs/Odometry` |
| `/scan`, `/scan_front_left`, `/scan_front_right` | `sensor_msgs/LaserScan` |
| `/imu/data` | `sensor_msgs/Imu` |
| `/camera_fork/color/image_raw` | `sensor_msgs/Image` |
| `/map` | `nav_msgs/OccupancyGrid` |

## Repository layout

```text
lolo_amr_forklift/
├── README.md
├── lolo_env.sh          # optional terminal setup
├── docs/                # guides, images, videos
└── src/
    ├── lolo_bringup/
    ├── lolo_controller/
    ├── lolo_description/
    ├── lolo_docking/
    ├── lolo_gazebo/
    ├── lolo_interfaces/
    ├── lolo_localization/
    ├── lolo_navigation/
    ├── lolo_perception/
    ├── lolo_safety/
    ├── lolo_slam/
    ├── lolo_task_manager/
    └── lolo_teleop/
```

## Status and roadmap

Implemented in simulation: robot model, warehouse worlds, teleoperation, lift control, SLAM, EKF and AMCL, Nav2, ArUco docking, task management.

Partly verified: multi-robot (driving works; navigation, docking and missions are not fully verified).

Not yet done:

- [ ] Hardware drivers and a real hardware plugin
- [ ] Measurements and calibration on the real forklift
- [ ] Payload and tipping stability analysis (no load capacity is claimed)
- [ ] Web application bridge and diagnostics

## Troubleshooting

| Problem | Fix |
|---|---|
| Package not found | `source install/setup.bash` in every new terminal |
| Robot mesh missing or tiny files | Run `git lfs install`, then `git lfs pull` |
| Robot does not move | The teleop mux must run; after manual driving call `lolo_teleop/resume_nav`; reset the motion gate after a stop |
| `Failed to find a free participant index` | Source `lolo_env.sh` (raises the Cyclone DDS limit). It expects the repository in `~/work_ros2/lolo_amr_forklift` |
| Strange time jumps | Another simulation shares your `ROS_DOMAIN_ID`; use an unused one |
| Simulation crashes after switching controllers | Restart it instead of re-activating `tricycle_controller` |

## Documentation

- [Project overview](docs/PROJECT_OVERVIEW.md) and [system architecture](docs/SYSTEM_ARCHITECTURE.md) (original design proposal)
- [Robot description](docs/01_ROBOT_DESCRIPTION.md), [sensors](docs/02_SENSORS.md), [Gazebo](docs/03_GAZEBO.md), [ROS 2 control](docs/04_ROS2_CONTROL.md), [teleoperation](docs/05_TELEOPERATION.md)
- [Localization](docs/06_LOCALIZATION.md), [SLAM](docs/07_SLAM.md), [navigation](docs/08_NAVIGATION.md), [perception](docs/09_PERCEPTION.md), [docking](docs/10_DOCKING.md)
- [Bringup](docs/11_BRINGUP.md), [task manager](docs/12_TASK_MANAGER.md), [warehouse](docs/13_WAREHOUSE_V2.md), [multi-robot](docs/MULTI_ROBOT_NAMESPACE_ARCHITECTURE.md)

## License

[Apache-2.0](LICENSE). Third-party Gazebo models in `src/lolo_gazebo/models/` keep their own licenses.
