# lolo_perception

*ArUco pallet marker detection with the fork camera.*

[← Main README](../../README.md) · [Perception](../../docs/09_PERCEPTION.md)

<p align="center">
  <img src="../../docs/images/readme/perception_aruco.jpg" alt="Detected markers" width="60%">
  <br><em>Markers detected on a pallet</em>
</p>

## Build

```bash
colcon build --symlink-install --packages-up-to lolo_perception
source install/setup.bash
```

## Run

```bash
# Terminal 1
ros2 launch lolo_gazebo robot_sim.launch.py world:=lolo_warehouse_v2.sdf x:=0 y:=0 sensors:=vision
# Terminal 2
ros2 launch lolo_perception aruco.launch.py target_marker_id:=0
# Terminal 3
ros2 run rqt_image_view rqt_image_view /aruco/image_raw
```

Markers must be in view of the camera.

| Topic | Content |
|---|---|
| `/aruco/markers` | Detected ids and poses |
| `/aruco/image_raw` | Camera image with detections |
| `/aruco_dock_pose` | Dock pose of the target pallet (at least two of its three markers) |

Settings are in `config/aruco.yaml` (`DICT_4X4_100`, 0.06 m markers). Accuracy and range have not been measured.
