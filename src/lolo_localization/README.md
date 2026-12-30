# lolo_localization

*EKF odometry and AMCL localization in a saved map.*

[← Main README](../../README.md) · [Localization](../../docs/06_LOCALIZATION.md)

<p align="center">
  <img src="../../docs/images/readme/navigation_rviz.jpg" alt="Robot localized in the map" width="85%">
  <br><em>Robot localized in the warehouse map</em>
</p>

## Build

```bash
colcon build --symlink-install --packages-up-to lolo_localization
source install/setup.bash
```

## Run

```bash
# Terminal 1
ros2 launch lolo_gazebo robot_sim.launch.py sensors:=light ekf:=true
# Terminal 2
ros2 launch lolo_localization localization.launch.py
```

Set the start pose with `initial_x`, `initial_y`, `initial_yaw` (map frame) or **2D Pose Estimate** in RViz. Use `map:=<file.yaml>` for another map.

| Launch file | Publishes |
|---|---|
| `ekf.launch.py` | `/odom` and `odom -> base_footprint` (wheel odometry and IMU). Started by `ekf:=true` |
| `localization.launch.py` | `map -> odom` (AMCL with `map_server`) |

Tested in headless Gazebo only. Turns, pivots and IMU dropout are not tested.
