# lolo_description

*URDF/Xacro model, meshes and TF of the forklift.*

[← Main README](../../README.md) · [Robot description](../../docs/01_ROBOT_DESCRIPTION.md) · [Sensors](../../docs/02_SENSORS.md)

| Sensor markers in RViz | Sensor frames in RViz |
|---|---|
| ![Sensor markers in RViz](../../docs/images/sensors/rviz_sensor_markers.png) | ![Sensor frames in RViz](../../docs/images/sensors/rviz_sensor_frames.png) |

## Build

```bash
colcon build --symlink-install --packages-up-to lolo_description
source install/setup.bash
```

## Run

View the model in RViz, with sliders for the joints (no simulation):

```bash
ros2 launch lolo_description display.launch.py
```

| Argument | Default | Meaning |
|---|---|---|
| `gui` | `true` | Joint slider window |
| `rviz` | `true` | Start RViz |
| `show_sensor_markers` | `false` | Coloured markers at the sensor frames |
| `chassis_alpha` | `1.0` | Below 1 makes the chassis see-through |
| `independent_lift_stages` | `true` | `false` links both lift stages |
| `steering_preview_range` | `3.1416` | Slider range in rad. A viewing range, not a robot limit |
| `lift_preview_travel` | `1.0` | Slider range per lift stage in m. A viewing range, not a robot limit |

## Main frames

| Frame | Content |
|---|---|
| `base_footprint`, `base_link` | Robot base |
| `mast_lift_joint`, `fork_carriage_joint` | Two lift stages; fork rise is their sum |
| `lidar_nav_frame` | Top navigation LiDAR |
| `lidar_front_left_frame`, `lidar_front_right_frame` | Corner LiDARs |
| `camera_fork_optical_frame` | Fork camera |
| `imu_link` | Virtual IMU |

## Layout

| Path | Content |
|---|---|
| `urdf/lolo.urdf.xacro` | Top-level model |
| `urdf/properties.xacro` | Dimensions with source tags |
| `config/` | Estimated inertia, limits and sensor values |
| `meshes/visual/`, `meshes/visual_gazebo/` | Coloured meshes for RViz and Gazebo (Git LFS) |
| `tools/make_visual_meshes.py` | Regenerates the coloured meshes. Needs the CAD STL files, which are not all in this repository |

Sensor types, positions and many dimensions are **provisional** and have not been measured on hardware.
