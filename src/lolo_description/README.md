# lolo_description

Robot description and RViz display for the LOLO AMR Forklift.
Design: `docs/01_ROBOT_DESCRIPTION.md` (workspace root).
Sensors: `docs/02_SENSORS.md`.
Status and test results: `docs/01_ROBOT_DESCRIPTION.md`,
`docs/02_SENSORS.md`.

**Visualization only.** No inertial data, ros2_control or Gazebo support.
Many positions are derived from CAD and are provisional. Not for control or hardware.

## Build and display (ROS 2 Jazzy)

From the workspace root:

```bash
source /opt/ros/jazzy/setup.bash
colcon build --packages-select lolo_description --symlink-install
source install/setup.bash
ros2 launch lolo_description display.launch.py
```

## Launch arguments

| Argument | Default | Meaning |
|---|---|---|
| `gui` | `true` | Slider window; `false` publishes all joints at zero |
| `rviz` | `true` | Start RViz |
| `rviz_config` | package file | RViz configuration |
| `independent_lift_stages` | `true` | Separate sliders for both lift stages; `false` links them |
| `wheel_marker` | `true` | White stripes on the drive wheel (adds display-only `drive_wheel_marker_link`, not a part) |
| `chassis_alpha` | `1.0` | Chassis opacity; below 1 (e.g. `0.3`) shows the drive wheel, with a one-colour chassis |
| `show_sensor_markers` | `false` | Coloured markers at the sensor frames (display only) |
| `steering_preview_range` | `3.1416` | +/- rad on the steering slider; `0.0` locks it |
| `lift_preview_travel` | `1.0` | Slider maximum in m for **each** lift stage (forks up to 2.0 m in total); `0.0` locks it |

**The real steering and lift limits are TBD.** These launch defaults are placeholder
viewing ranges, not robot limits. Do not use them for control, simulation or hardware.
The Xacro file on its own still defaults both to zero.

Lift sliders: `mast_lift_joint` raises the inner mast (and the carriage with it);
`fork_carriage_joint` raises the carriage on the inner mast. Fork rise is the sum.
The CAD indicates the two stages are chain-linked, so with independent sliders some
poses may be impossible on the real machine. Use `independent_lift_stages:=false`
to see the linked motion. The Xacro file on its own defaults to linked.

In RViz, enable the **Collision geometry** display to see the collision shapes.

## Sensor frames

**All sensor types and positions are provisional.** The display model has frames only. With
`use_sim:=true sensor_profile:=light|full`, `urdf/gazebo_sensors.xacro` adds simulated sensors
(values: `config/sim_sensors.yaml`; default `off`). See `docs/02_SENSORS.md`.

| Frame | Parent | Assumed device |
|---|---|---|
| `lidar_nav_frame` | `base_link` | Top navigation LiDAR |
| `lidar_front_left_frame`, `lidar_front_right_frame` | `base_link` | Drive-end corner LiDARs |
| `camera_fork_optical_frame` | via `camera_fork_link` on `fork_carriage_link` | Fork-centre 3D camera |
| `safety_bumper_link` (collision only) | `base_link` | Safety contact edge |
| `imu_link` | `base_link` | **Virtual** IMU at the `base_link` origin; no real location is known |

In RViz, enable **Sensor frames** to see axes and names. For markers:

```bash
ros2 launch lolo_description display.launch.py show_sensor_markers:=true
```

Marker colours: green = top LiDAR, blue = corner LiDARs, magenta = camera.

## Colours

`meshes/visual/*.dae` are coloured copies of the CAD STL files (same triangles, metres).
`meshes/visual_gazebo/*.dae` are the same meshes for Gazebo, used with `use_sim:=true`.
Gazebo renders the colour values as linear light, so this set stores converted values
(the orange is also tuned: `GAZEBO_TUNING`).
Colours follow the renders in `docs/images/robot_real/` (workspace root). To change one,
edit `tools/make_visual_meshes.py`, then run it from this folder:

```bash
python3 tools/make_visual_meshes.py
```

Both sets are written together. After changing colours, rebuild the package.
The files are large (about 270 MB per set) and can always be regenerated.

## Files

| Path | Content |
|---|---|
| `urdf/lolo.urdf.xacro` | Top level |
| `urdf/properties.xacro` | Dimensions with source tags |
| `urdf/chassis.xacro` | `base_footprint`, `base_link` |
| `urdf/drivetrain.xacro` | Wheels, steering, castors |
| `urdf/mast_fork.xacro` | Inner mast, carriage, fork frames |
| `urdf/sensors.xacro` | Approved sensor instances and their poses |
| `urdf/sensors/` | One macro file per sensor type; ToF, ultrasonic and fork-tip are not instantiated |
| `urdf/macros.xacro`, `urdf/materials.xacro` | Helpers, display colours |
| `docs/MESH_MANIFEST.md` | Origin of every mesh |

## Hardware variants (Step 07 Phase 1)

`use_sim:=true` also takes `hardware:=gz` (default, Gazebo) or `hardware:=mock`
(`mock_components/GenericSystem`, no Gazebo tags). `hardware:=real` is refused with a
message: the real hardware is unknown and no plugin exists. The joint list is one macro,
`lolo_joint_interfaces` in `urdf/ros2_control.xacro`, the same for every variant.
`controllers_common_file:=` (optional) adds a parameter file before `controllers_file`
in the Gazebo plugin.

The **mock** block also has a read-only `safety/estop_active` gpio (value 0.0 at start) and
`mock_gpio_commands` for tests. It is not a real signal and the Gazebo block has none
(`docs/04_ROS2_CONTROL.md`).
