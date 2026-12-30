# lolo_gazebo

*Warehouse worlds, models and robot spawning in Gazebo Harmonic.*

[← Main README](../../README.md) · [Gazebo](../../docs/03_GAZEBO.md) · [Warehouse v2](../../docs/13_WAREHOUSE_V2.md)

<p align="center">
  <img src="../../docs/images/warehouse_v2_world_w1.png" alt="Warehouse v2 from above" width="85%">
  <br><em>Warehouse v2: racks, one-way lanes, pick and drop zones</em>
</p>

<p align="center">
  <img src="../../docs/images/gazebo/robot_lidar_nav.png" alt="LiDAR rays in Gazebo" width="85%">
  <br><em>Simulated navigation LiDAR</em>
</p>

## Build

```bash
colcon build --symlink-install --packages-up-to lolo_gazebo
source install/setup.bash
```

## Run

Robot, world and controllers:

```bash
ros2 launch lolo_gazebo robot_sim.launch.py sensors:=light rviz:=true
```

| Argument | Default | Meaning |
|---|---|---|
| `world` | `lolo_warehouse_dev.sdf` | `lolo_warehouse.sdf`, `lolo_warehouse_v2.sdf` or an absolute path |
| `x`, `y`, `yaw` | `-9.75`, `-6.75`, `0` | Spawn pose (suits the dev world) |
| `sensors` | `off` | `off`, `light` (LiDARs, IMU, bumper), `vision`, `full` (adds depth) |
| `ekf` | `false` | Odometry from the EKF |
| `safety_gate` | `false` | Drive commands pass through `lolo_safety` |
| `lift_supervisor` | `false` | Start the lift supervisor |
| `gui`, `run` | `true` | Gazebo window; start unpaused |

Other launch files: `gazebo.launch.py` (world only), `multi_robot_sim.launch.py` (several robots), `spawn_robot.launch.py` (add one namespaced robot).

## Sensor topics

| Topic | Type |
|---|---|
| `/scan`, `/scan_front_left`, `/scan_front_right` | `LaserScan` |
| `/imu/data` | `Imu` |
| `/camera_fork/color/image_raw` | `Image` |
| `/camera_fork/depth/points` | `PointCloud2` (`full`) |

Sensor topics are best effort. In scans, `-inf` means closer than the minimum range, not free space.

## Regenerate worlds

```bash
python3 src/lolo_gazebo/tools/generate_warehouse.py      # dev, full and test worlds
python3 src/lolo_gazebo/tools/generate_warehouse_v2.py   # warehouse v2
```

All sizes, masses and sensor values are simulation estimates. Third-party models keep their own `LICENSE` and `ATTRIBUTION.md`.
