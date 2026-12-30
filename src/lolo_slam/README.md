# lolo_slam

*Mapping with slam_toolbox, and the saved warehouse maps.*

[← Main README](../../README.md) · [SLAM](../../docs/07_SLAM.md)

| Mapping in progress | Finished map |
|---|---|
| ![Mapping in progress](../../docs/images/readme/slam_mapping.jpg) | ![Finished map](../../docs/images/readme/slam_map.jpg) |

## Build

```bash
colcon build --symlink-install --packages-up-to lolo_slam
source install/setup.bash
```

## Run

```bash
ros2 launch lolo_bringup bringup.launch.py mode:=mapping
```

Drive with the keyboard (see [`lolo_teleop`](../lolo_teleop/README.md)), then save the map:

```bash
ros2 run nav2_map_server map_saver_cli -f src/lolo_slam/maps/my_map
```

To start only SLAM on a running robot with `sensors:=light ekf:=true`:

```bash
ros2 launch lolo_slam slam.launch.py
```

| Map | World |
|---|---|
| `maps/warehouse_v2_sim.yaml` | `lolo_warehouse_v2.sdf` |
| `maps/warehouse_dev_sim.yaml` | `lolo_warehouse_dev.sdf` |
| `maps/warehouse_full_sim.yaml` | `lolo_warehouse.sdf` |

Never run SLAM and AMCL together: both publish `map -> odom`.
