# lolo_navigation

*Nav2 for the tricycle-drive forklift, with an optional lane graph.*

[← Main README](../../README.md) · [Navigation](../../docs/08_NAVIGATION.md)

| Costmaps and plan | Route graph |
|---|---|
| ![Costmaps and plan](../../docs/images/readme/navigation_rviz.jpg) | ![Route graph](../../docs/images/readme/task_route.jpg) |

## Build

```bash
colcon build --symlink-install --packages-up-to lolo_navigation
source install/setup.bash
```

## Run

The simplest way is [`lolo_bringup`](../lolo_bringup/README.md). To start navigation yourself:

```bash
# Terminal 1
ros2 launch lolo_gazebo robot_sim.launch.py sensors:=light ekf:=true safety_gate:=true
# Terminal 2
ros2 launch lolo_teleop teleop.launch.py ps4:=false
# Terminal 3
ros2 launch lolo_navigation navigation_bringup.launch.py
```

| Argument | Default | Meaning |
|---|---|---|
| `controller_type` | `rpp` | `rpp` (Regulated Pure Pursuit), `mppi`, `vp` (Vector Pursuit, separate plugin needed) |
| `map` | `warehouse_dev_sim.yaml` | File, or name in `lolo_slam/maps` |
| `use_route_server` | `false` | Follow `config/route/warehouse_v2.geojson` (v2 map only) |
| `allow_reversing` | `auto` | Reversing only without the route server. There is no rear obstacle sensing |
| `rviz` | `true` | Start RViz |

Demo videos: [RPP](../../docs/videos/edited/lolo_navigation_with_rpp.mp4) · [MPPI](../../docs/videos/edited/lolo_navigation_with_mppi.mp4) · [DWB](../../docs/videos/edited/lolo_navigation_with_dwb.mp4) (recorded earlier; DWB is no longer a selectable controller).

All values are provisional and tested in simulation only.
