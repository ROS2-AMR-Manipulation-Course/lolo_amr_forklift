# lolo_gazebo

Gazebo Harmonic simulation for the LOLO AMR Forklift (ROS 2 Jazzy).
Status and test results: `docs/03_GAZEBO.md` (workspace root).

**World only. The robot cannot be spawned yet**: the description has
no inertial data. No drivetrain, ros2_control or sensor simulation.

## Terminal setup

Gazebo Transport is separated by `GZ_PARTITION`, ROS by `ROS_DOMAIN_ID`. The
launch file sets the partition (`lolo` unless `GZ_PARTITION` is already set).
It does not change the ROS domain. If other ROS projects share your domain, use
an unused one in every LOLO terminal, because two `/clock` publishers break
simulation time:

```bash
export ROS_DOMAIN_ID=41                      # example; check it is unused
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export GZ_PARTITION=lolo
ros2 node list                               # should be empty before launching
```

If your shell sources another workspace, build from a terminal that does not.

## Build and run (from the workspace root)

```bash
source /opt/ros/jazzy/setup.bash
colcon build --packages-select lolo_gazebo --symlink-install
source install/setup.bash
ros2 launch lolo_gazebo simulation.launch.py
```

| Argument | Default | Meaning |
|---|---|---|
| `gui` | `true` | `false`: server only |
| `run` | `true` | `false`: start paused |
| `world` | `lolo_warehouse_dev.sdf` | `lolo_warehouse.sdf` for the demo world, or an absolute path |
| `verbosity` | `2` | Gazebo log level |
| `gz_partition` | `GZ_PARTITION` or `lolo` | Gazebo Transport partition |
| `rviz` | `false` | `simulation.launch.py` only; shows just a grid for now |

## Checks

```bash
ros2 topic echo /clock --once
gz model --list                  # needs the same GZ_PARTITION
gz topic -e -t /stats -n 1       # real-time factor
```

## Worlds

| World | Content |
|---|---|
| `lolo_warehouse_dev.sdf` (default) | Walls, rack rows B and C, a few pallets, test obstacles. No third-party meshes |
| `lolo_warehouse.sdf` | Full 24 x 18 m warehouse: three rack rows, packing, docks, decoration |

```bash
ros2 launch lolo_gazebo simulation.launch.py world:=lolo_warehouse.sdf
```

Layout, locations and pallet size: `docs/03_GAZEBO.md`.
All sizes are simulation choices; the pallet size is a placeholder. Everything
is static, so pallets cannot be lifted yet.

## Editing

Our models and both worlds are generated. Change values (for example rack beam
heights) in `tools/generate_warehouse.py`, then run it and rebuild:

```bash
python3 src/lolo_gazebo/tools/generate_warehouse.py
```

## Third-party models

`CMakeLists.txt` installs only the models the worlds use. `Packing_Station`,
`Pallet_Jack`, `55gal_Drum`, `Cable_Spool`, `Ladder` and `Hand_Cart` come from
the Gazebo Jetty demo; keep their `LICENSE` and `ATTRIBUTION.md`. See
`docs/03_GAZEBO.md`.

## Robot simulation (Step 06B)

```bash
ros2 launch lolo_gazebo robot_sim.launch.py            # robot at the home pose, with controllers
```

Drive: `/tricycle_controller/cmd_vel` (`geometry_msgs/TwistStamped`, simulation time).
Lift: action `/fork_controller/follow_joint_trajectory` (both lift joints, see below).
Mass, friction and limits are **estimates**.

**Lift:** every goal must name `mast_lift_joint` and `fork_carriage_joint` with the same
positions. A load the lift cannot carry aborts the goal; send a new goal to lower the forks.
Test results and limits: `docs/03_GAZEBO.md` (workspace root).

## Sensor simulation (Step 06C)

All sensor values are **simulation choices**, not real sensor specifications.

```bash
ros2 launch lolo_gazebo robot_sim.launch.py sensors:=light rviz:=true   # LiDARs, IMU, bumper
ros2 launch lolo_gazebo robot_sim.launch.py sensors:=full  rviz:=true   # plus RGB-D camera
```

`sensors:=off` is the default. A sensor is rendered only while something subscribes to its topic.

With sensors on, the Gazebo window opens a few seconds late, after the sensors exist.
Without this, **Visualize lidar** (⋮ menu, then refresh and choose a `/lolo/lidar_...` topic)
can draw the rays at the world origin. If you open a window yourself with `gz sim -g`,
open it after the sensors exist. With `run:=false` the late start is not used.

Closing: the ✕ button asks **"Do you really want to exit?"**; click **OK** and the whole
simulation stops. Ctrl+C in the launch terminal also stops everything.

| Topic | Type | Profiles |
|---|---|---|
| `/scan` (top LiDAR), `/scan_front_left`, `/scan_front_right` | `LaserScan` | light, full |
| `/imu/data` | `Imu` | light, full |
| `/safety/bumper_contact` (only during contact; **not a safety function**) | `ros_gz_interfaces/Contacts` | light, full |
| `/camera_fork/color/image_raw`, `/camera_fork/depth/image_raw`, both `camera_info` | `Image`, `CameraInfo` | full |
| `/camera_fork/depth/points` | `PointCloud2` | full |

Sensor topics are **best effort**. Check them with:

```bash
ros2 topic hz /scan
ros2 topic echo /imu/data --once
ros2 run rqt_image_view rqt_image_view        # camera images
```

Do not use `/camera_fork/depth/points_raw`: its frame ID is wrong (the relay fixes it).
In scans and depth, `-inf` means **closer than the minimum range**, not free space.
The IMU does not show forward acceleration. Values are in
`lolo_description/config/sim_sensors.yaml`. In RViz the simulation model looks darker
than the real colours, because it uses the Gazebo colour meshes.

Tests (needs a running simulation; they move the robot):
`python3 src/lolo_gazebo/tools/validate_sensors.py <world_name> <profile> <tests>`.
Results and limits: `docs/02_SENSORS.md`.

`lift_supervisor:=true` also starts the lift supervisor of `lolo_controller` (default `false`).

`safety_gate:=true` (default `false`) starts the motion gate of `lolo_safety` with a **SIMULATED** stop
source (`/lolo_safety/sim_estop/set`, `std_srvs/SetBool`, true = active) and remaps the drive controller
so that it listens only to the gate (`/lolo_safety/cmd_vel_in`). Not a real emergency stop. The lift
supervisor then reads the gate's `SafetyState`.
