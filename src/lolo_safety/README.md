# lolo_safety

*Software motion gate between drive commands and the controller.*

[← Main README](../../README.md) · [ROS 2 control](../../docs/04_ROS2_CONTROL.md)

<p align="center">
  <img src="../../docs/images/gazebo/robot_lidar_left_right.png" alt="Simulated forklift" width="85%">
  <br><em>The simulated forklift behind the gate</em>
</p>

**Not a certified safety function.** It does not replace a hardware emergency stop, brake or rated safety devices.

## Build

```bash
colcon build --symlink-install --packages-up-to lolo_safety
source install/setup.bash
```

## Run

```bash
ros2 launch lolo_gazebo robot_sim.launch.py safety_gate:=true
```

```text
command -> /lolo_safety/cmd_vel_in -> motion_gate -> drive controller
```

Trigger the **simulated** stop, release it, then reset:

```bash
ros2 service call /lolo_safety/sim_estop/set std_srvs/srv/SetBool "{data: true}"
ros2 service call /lolo_safety/sim_estop/set std_srvs/srv/SetBool "{data: false}"
ros2 service call /lolo_safety/reset std_srvs/srv/Trigger
```

The gate sends zero when the stop state is unknown or old, when a stop is active, until it is reset, or when the input is older than 0.5 s. Its state is on `/lolo_safety/state`. There is no hardware stop source. Without the launch remap the drive controller can be commanded directly, bypassing the gate.
