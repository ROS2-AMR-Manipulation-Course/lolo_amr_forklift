# lolo_controller

*Drive, steering and fork lift control with ros2_control.*

[← Main README](../../README.md) · [ROS 2 control](../../docs/04_ROS2_CONTROL.md)

<p align="center">
  <img src="../../docs/images/readme/lift_rack.jpg" alt="Forks raised at a rack" width="85%">
  <br><em>Lifting a pallet to a rack level (simulation)</em>
</p>

## Build

```bash
colcon build --symlink-install --packages-up-to lolo_controller
source install/setup.bash
```

## Run

```bash
ros2 launch lolo_gazebo robot_sim.launch.py lift_supervisor:=true
```

Raise the forks (height of the tine top above the floor, 0.045 to 2.045 m):

```bash
ros2 action send_goal /lift_supervisor/set_fork_height lolo_interfaces/action/SetLiftHeight "{fork_height: 0.5}" --feedback
```

Stop safely and deactivate the controllers in simulation:

```bash
ros2 launch lolo_controller safe_stop.launch.py sim:=true
```

Test the controller configuration without Gazebo (mock hardware):

```bash
ros2 launch lolo_controller mock.launch.py
```

## Controllers and interfaces

| Name | Content |
|---|---|
| `tricycle_controller` | Drive and steering: `/tricycle_controller/cmd_vel` (`TwistStamped`) |
| `fork_controller` | Both lift stages (trajectory controller) |
| `joint_state_broadcaster` | Joint states |
| `/lift_supervisor/set_fork_height` | Lift action |
| `/lift_supervisor/status`, `/lift_supervisor/state` | Lift state |
| `/lift_supervisor/clear_fault` | `Trigger`; leaves the forks where they are |

On a fault (stage mismatch, stale joint states, controller abort) the supervisor holds the forks and does not lower them. This is **not** overload protection and not a safety function. Limits are estimates. There is no real hardware plugin. Re-activating `tricycle_controller` in Gazebo crashes the simulation; restart it instead.
