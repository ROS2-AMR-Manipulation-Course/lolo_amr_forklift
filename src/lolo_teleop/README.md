# lolo_teleop

*Keyboard and PS4 driving through a command mux.*

[← Main README](../../README.md) · [Teleoperation](../../docs/05_TELEOPERATION.md)

<p align="center">
  <img src="../../docs/images/sensors/rviz_lifted_camera.png" alt="Forklift with raised forks" width="85%">
  <br><em>The forklift that teleop drives and lifts</em>
</p>

## Build

```bash
colcon build --symlink-install --packages-up-to lolo_teleop
source install/setup.bash
```

## Run

The mux sends its output to the motion gate, so start the simulation with the gate:

```bash
# Terminal 1
ros2 launch lolo_gazebo robot_sim.launch.py safety_gate:=true lift_supervisor:=true
# Terminal 2: mux and PS4 nodes (ps4:=false for keyboard only)
ros2 launch lolo_teleop teleop.launch.py
# Terminal 3: keyboard (needs its own terminal)
ros2 run lolo_teleop keyboard_teleop --ros-args --params-file $(ros2 pkg prefix lolo_teleop)/share/lolo_teleop/config/teleop.yaml
```

With `lolo_bringup`, only terminal 3 is needed.

| Key | Action |
|---|---|
| `e` | Claim control |
| `w` / `s` | Forward / reverse (hold) |
| `a` / `d` | Steer left / right (hold) |
| `+` / `-` | Speed step |
| Up / Down | Forks up / down (hold) |
| `space` | Stop |
| `q` | Release and quit |

PS4: **Options** arms, hold **R2** to move. Button mapping is in `config/ps4_mapping.yaml`. The PS4 path is not fully validated.

| Interface | Content |
|---|---|
| `lolo_teleop/nav/cmd_vel` | Input for navigation and docking |
| `lolo_teleop/state` | Current owner of the robot |
| `lolo_teleop/resume_nav` | Give control back to navigation after manual driving |

Not a safety function.
