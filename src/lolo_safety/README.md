# lolo_safety

Application-level motion safety for LOLO (Step 07 Phase 4). **Not a certified safety function.**
It does not replace the hardware emergency stop, brake or rated safety devices, and it does not
depend on the web application or any network service. Design: `docs/04_ROS2_CONTROL.md`.

## motion_gate

```
your node -> /lolo_safety/cmd_vel_in (TwistStamped) -> motion_gate -> /tricycle_controller/cmd_vel
```

| Rule | Behaviour |
|---|---|
| Not allowed (sends zero) | Stop state unknown or older than 1 s (counts as ACTIVE), stop active, reset required, or input older than 0.5 s |
| After a stop | Stays blocked after release until a deliberate `ros2 service call /lolo_safety/reset std_srvs/srv/Trigger`. Refused while the stop is active or the state is not valid |
| Never | The gate only reads the signal. It never writes or clears it |
| Output | `/lolo_safety/state` (`lolo_interfaces/msg/SafetyState`, latched) |

Sources: `mock` (gpio `safety/estop_active` of the mock hardware) and `sim` (the **SIMULATED**
`sim_estop` node, test only). `hardware` does not exist: the real signal, wiring and reset rules
are UNKNOWN. Without the optional remap (see `lolo_gazebo` `safety_gate:=true`) the drive
controller can still be commanded directly, so the gate can be bypassed.

```bash
ros2 launch lolo_safety motion_gate.launch.py estop_source:=mock                  # with mock hardware
ros2 launch lolo_safety motion_gate.launch.py estop_source:=sim sim_estop:=true use_sim_time:=true
```

`test/motion_gate_check.py [--sim]` checks it (mock: `mock.launch.py estop_test:=true`).
