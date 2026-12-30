# lolo_controller

Motion and mechanism control for LOLO: drive, steering and fork lift.
Step 06B contains the **Gazebo simulation** configuration. Step 07 Phase 1 split it
into a common file and overlays, and added a **MOCK** hardware launch.

| File | Content |
|---|---|
| `config/controllers.yaml` | Common: controller types, joints, kinematics, ESTIMATED limits. Loaded first |
| `config/controllers_sim.yaml` | Gazebo overlay: simulation time, `gz_ros2_control` plugin settings |
| `config/controllers_mock.yaml` | Mock overlay: system time |
| `launch/mock.launch.py` | MOCK: `ros2_control_node` with `mock_components/GenericSystem`, no Gazebo |
| `test/mock_controller_check.py` | 11 checks for the mock launch (start-up, drive, timeout, lift) |

## Lift supervisor (Step 07 Phase 2)

`scripts/lift_supervisor.py`, config `config/lift_supervisor.yaml` (all values ESTIMATED).
It gives **one** lift command and always sends the same position to both stages through
`fork_controller`.

| Interface | Content |
|---|---|
| Action `/lift_supervisor/set_height` | `control_msgs/action/SingleJointPosition`; `position` = height of **each stage**, 0 to 1.0 m. Fork tine top = 0.045 m + 2 x position. Optional `max_velocity` can only slow the move |
| Action `/lift_supervisor/set_fork_height` | `lolo_interfaces/action/SetLiftHeight`; `fork_height` = tine top above the floor, 0.045 to 2.045 m (conversion PROVISIONAL). Same rules as above |
| Topic `/lift_supervisor/state` (latched) | `IDLE`, `MOVING`, or `FAULT: reason` |
| Topic `/lift_supervisor/status` (latched, 5 Hz) | `lolo_interfaces/msg/LiftStatus`: state, reason, fork height, stage positions and difference |
| Service `/lift_supervisor/clear_fault` | `std_srvs/Trigger`; only when in FAULT. The forks are not moved |

Rules: goals outside 0 to 1.0 m, NaN, or while moving or in FAULT are rejected. The goal
time is 1.875 x distance / 0.04 m/s (peak speed), at least 2 s (1.0 m takes about 47 s).
If the stages differ by more than 0.02 m, or the joint states stop, or `fork_controller`
aborts, the supervisor cancels, **holds** and reports FAULT. It does not lower the forks.
When the stages already differ, only lowering is accepted. `fork_controller` can still be
commanded directly. This is **not** an overload protection and not a safety function.

```bash
ros2 launch lolo_gazebo robot_sim.launch.py lift_supervisor:=true     # Gazebo
ros2 launch lolo_controller lift_supervisor.launch.py use_sim_time:=false   # with mock
ros2 action send_goal /lift_supervisor/set_height control_msgs/action/SingleJointPosition "{position: 0.2}"
```

`test/lift_supervisor_check.py` (mock; `--gz` with Gazebo) checks it. For the mock run, start
the supervisor with `-p joint_states_topic:=/test_joint_states -p use_sim_time:=false`; the test
relays the joint states and can fake a stalled carriage.

## Timeout, start-up, shutdown, emergency stop (Step 07 Phase 3)

Contract and measured values: `docs/04_ROS2_CONTROL.md`. **Not a safety function.**

| Item | Content |
|---|---|
| `scripts/safe_stop.py` (`launch/safe_stop.launch.py`) | Zero drive command until the wheel stops, refuse while the lift is `MOVING` (`--force` overrides), then deactivate the controllers. `--stop-only` stops without deactivating. Use `--sim` with Gazebo |
| Known issue | In **Gazebo**, re-activating `tricycle_controller` crashes the simulation. Restart the simulation instead. Works with mock |
| Emergency stop | Read-only `safety/estop_active`, **mock only**. The lift supervisor reads it with `estop_enabled:=true` and never writes it. Unknown or stale counts as active. The drive is **not** covered yet (needs `lolo_safety`) |
| `safety_state_enabled:=true` (supervisor) | Reads `lolo_interfaces/SafetyState` from `lolo_safety` (preferred). Not allowed means goals refused and a running goal cancelled; clear the fault after the gate reset |
| `mock.launch.py estop_test:=true` | TEST ONLY: also starts a controller that can set the MOCK stop value |
| `test/startup_check.py [--sim]`, `test/safe_stop_check.py [--sim]`, `test/lift_supervisor_check.py --estop` | Tests (mock; Gazebo where noted) |

**MOCK is not a simulation and not real hardware.** States follow commands exactly. It
tests controller configuration and start-up only. There is no real hardware plugin
(hardware unknown). Run the mock test:

```bash
ros2 launch lolo_controller mock.launch.py          # terminal 1
python3 src/lolo_controller/test/mock_controller_check.py   # terminal 2 (about 1 minute)
```

Use an unused `ROS_DOMAIN_ID` for the test.

| Controller | Type | Command |
|---|---|---|
| `joint_state_broadcaster` | JointStateBroadcaster | – |
| `tricycle_controller` | TricycleController | `/tricycle_controller/cmd_vel` (`geometry_msgs/TwistStamped`, simulation time) |
| `fork_controller` | JointTrajectoryController | action `/fork_controller/follow_joint_trajectory`, joints `mast_lift_joint` and `fork_carriage_joint` |

Fork tine top above the floor = 0.045 m + `mast_lift_joint` + `fork_carriage_joint`.

**Every lift goal must name both joints with the same positions** (the real stages are
chain-linked; the controller does not enforce equal values). Example, forks 0.4 m higher:

```bash
ros2 action send_goal /fork_controller/follow_joint_trajectory control_msgs/action/FollowJointTrajectory \
  "{trajectory: {joint_names: [mast_lift_joint, fork_carriage_joint], points: [{positions: [0.2, 0.2], velocities: [0.0, 0.0], time_from_start: {sec: 8}}]}}"
```

The trajectory controller does not limit speed by itself: give each goal enough
time. For a move of `d` metres use at least `max(1.7 d / 0.05, sqrt(6 d / 0.1))` s.

**Overload:** if a stage cannot follow, the goal is aborted. Nothing lowers the forks
automatically: send a new goal to lower them. The check runs only while a goal is active.
This is not an overload protection.

Limits are estimates for simulation. There is no safety function here.
Design and results: `docs/03_GAZEBO.md` in the workspace.
