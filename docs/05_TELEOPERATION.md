# Step 08: Teleoperation (Keyboard and PS4)

| Item | Value |
|---|---|
| Date | 2026-12-03 |
| Status | **Approved and implemented. Not validated:** the keyboard and most PS4 tests are NOT RUN (section 9) |
| Packages | `lolo_teleop` (new), `lolo_interfaces` (`TeleopCommand.msg` added). Dynamic pallets: `lolo_gazebo/tools/generate_warehouse.py` |
| Consolidates | The six earlier Step 08 files (architecture, command mapping, keyboard guide, PS4 guide, validation report, implementation report). They are superseded by this file |
| Related | [Step 07 ROS 2 control](04_ROS2_CONTROL.md), [Step 06 warehouse](03_GAZEBO.md), [Step 09 localization](06_LOCALIZATION.md), [System architecture](SYSTEM_ARCHITECTURE.md) |

**Not a safety function.** A software stop, deadman or timeout does not replace a hardware emergency stop. All speeds, limits and timeouts are PROVISIONAL simulation values. Tags: [V] read from a cited file or observed by you · [D] derived · [R] proposed · [E] estimated · TBD unknown.

## 1. Overview and objectives

Manual control of the LOLO simulation by keyboard and by a PS4 controller: tricycle drive, steering, fork lift and lower, one control source at a time, safe behaviour on stale input, and no bypass of `lolo_controller`.

**Prerequisites inspected 2026-12-03:** the workspace is `~/work_ros2/lolo_amr_forklift` (the brief's `lolo_arm_forklift` does not exist); `lolo_teleop` did not exist and was created; Step 07 phases 1 to 4 are implemented [V, [Step 07](04_ROS2_CONTROL.md)]; the Gazebo `tricycle_controller` re-activation crash is still open, so teleop tests must not deactivate it.

## 2. Teleoperation architecture

```mermaid
flowchart LR
  KB[keyboard_teleop] -->|TeleopCommand| MUX
  JOY[joy_node] --> JT[joy_teleop] -->|TeleopCommand| MUX
  MUX[teleop_mux<br/>one owner, timeouts, ramps, limits] -->|TwistStamped, stamp 0| IN[/lolo_safety/cmd_vel_in/]
  IN --> GATE[motion_gate] --> TC[tricycle_controller]
  MUX -->|SetLiftHeight goal / cancel| LS[lift_supervisor] --> FC[fork_controller]
```

| Node | Job |
|---|---|
| `keyboard_teleop` | Raw terminal keys, hold window, arrow keys; publishes normalised intent. Zero command and release on exit |
| `joy_teleop` | PS4 `/joy` to intent: indices and signs from config, dead zone, R2 deadman, latched slow and normal mode, latched stop, `/joy` stale check; claims control through the mux |
| `teleop_mux` | One owner (`none`, `keyboard`, `ps4`), claim and release services, speed ramps, steering slew, angle to `angular.z` conversion, stale handling, lift goals and cancel |

**Why custom nodes.** `teleop_twist_keyboard` latches the last velocity and cannot do ownership or the lift; `teleop_twist_joy` gives a body twist, not a steering angle or the lift; `twist_mux` is not installed and has no lift or explicit-owner rule. `joy_node` is still used for the device.

**Drive conversion** [V, controller source, jazzy branch, read not run]: the controller computes `angle = atan(angular.z · wheelbase / linear.x)` and treats `linear.x == 0` with `angular.z != 0` as a **spin** (wheel at ±90°). The mux therefore sends `angular.z = v · tan(angle) / wheelbase` and sends 0 when `v == 0`; the wheel cannot be pre-steered at standstill. Not differential drive.

**Ownership rules.** Start state is `none` and the robot receives zero. A source claims control (keyboard `e`, PS4 Options). Claim is refused while another source owns control, when no fresh command exists, when inputs are not at zero, or while the robot is still settling. Switching needs an explicit release by the owner, then a claim by the other. Commands from a non-owner are ignored.

**Failure behaviour** [R, to be tested]:

| Event | Result |
|---|---|
| Keyboard hold window ends (0.7 s) | Zero drive, lift cancel |
| Keyboard process exits or is killed | Source goes stale, zero, owner released after 1 s |
| PS4 R2 released | Zero drive, lift cancel |
| `/joy` silent for 0.3 s (Bluetooth loss, controller off, `joy_node` died) | Zero, disarmed, control released |
| Controller returns | Stays disarmed until Options |
| PS4 Circle | Latched stop; Options arms again |
| Mux dies | Gate input stale after 0.5 s, then zero; lift holds [V supervisor behaviour; teleop cancel untested] |
| Gate not running | Nothing listens on `/lolo_safety/cmd_vel_in`, so the robot does not move |

## 3. Keyboard control

| Key | Function |
|---|---|
| `e` | Claim control (refused if the PS4 owns it or a key is held) |
| `w` / `s` | Forward / reverse (hold) |
| `a` / `d` | Steer left / right (hold; the wheel returns to straight on release) |
| `+` / `-` | Speed step up / down (5 steps, 0.06 to 0.30 m/s; starts at the lowest) |
| Arrow Up / Down | Fork up / down (hold) |
| `x` | Fork stop |
| `space` | Stop: zero drive, cancel lift |
| `q` | Release control and quit |
| Ctrl-C | Zero command, release, quit |

Arrow keys arrive as ESC `[` `A` or `B`; a lone ESC and other escape sequences are ignored.

**Focus and timing.** The terminal must have focus: with another window focused no key arrives and the robot stops. A terminal sends no key-release event, so each key stays alive for 0.7 s (`hold_window`, PROVISIONAL) after its last press. After release the robot keeps its command for up to 0.7 s, then slows at 0.5 m/s²; the fork can move about 3 cm (0.04 m/s). If your key-repeat delay exceeds 0.7 s motion stutters: raise `hold_window` in `config/teleop.yaml`.

**Stopping safely:** `space`, then `q` or Ctrl-C. Closing the terminal or killing the process leaves a stale command: the mux drives to zero and releases control after 1 s.

## 4. PS4 controller

**Identity** [V, `/proc/bus/input/devices`, `bluetoothctl`, 2026-12-03]: `Wireless Controller`, USB ID `054c:09cc` (DualShock 4 v2), Bluetooth `8C:41:F2:30:8E:94`, paired, trusted, connected, `/dev/input/js0`. `/joy` has 8 axes and 13 buttons; sticks rest at `-0.0`, L2 and R2 (axes 2 and 5) rest at +1.0. USB was not tested.

| Input | Function |
|---|---|
| Options (btn 9) | Arm (claims control through the mux) / disarm. Refused if sticks are off-centre, R2 or D-pad is held, the mux is not running, or the keyboard owns control |
| R2 (btn 7), hold | Movement enable (deadman). Index 7 **untested** [A] |
| Left stick Y (axis 1) | Forward / reverse |
| Left stick X (axis 0) | Steering angle (proportional, up to 75°) |
| D-pad Up / Down (axis 7), with R2 held | Fork up / down; release cancels the lift goal |
| R1 (btn 5) / L1 (btn 4) | Normal / slow speed (latched; starts slow) |
| Circle (btn 1) | Latched stop; arm again with Options |
| Unused | Cross, Triangle, Square, Share, PS, L2, L3, R3, right stick, D-pad X |

**Raw press test** (`js0`, your result 2026-12-03) [V]: left stick up gives axis 1 = −32767; right gives axis 0 = +32767; D-pad up gives axis 7 = −32767; Cross is btn 0; btn 2, 9 and 8 changed for Triangle, Options and Share (press order assumed: Triangle, D-pad up, Cross, Options, Share). Stick rest noise reaches ±517 of 32767 (1.6 %), so the 0.10 dead zone is ample. `joy_node` inverts the raw sign, so `/joy` should give stick up = +1, stick right = −1, D-pad up = +1 [D]. **Not yet confirmed in `/joy`**; the signs live in `config/ps4_mapping.yaml` (`sign_speed`, `sign_steer`, `sign_dpad`). Lift noise rule: the lift reads only the digital D-pad with R2 held, never an analog stick.

**Observed in your launch log** [V]: `joy_node` opened `Wireless Controller`; `joy_teleop` started; Circle latched the stop and Options armed.

## 5. Limits and parameters (all PROVISIONAL)

| Parameter | Slow | Normal | Source |
|---|---|---|---|
| Max speed | 0.10 m/s | 0.30 m/s | [E] chosen; the controller limit is 0.5 m/s |
| Acceleration / deceleration | 0.3 / 0.5 m/s² | same | Controller values |
| Steering clamp | ±75° (1.309 rad) | same | Chosen, below the controller's ±90° where the wheel-speed formula breaks down |
| Steering slew | 0.6 rad/s | same | Chosen; controller limit 1.0 rad/s |
| Lift stage speed | supervisor default 0.04 m/s | same | `lift_supervisor.yaml` [E] |
| Fork height range | 0.045 to 2.045 m | same | Supervisor, PROVISIONAL |
| Command timeout | 0.3 s | same | Chosen |
| Keyboard hold window | 0.7 s | same | Chosen; measure against your key repeat |
| Owner release after stale | 1.0 s | same | Chosen |
| Downstream | gate 0.5 s, controller 500 ms | | Existing |

Files: `lolo_teleop/config/teleop.yaml` (mux and keyboard), `config/ps4_mapping.yaml` (PS4). Wheelbase 0.804 m is shared with the controller (PROVISIONAL).

## 6. ROS 2 interfaces

| Name | Type | Notes |
|---|---|---|
| `/lolo_teleop/keyboard/cmd`, `/lolo_teleop/ps4/cmd` | `lolo_interfaces/msg/TeleopCommand` | 20 Hz. Fields: `speed`, `steer` (−1..1, positive left), `lift` (−1, 0, 1), `enable`, `stop_request`, `slow` |
| `/lolo_teleop/claim_keyboard`, `claim_ps4`, `release_keyboard`, `release_ps4` | `std_srvs/Trigger` | **Per-source release** (the first draft had one `/release`) |
| `/lolo_teleop/state` | `std_msgs/String`, transient local | `owner=... reason=...` |
| `/joy` | `sensor_msgs/Joy` | `joy_node`, autorepeat 20 Hz |
| `/lolo_safety/cmd_vel_in` | `geometry_msgs/TwistStamped`, stamp 0 | Mux to `motion_gate`, then the controller. Needs `safety_gate:=true` |
| `/lift_supervisor/set_fork_height` | `lolo_interfaces/action/SetLiftHeight` | Goal to the height limit while held, cancel on release. Needs `lift_supervisor:=true` |

Teleop nodes use wall time so stale checks do not depend on `/clock`. Package layout: `lolo_teleop/{keyboard_teleop,joy_teleop,teleop_mux}.py`, `config/`, `launch/teleop.launch.py` (mux and PS4) and `ps4.launch.py` (PS4 intent only, no mux).

## 7. Start-up and operation (simulation)

Use an unused ROS domain (another project runs on 22 here) and the **same** `GZ_PARTITION` in every terminal; Gazebo Transport is separated by the partition, not the domain. The simulation uses `$GZ_PARTITION` or `lolo` by default.

```bash
cd ~/work_ros2/lolo_amr_forklift && source install/setup.bash
export ROS_DOMAIN_ID=<N> ROS_LOCALHOST_ONLY=1 GZ_PARTITION=lolo
ros2 node list --no-daemon          # must be empty before you start
```

| Terminal | Command |
|---|---|
| 1 simulation | `ros2 launch lolo_gazebo robot_sim.launch.py safety_gate:=true lift_supervisor:=true yaw:=3.14159` |
| 2 mux and PS4 | `ros2 launch lolo_teleop teleop.launch.py` (add `ps4:=false` for keyboard only) |
| 3 keyboard | `ros2 run lolo_teleop keyboard_teleop --ros-args --params-file $(ros2 pkg prefix lolo_teleop)/share/lolo_teleop/config/teleop.yaml` |

`yaw:=3.14159` turns the robot so the forks (toward robot −X) face east. Press `e` (keyboard) or Options (PS4); whichever claims first owns control.

**Lifting a pallet.** The forks point toward −X and robot forward is +X, so the robot **reverses into pallets** [V, [Step 05](01_ROBOT_DESCRIPTION.md)]. Static pallets cannot be lifted. Since 2026-12-03 `generate_warehouse.py` has `DYNAMIC_PALLETS = True`; after you regenerate the worlds all pallets except `pallet_stack` are dynamic (20 kg empty, 50 kg loaded, ESTIMATED test masses, not a load capacity). To test before regenerating, spawn one (same `GZ_PARTITION` as the simulation):
```bash
ros2 run ros_gz_sim create -world lolo_warehouse -name pallet_test \
  -file ~/work_ros2/lolo_amr_forklift/src/lolo_gazebo/models/pallet_dynamic_empty/model.sdf \
  -x -7.4 -y -6.75 -z 0.01 -Y 0
```
The position is [E]: the fork tips are about x −8.49 and the pallet stops against the centre bracket about 0.98 m onto the tines [D]. Check it in the Gazebo window. Each tine is 0.1 m wide at y ±0.175 to ±0.275 and fits the pallet's 0.25 m gaps [D]. Approach in reverse in slow mode with the forks lowered, then raise. You reported on 2026-12-03 that lifting the spawned dynamic pallet succeeded; no numbers were recorded. Rack-slot pallets in the regenerated worlds rest on beam contact only (friction 0.4, ESTIMATED): their stability is untested.

## 8. Troubleshooting

| Symptom | Cause and action |
|---|---|
| "teleop_mux is not running" | Start terminal 2 first (use `teleop.launch.py`, not `ps4.launch.py`) |
| Claim refused: "inputs not at zero" | A key or stick is still active; wait 1 s or centre the sticks |
| Claim refused: "ps4 owns control" / "keyboard owns control" | Release on the other source first |
| Claim refused: "robot still settling" | Wait for the robot to stop |
| Robot does not move after claiming | Gate not running (`safety_gate:=true`), or the simulated stop is active |
| Fork keys do nothing | `lift_supervisor:=true` missing: the mux logs "lift supervisor not available" |
| Fork rises, pallet stays down | The pallet is static, or the tines are not under it (the forks face −X) |
| `create` waits for `/world/lolo_warehouse/create`; `gz topic -l` empty | Wrong `GZ_PARTITION` in that terminal; `export GZ_PARTITION=lolo` |
| Stick forward drives backward / steering reversed / D-pad reversed | Set `sign_speed`, `sign_steer` or `sign_dpad` to `-1.0` in `ps4_mapping.yaml` and rebuild (config is copied at build time unless `--symlink-install`) |
| R2 does nothing | Find the button that changes in `ros2 topic echo /joy --field buttons`; set `button_enable` |
| "needs an interactive terminal" | Run `keyboard_teleop` directly in a terminal, not through a pipe or `ros2 launch` |
| Garbled terminal after a crash | `reset` |
| Throttled "Command ... out of limits" for `fork_carriage_joint` at rest | The limiter clamping the hold command when the carriage rests 1.9 mm below zero; the same class of message as Step 07 Phase 1 found, not a fault [V] |

## 9. Validation and testing

Static checks by Claude (no ROS run): Python syntax and YAML of all `lolo_teleop` files pass; the keyboard escape-sequence parser passes 8 of 8 cases (isolated copy). **No ROS code was run by Claude.** Reported by you: build and `ps4.launch.py` start; Circle latches the stop; Options arms (log pasted); a dynamic pallet could be spawned and lifted. Everything else below is NOT RUN.

**Fake-source mux check (no Gazebo)** in an empty domain: `ros2 run lolo_teleop teleop_mux --ros-args --params-file install/lolo_teleop/share/lolo_teleop/config/teleop.yaml`, then publish a zero `TeleopCommand` to `/lolo_teleop/keyboard/cmd` at 20 Hz, call `claim_keyboard`, and echo `/lolo_safety/cmd_vel_in --field twist`. Expected after the ramps: slow, full steer gives `linear.x` 0.10 and `angular.z` about 0.464; normal speed 0.30 and about 1.39; a `ps4` claim is refused; killing the publisher ramps to zero within about 0.3 s and the owner is released after 1 s. Never `angular.z != 0` with `linear.x == 0`.

| Test | Step | Expected | Result |
|---|---|---|---|
| A1 | Keyboard: `e` | Owner keyboard | NOT RUN |
| A2 | Hold `w`, release | Forward at 0.06 m/s, stops within about 1 s | NOT RUN |
| A3 | `s` | Reverse | NOT RUN |
| A4 | `w` + `a`, then `d` | Turns left then right; wheel straightens on release | NOT RUN |
| A5 | `+`, `-` | Speed steps change | NOT RUN |
| A6 | Arrow Up, release; Arrow Down; `x` | Fork rises, stops about 3 cm after release, lowers, `x` stops | NOT RUN |
| A7 | Click another window while holding `w` | Stops within 0.7 s plus ramp | NOT RUN |
| A8 | `space` while moving | Stops, lift cancelled | NOT RUN |
| B1 | `/joy` echo: stick up and left, D-pad up, R2 | Signs and indices as in section 4 | NOT RUN |
| B2 | Options, hold R2, left stick up | Forward | NOT RUN |
| B3 | Left stick left | Steers left | NOT RUN |
| B4, B5 | D-pad with R2; D-pad without R2 | Fork moves; no lift | NOT RUN |
| B6 | Hands off | No motion | NOT RUN |
| B7 | R1, L1 | 0.30 / 0.10 m/s | NOT RUN |
| B8 | Circle | Stops; needs Options | NOT RUN |
| B9 | Controller off while driving | Stops within about 0.3 s plus ramp; disarmed | NOT RUN |
| C1, C2 | Keyboard owns and Options pressed; PS4 owns and `e` pressed | Both refused | NOT RUN |
| C3, C4 | Release then claim on the other; kill the owner | Switch works; robot stops, owner none after 1 s | NOT RUN |
| D1 | Release R2 | Zero drive, lift cancel | NOT RUN |
| D2, D3 | Kill the keyboard process; disconnect PS4 | Stops; released / disarmed | NOT RUN |
| D4 | Stop the mux while moving | Gate input stale within 0.5 s, then zero | NOT RUN |
| D5 | Simulated stop (`/lolo_safety/sim_estop`) while driving | Gate blocks motion | NOT RUN |
| D6 | Release the fork key mid-move | Lift stops and holds | NOT RUN |

## 10. Known limitations and risks

| Item | State |
|---|---|
| Step 08 validation | Almost entirely NOT RUN |
| PS4 signs, R2 = btn 7, press order | Unconfirmed in `/joy` |
| Stop latency | Mux, gate and controller timeouts stack (0.3 + 0.5 s); total unmeasured |
| Keyboard hold window 0.7 s | Chosen; depends on key repeat |
| Lift cancel-and-hold in teleop | Untested (the supervisor holds after a cancel in Step 07) |
| Speeds, steering clamp, lift range | PROVISIONAL, chosen |
| Rack pallets, simulation speed with 34 dynamic pallets | Untested |
| No pre-steering at standstill | By design (spin guard) |
| Hardware | No real robot, no real stop signal, no drive watchdog; Gazebo's stop source is simulated |

## 11. Implementation roadmap

| Phase | Work | State |
|---|---|---|
| 1 | `TeleopCommand.msg` | Implemented (backup `~/lolo_backups/step08_phase1/`) |
| 2 | `lolo_teleop`, `joy_teleop` | Implemented, partly run by you |
| 3 | `teleop_mux`, claim and release, `teleop.launch.py` | Implemented, not run |
| 4 | `keyboard_teleop` | Implemented, not run |
| 5 | Gazebo tests A to D with the gate and the lift supervisor | **Pending: you run, Claude records** |
| 6 | Dynamic pallets in the worlds (`DYNAMIC_PALLETS`) | Generator edited; worlds must be regenerated (backup `~/lolo_backups/step08_pallets/`) |

## 12. References

- [Step 07 ROS 2 control](04_ROS2_CONTROL.md) (gate, lift supervisor, safety contract), [Step 06 warehouse](03_GAZEBO.md), [Step 05 robot description](01_ROBOT_DESCRIPTION.md), [System architecture](SYSTEM_ARCHITECTURE.md)
- [ros2_controllers `tricycle_controller`, jazzy branch](https://github.com/ros-controls/ros2_controllers/tree/jazzy/tricycle_controller)
- [ROS-Jazzy `joy`](https://github.com/ros-drivers/joystick_drivers) (3.3.0 installed), [`teleop_twist_keyboard`](https://github.com/ros2/teleop_twist_keyboard) (2.4.1), [`teleop_twist_joy`](https://github.com/ros2/teleop_twist_joy) (2.6.5)
- Reference only, not copied, licence not visible: `forklift_remote` README in [autonomous-mini-forklift](https://github.com/ROS2-AMR-Manipulation-Course/autonomous-mini-forklift/blob/main/src/forklift_remote/README.md) (Humble, differential `Twist`, latched keys, no deadman)


## 13. Update 2026-12-03: multi-robot namespaces and a keyboard bug fix

| Item | Value |
|---|---|
| Status | **Implemented and tested in headless Gazebo with a simulated `/joy` and a pseudo-terminal** (not with a real PS4 and not in a real terminal). Design: [Multi-robot namespace architecture](MULTI_ROBOT_NAMESPACE_ARCHITECTURE.md) |
| Backup | `~/lolo_backups/phase4_ns/` |

**Keyboard bug found and fixed.** `keyboard_teleop` crashed at start-up since Step 08: the method `handle` of the node class overrode rclpy's internal `Node.handle`, giving `TypeError: 'method' object does not support the context manager protocol` before any key was read. It never ran before 2026-12-03, so section 9 had no keyboard result to report. The method is now `on_key`. After the fix, in a pseudo-terminal: `e` claims control, `w` drives (0.060 m/s at step 1 of 5), `q` quits, zero command sent and control released. Tests A2 to A8 of section 9 (real terminal, hold window, arrows, fork, other-window focus) remain NOT RUN.

**Names.** Every teleop name is now relative: `lolo_teleop/{keyboard,ps4}/cmd`, `lolo_teleop/claim_*`, `lolo_teleop/release_*`, `lolo_teleop/state`, `lolo_safety/cmd_vel_in`, `lift_supervisor/set_fork_height`. With an empty namespace they resolve to the same absolute names as in section 6. `config/teleop.yaml` uses the node keys `/**/teleop_mux` and `/**/keyboard_teleop`; tested to match a node at the root and in `/lolo_01` (the forms `**/node` and the bare node name do not).

**Multi-robot use.**

| Part | How |
|---|---|
| Mux | One `teleop_mux` per robot, in the robot namespace. `ros2 launch lolo_teleop teleop.launch.py robot_ids:=lolo_01,lolo_02` starts both, plus one `joy_node` and **one** `joy_teleop` |
| Keyboard | One terminal per robot: `ros2 run lolo_teleop keyboard_teleop --ros-args -r __ns:=/lolo_01 --params-file <share>/config/teleop.yaml` |
| PS4 robot selection (new) | `joy_teleop` parameter `robot_ids`. **D-pad left/right selects the previous/next robot, only while disarmed**; while armed the press is ignored with a warning. Options arms the selected robot only (claim through its mux). The other robots receive a zero command. Switching needs a disarm first. D-pad X is axis 6, sign `sign_dpad_x` (left = +1 is DERIVED, not confirmed on the real controller) |
| Single robot | `robot_ids` empty (default): nothing changes |

Test results [T, 2026-12-03, `ROS_DOMAIN_ID=77`, `GZ_PARTITION=lolo_ns_test`, `multi_robot_sim.launch.py sensors:=light safety_gate:=true lift_supervisor:=true ekf:=true`, fake `/joy` published by the test script, no real controller; kit `~/lolo_tests/ns_feasibility_gz/xcheck6.py`]: **20 of 20 PASS** in a run with no stray nodes before or after. Options claims `lolo_01` (state `owner=ps4`); stick up with R2 drives `lolo_01` at 0.100 m/s while `lolo_02` stays at 2e-19; D-pad right while armed is ignored; disarm releases; D-pad right then Options claims `lolo_02`, which then drives while `lolo_01` stays at 9e-5; the keyboard in `/lolo_01` claims, drives at 0.060 m/s, leaves `lolo_02` untouched and releases on `q`. Single-robot regression (`xcheck7.py`, empty `robot_id`, same stack): 8 of 8 PASS with the old names. A first run was repeated because two orphan test muxes from my own debugging were still in the same namespace.

Not tested: the real PS4 (selection buttons, signs), a real terminal for the keyboard, arbitration (keyboard versus PS4 on one robot) after the rename, more than two robots, the hold window and stop latency across robots.

## Update 2026-12-07: navigation input in `teleop_mux`

`teleop_mux` now also takes Nav2 commands on `lolo_teleop/nav/cmd_vel` and offers `lolo_teleop/resume_nav`. Manual control always wins and blocks navigation until resumed; `lolo_teleop/state` ends with `nav=allowed|blocked`; new parameter `nav_timeout` (0.3 s). Rules and test results: [08_NAVIGATION.md section 6](08_NAVIGATION.md#6-manual-override-n2-approved-by-the-user-on-2026-12-07).
