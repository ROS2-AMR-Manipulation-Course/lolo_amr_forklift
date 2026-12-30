# 12 — Task manager (`lolo_task_manager`)

Status 2026-12-17: **T1 written (design approved by the user); unit tests and fake servers (7.1); built in the workspace and run with the real servers, T2 passed once (7.4).** Simulation only. The task manager is not a safety function. Tags: [V] read in the project files, [R] recommended, TBD unknown.

## 1. Purpose and scope

The task manager decides what the robot does next. It sends goals to servers that already exist and adds no motion code. It is the only component that starts autonomous missions ([SYSTEM_ARCHITECTURE](SYSTEM_ARCHITECTURE.md), section 5.9, TD-05 and TD-06).

| Stage | Content | Status |
|---|---|---|
| T1 | Package, mission and task logic, FIFO queue, submit, cancel, status; unit tests with fake executors | written, see 7 |
| T2 | Real servers in simulation: transport `pallet_8` to `drop_slot_1`, then charge (dev world) | passed once with a run-time tolerance change (7.4); not yet repeatable |
| T3 | Pause and resume, saved state (SQLite), recovery rules | not approved |
| T4 | Operating modes, reaction to the e-stop state, station list | not approved |

## 2. Tasks

A **mission** is an ordered list of **tasks**. One mission runs at a time and stops at the first failed task.

| Task | Input | Action used [V] | Needs load | Load after success |
|---|---|---|---|---|
| `goto` | pose in `map` | `navigate_to_pose` | EMPTY | EMPTY |
| `pick` | `dock_id` | `dock_pallet` (always navigates first) | EMPTY | LOADED |
| `drop` | `dock_id` | `dock_pallet` (always navigates first) | LOADED | EMPTY |
| `charge` | `dock_id` | `charge_dock` | EMPTY | EMPTY |

`goto` is refused while loaded: only the drop workflow gives Nav2 the longer footprint of a carried pallet [V, `docking_manager.py`].

**Leaving the charger.** A successful `charge` ends with the robot docked. Before the next moving task the manager first calls the undock action of that station (`UNDOCKING`). The action and dock type per station come from the task manager's own config, so it does not import docking code.

## 3. Load state

The manager keeps `UNKNOWN`, `EMPTY` or `LOADED`. It **starts as `UNKNOWN`**, and no moving task runs until the operator confirms. A failed or cancelled `dock_pallet` goal reports the step where it stopped, which decides the load state:

| Task | Stopped at | Load state |
|---|---|---|
| `pick` | VALIDATING, NAVIGATING, DOCKING, CORRECTING | EMPTY |
| `pick` | INSERTING, LIFTING, CARRYING_OUT | UNKNOWN |
| `drop` | VALIDATING, NAVIGATING, GATE, DOCKING | LOADED |
| `drop` | LOWERING, EXITING | UNKNOWN |
| `drop` | CHECKING | EMPTY (pallet on the floor, robot clear; the task still failed) |
| any | no result, or server lost | UNKNOWN |
| `pick`, `drop` | unknown or empty step | UNKNOWN |
| any | goal rejected or server not available (nothing moved) | unchanged |
| `goto`, `charge` | failed with a result | unchanged |

A mission is checked when it is submitted: a sequence that breaks the "needs load" column (for example `drop` without a `pick`) is rejected.

## 4. States

```mermaid
stateDiagram-v2
  [*] --> IDLE
  IDLE --> RUNNING: queued mission and load known
  RUNNING --> IDLE: mission succeeded or cancelled
  RUNNING --> HOLD: task failed, or load UNKNOWN
  HOLD --> IDLE: operator RESET_HOLD
```

| Level | States |
|---|---|
| Manager | IDLE, RUNNING, HOLD |
| Mission | QUEUED, RUNNING, SUCCEEDED, FAILED, CANCELLED |
| Task | PENDING, UNDOCKING, RUNNING, CANCELLING, SUCCEEDED, FAILED, CANCELLED |

Rules [R]:

- In `HOLD` no mission starts. Queued missions stay queued. `RESET_HOLD` is refused while the load is `UNKNOWN`.
- Cancel of the running mission cancels the action goal and **waits for its result** before the mission is `CANCELLED`. The robot is not moved afterwards. If no result arrives, the manager goes to `HOLD` with load `UNKNOWN`.
- Cancel of a queued mission removes it.
- Each task type has a time limit. When it expires the goal is cancelled and the task fails.
- No automatic retry: the docking and charging servers have their own.
- A failed undock fails the task and the manager forgets that the robot was at the charger, so a refusing undock server cannot block every later task. Look at the robot before `RESET_HOLD`.

## 5. Interfaces (new, in `lolo_interfaces`)

| Interface | Content |
|---|---|
| `msg/TaskSpec` | `type` (goto, pick, drop, charge), `dock_id`, `pose` (PoseStamped, goto only) |
| `srv/SubmitMission` | request `TaskSpec[] tasks`; response `accepted`, `mission_id`, `message` |
| `srv/ControlMission` | request `command` (CANCEL, RESET_HOLD, CONFIRM_EMPTY, CONFIRM_LOADED), `mission_id` (CANCEL only); response `success`, `message` |
| `msg/MissionStatus` | stamp, sequence number, manager state, load state, mission id and state, task index, count, type and state, step (from the action feedback), message, queued ids |

Services: `task_manager/submit_mission`, `task_manager/control_mission`. Topic: `task_manager/status` (reliable, transient local; on every change and at 1 Hz). The confirm commands are refused while a mission is running.

## 6. Package layout

`src/lolo_task_manager`, `ament_python`, one node `task_manager`.

| File | Content |
|---|---|
| `lolo_task_manager/model.py` | Task, mission, states, sequence check, load rules. No ROS |
| `lolo_task_manager/core.py` | Queue and state machine; talks to an executor interface. No ROS |
| `lolo_task_manager/executors.py` | Action clients for `navigate_to_pose`, `dock_pallet`, `charge_dock`, undock |
| `lolo_task_manager/task_manager_node.py` | Services, status topic, wiring |
| `config/task_manager.yaml` | Time limits; charge stations with undock action and dock type |
| `launch/task_manager.launch.py` | Starts the node. Included by `lolo_bringup` since 2026-12-16 ([11_BRINGUP](11_BRINGUP.md)) |
| `test/` | Unit tests of `model.py` and `core.py` with a fake executor |

## 7. T1 verification

Unit tests, without a simulation:

- the sequence check accepts `pick, drop, charge` and rejects `drop` alone, `pick, goto`, `pick, pick`;
- missions run in FIFO order, one at a time;
- a failed task stops the mission and holds the queue;
- every row of the load table in section 3;
- `charge` followed by `goto` calls undock first; a failed undock fails the task;
- cancel of a running and of a queued mission; a cancel with no result holds with load `UNKNOWN`;
- `RESET_HOLD` and the confirm commands are refused when they should be.

### 7.1 Results (2026-12-16, run by Claude)

| Check | Result |
|---|---|
| `test/test_core.py` | 42 passed |
| Build of `lolo_interfaces` and `lolo_task_manager` into a scratch folder outside the workspace | succeeded |
| Node with fake `dock_pallet`, `charge_dock`, `navigate_to_pose`, `undock_robot_front` servers, isolated domain | waits for the load confirmation; runs pick, drop, charge, undock, goto in order; failed drop at LOWERING gives HOLD with load UNKNOWN; reset refused until confirmed; cancel of a running goto ends CANCELLED |

The fake servers prove the manager's wiring, not the robot's behaviour. Not tested: the real servers, a time limit on a real goal, a server that disappears.

### 7.3 T2 first run with the real servers (2026-12-16, run by Claude, isolated simulation; stage approved by the user)

Queued: `pick pallet_8, drop drop_slot_1` and `charge charging_station_front, goto`. Result: **T2 not passed.** `pick` failed at NAVIGATING after about 270 s of wall time: Nav2 reported "Failed to make progress" ten times; the robot ended at x 16.41, y 5.76 against the staging pose x 16.44, y 5.75 (heading not recorded; the likely cause, not confirmed, is the 0.25 rad yaw goal tolerance). The manager behaved as designed: mission FAILED, state HOLD, load EMPTY, the second mission stayed queued. `drop`, `charge`, undock and `goto` were not reached. Seen at shutdown: `task_manager` prints a `KeyboardInterrupt` traceback in `destroy_node` (cosmetic).

### 7.4 T2 second run: passed once (2026-12-16, run by Claude, isolated simulation; approved by the user)

Same missions, with `goal_checker.yaw_goal_tolerance` set to 0.35 rad on the running `controller_server` only (no project file changed). Times are wall time since the missions were submitted.

| Task | Result |
|---|---|
| `pick pallet_8` | succeeded at 212 s; `dock_pallet` corrected the localisation by 88 mm, 0.53 deg |
| `drop drop_slot_1` | succeeded at 290 s; placed -23 mm, +32 mm, +1.43 deg from the slot (limits 150 mm, 2.0 deg) |
| `charge charging_station_front` | succeeded on the **second** attempt: attempt 1 ended with error 906 (no charge), the undock worked and the retry charged |
| automatic undock, then `goto` (4.0, 0.0, 180 deg) | succeeded at 483 s; final pose x 3.76, y -0.02, -180 deg |

The load state went EMPTY, LOADED, EMPTY and the manager ended IDLE. Before the failed first charge attempt the robot reached the staging pose with a heading near -161 deg instead of 180; the loosened tolerance allows that, and it is the likely but unconfirmed cause.

One run does not show reliability. Run 1 (7.3, 0.25 rad) and run 2 are one sample each, so they do not prove that the tolerance fixed the pick stall. `rpp_controller.yaml` is unchanged.

### 7.5 Run by the user (2026-12-16, pasted status)

`mission-1`, two tasks ending with `drop`: `mission_state: SUCCEEDED`, `task_state: SUCCEEDED`, manager IDLE, load EMPTY, nothing queued (sim time 330 s). The status does not carry dock ids; the docks, the yaw tolerance setting and the placement offsets were not reported. A `charge` or `goto` mission by the user has not been reported.

### 7.2 Try it

```bash
colcon build --symlink-install --packages-select lolo_interfaces lolo_task_manager
source install/setup.bash
ros2 launch lolo_task_manager task_manager.launch.py use_sim_time:=false
# second terminal
ros2 topic echo /task_manager/status --qos-durability transient_local --qos-reliability reliable
ros2 service call /task_manager/control_mission lolo_interfaces/srv/ControlMission "{command: 3}"    # confirm EMPTY
ros2 service call /task_manager/submit_mission lolo_interfaces/srv/SubmitMission "{tasks: [{type: charge, dock_id: charging_station_front}]}"
```

With `use_sim_time:=false` and no other nodes the mission fails with "action server is not available" and the manager holds. With the bringup running, use the default `use_sim_time:=true`: the mission then moves the robot.

## 8. Limits and open items

- **2026-12-24 (not run):** the `goto`, `pick`, `drop` and `charge` time limits are 0 (no limit). A task that never ends is stopped with the cancel command; a task whose action server disappears is reported as lost.

- Drop with navigation to the staging pose ([10_DOCKING](10_DOCKING.md), 10.17), which a transport mission depends on, passed once (user, 2026-12-16, `drop_slot_1`).
- **T2:** the ArUco node looks for the marker set at launch; picking another pallet needs the manager to set `target_marker_id`. **Solved since 2026-12-17 inside `dock_pallet` and `charge_dock` (section 9.3), not in the task manager.**
- State is in memory: a restart loses the queue, and it also forgets that the robot is at a charger (T3).
- A goal sent to Nav2 or a docking server by hand, while a mission runs, is not detected.
- The e-stop and safety state are not read before T4.
- TBD: scheduling rules beyond FIFO, charge policy by battery level (there is no battery model).

## 9. Use in warehouse v2 (2026-12-17; no mission run yet)

The task manager is unchanged: it sends `dock_id` strings to `dock_pallet` and `charge_dock`, which look them up in `lolo_docking/config/dock_database.yaml`. That file now also has docks for `lolo_warehouse_v2.sdf` ([10_DOCKING.md](10_DOCKING.md) section 12.2, [13_WAREHOUSE_V2.md](13_WAREHOUSE_V2.md) section 7). All v2 values are ESTIMATES and **no mission has been run in the v2 world**; the T2 results above are from the dev world.

### 9.1 Dock names a mission can use in v2

| Task | `dock_id` values |
|---|---|
| `pick` | `pick_IN1` to `pick_IN4` (pallets 0 to 3), `pick_S1` to `pick_S3` (4 to 6), `pick_A11W_L0`, `pick_A22W_L0`, `pick_A42E_L0`, `pick_B11E_L0`, `pick_B31W_L0`, `pick_B42E_L0` (rack pallets at floor level), `pick_A12E_L1`, `pick_A21E_L1`, `pick_A41W_L1`, `pick_B22E_L1`, `pick_B32W_L1` (rack level 1, see 9.4) |
| `drop` | `drop_rack_A41W`, `drop_rack_A41E`, `drop_rack_B41W`, `drop_rack_B41E`, `drop_rack_A41E_L1`, `drop_rack_B41W_L1`, `drop_rack_B41E_L1` (rack level 1, [10_DOCKING.md](10_DOCKING.md) section 16), `drop_OUT1` to `drop_OUT4` |
| `charge` | `charging_station_front` (charger 1, the only station in `config/task_manager.yaml`) |

`charging_station_2_front` exists in the dock database but is **not** in `charge_stations` of `task_manager.yaml`, so a charge task for it is refused ("not a charge station"). Using it needs an entry there (`station.<name>.undock_action`, `dock_type`), and `sim_charger.py` gives no simulated charging signal at charger 2 yet. `task_manager.yaml` was not changed.

### 9.2 Limit that affects missions: the `id` of a drop

**Update 2026-12-21:** the v2 drops no longer have an `id`, and `docking_manager` skips the placement check by default (`drop_check_placement: false`, see [10_DOCKING.md](10_DOCKING.md) section 15). The limit below applies only if you switch the check on. Text as written before:

A drop dock has one fixed `id`, the pallet whose markers the placement check looks for. In the database every v2 drop has `id: "0"`. A mission that picks pallet 3 and drops it at `drop_OUT1` would check for pallet 0 and fail the check, although the pallet is placed. Until the id can follow the pick, use matching pairs (for example `pick_IN1` then a drop), or edit the `id` of the drop dock before the mission.

Example for the matching pair, with the bringup running (`task_manager:=true` is its default):

```bash
ros2 service call /task_manager/control_mission lolo_interfaces/srv/ControlMission "{command: 3}"    # confirm EMPTY
ros2 service call /task_manager/submit_mission lolo_interfaces/srv/SubmitMission \
  "{tasks: [{type: pick, dock_id: pick_IN1}, {type: drop, dock_id: drop_OUT1}, {type: charge, dock_id: charging_station_front}]}"
```

### 9.3 ArUco target

`dock_pallet` and `charge_dock` now set the ArUco `target_marker_id` themselves ([10_DOCKING.md](10_DOCKING.md) section 12.3), so a mission can pick several different pallets without a manual `ros2 param set`. If the ArUco node is not running, the task fails with "Nothing was moved" and the manager holds. Not run against a live `aruco_node`.

### 9.4 Level-1 picks in a mission (2026-12-18; not run)

A level-1 pick is an ordinary `pick` task: the task manager sends the `dock_id` to `dock_pallet` and the extra steps RAISING and LOWERING happen inside `docking_manager` ([10_DOCKING.md](10_DOCKING.md) section 13). Nothing changed in `lolo_task_manager`. Two things to know:
- The task manager shows the feedback state of `dock_pallet`; for a rack pick it can now read `RAISING` or `LOWERING`. A pick takes longer (raise and lower about 33 s of simulation time each). `task_manager.yaml` has no pick timeout, so none needs changing.
- A failed rack pick leaves the forks raised and says so in the result. The manager holds after a failure; lower the forks before any manual drive.

A level-1 **drop** (`drop_rack_A41E_L1`, `drop_rack_B41W_L1`, `drop_rack_B41E_L1`) is also an ordinary `drop` task ([10_DOCKING.md](10_DOCKING.md) section 16). The feedback state can read `RAISING` (the carried pallet is lifted to 1.55 m at the staging pose) and `STOWING` (the forks go down after the drive-out). A failure after RAISING leaves the forks raised and says so in the result, so lower them before any manual drive. The raise and the lowering each take about 33 s of simulation time. The drop `id` is not needed (the placement check is off).

Not run: no mission with a level-1 pick or drop, and both are untested in Gazebo.

### 9.5 To do for v2 missions

- Run one pick, one drop and one charge by hand first ([10_DOCKING.md](10_DOCKING.md) section 12.2); a mission only repeats them.
- Let the drop `id` follow the picked pallet (a change in `lolo_docking` or the task manager; not approved).
- Add charger 2 to `charge_stations` after its simulated charging signal exists.
- The saved v2 map was made without pallets; the robot with a carried pallet needs the loaded footprint (`dock_pallet` handles it).

### 9.6 Pick and drop, and cancel: command lines

Run these with the bringup running (`task_manager:=true` is its default). These commands have not been verified by a run in the v2 world.

**Pick and drop** (spot S2 to rack A41E level 1). Use it only when the forks are empty: the first call tells the manager that they are.

```bash
ros2 service call /task_manager/control_mission lolo_interfaces/srv/ControlMission "{command: 3}" && ros2 service call /task_manager/submit_mission lolo_interfaces/srv/SubmitMission "{tasks: [{type: pick, dock_id: pick_S2}, {type: drop, dock_id: drop_rack_A41E_L1}]}"
```

`accepted: true` means that the mission is queued, not finished. Note the returned `mission_id`. Level 1 drops are untested (section 9.4); `drop_OUT1` is a floor drop.

**Cancel** a running or queued mission (replace `mission-1` with the returned `mission_id`):

```bash
ros2 service call /task_manager/control_mission lolo_interfaces/srv/ControlMission "{command: 1, mission_id: 'mission-1'}"
```

Check for `success: true` and that the robot has stopped. This is a software cancel, not an emergency stop.

**Status:**

```bash
ros2 topic echo /task_manager/status --qos-durability transient_local --qos-reliability reliable
```

If the manager is in `HOLD` after a cancel: look at the forks, confirm the load (`command: 3` empty, `command: 4` loaded), then release the hold (`command: 2`). If the forks were left raised, lower them before driving manually.
