# lolo_task_manager

*Mission queue: go to, pick, drop and charge.*

[← Main README](../../README.md) · [Task manager](../../docs/12_TASK_MANAGER.md)

| Mission on the route graph | Carrying a pallet |
|---|---|
| ![Mission on the route graph](../../docs/images/readme/task_route.jpg) | ![Carrying a pallet](../../docs/images/readme/task_carry.jpg) |

## Build

```bash
colcon build --symlink-install --packages-up-to lolo_task_manager
source install/setup.bash
```

## Run

```bash
ros2 launch lolo_bringup bringup.launch.py use_route_server:=true
```

In a second terminal:

```bash
# Watch the state
ros2 topic echo /task_manager/status --qos-durability transient_local --qos-reliability reliable
# Confirm that nothing is on the forks
ros2 service call /task_manager/control_mission lolo_interfaces/srv/ControlMission "{command: 3}"
# Send a mission
ros2 service call /task_manager/submit_mission lolo_interfaces/srv/SubmitMission \
  "{tasks: [{type: pick, dock_id: pick_IN1}, {type: drop, dock_id: drop_OUT1}, {type: charge, dock_id: charging_station_front}]}"
```

| `command` | Meaning |
|---|---|
| 1 | Cancel `mission_id` |
| 2 | Leave `HOLD` |
| 3 | Confirm the forks are empty |
| 4 | Confirm a pallet is on the forks |

The queue is kept in memory, so a restart loses it. The safety state is not read by the task manager.

Demo video: [mission with route navigation](../../docs/videos/edited/lolo_taskmanager_Route_Navigation_rpp.mp4)
