# lolo_interfaces

*Custom messages, services and actions.*

[← Main README](../../README.md) · [Task manager](../../docs/12_TASK_MANAGER.md) · [Docking](../../docs/10_DOCKING.md)

<p align="center">
  <img src="../../docs/images/readme/task_carry.jpg" alt="Forklift carrying a pallet" width="85%">
  <br><em>These interfaces connect docking, lifting and missions</em>
</p>

## Build

```bash
colcon build --symlink-install --packages-up-to lolo_interfaces
source install/setup.bash
```

## Interfaces

| Interface | Used for |
|---|---|
| `action/DockPallet` | Pick or drop one pallet |
| `action/ChargeDock` | Drive to and dock at a charger |
| `action/SetLiftHeight` | Move the forks to a height |
| `msg/ArucoMarkers` | Detected markers |
| `msg/LiftStatus` | Lift supervisor state |
| `msg/MissionStatus` | Task manager state |
| `msg/SafetyState` | Motion gate state |
| `msg/TaskSpec` | One task in a mission |
| `msg/TeleopCommand` | Driver intent from keyboard or PS4 |
| `srv/SubmitMission` | Queue a mission |
| `srv/ControlMission` | Cancel, reset or confirm the load |

```bash
ros2 interface show lolo_interfaces/action/DockPallet
```
