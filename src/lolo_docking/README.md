# lolo_docking

*Pallet pick, pallet drop and charger docking.*

[← Main README](../../README.md) · [Docking](../../docs/10_DOCKING.md)

| Pick from the floor | Pick from a rack |
|---|---|
| ![Pick from the floor](../../docs/images/readme/docking_pick_floor.jpg) | ![Pick from a rack](../../docs/images/readme/docking_pick_rack.jpg) |

| Drop | Lift at a rack |
|---|---|
| ![Drop](../../docs/images/readme/docking_drop_floor.jpg) | ![Lift at a rack](../../docs/images/readme/lift_rack.jpg) |

## Build

```bash
colcon build --symlink-install --packages-up-to lolo_docking
source install/setup.bash
```

## Run

```bash
ros2 launch lolo_bringup bringup.launch.py task_manager:=false
```

In a second terminal:

```bash
# Pick a pallet: drive to the dock, align, insert, lift, pull out
ros2 action send_goal /dock_pallet lolo_interfaces/action/DockPallet "{dock_id: pick_IN1}" --feedback
# Put it down
ros2 action send_goal /dock_pallet lolo_interfaces/action/DockPallet "{dock_id: drop_OUT1}" --feedback
# Go to the charger
ros2 action send_goal /charge_dock lolo_interfaces/action/ChargeDock "{dock_id: charging_station_front}" --feedback
```

Dock names are in `config/dock_database.yaml`. After a failure nothing is moved automatically; a person decides.

Docking **reverses** the robot, bypasses the Nav2 collision monitor and has no rear obstacle sensing. Simulation only.

Demo videos: [pick floor](../../docs/videos/edited/lolo_PickPallet_docking_with_RPP.mp4) · [drop floor](../../docs/videos/edited/lolo_DropPallet_docking_RPP.mp4) · [pick rack](../../docs/videos/edited/lolo_PickPalletRack_docking_with_MPPI.mp4) · [drop rack](../../docs/videos/edited/lolo_DropPalletRack_docking_MPPI.mp4)
