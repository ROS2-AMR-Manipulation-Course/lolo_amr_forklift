# lolo_interfaces

Custom ROS 2 interfaces for LOLO (Step 07 Phase 4). Standard interfaces are used wherever they exist
(`TwistStamped`, `SingleJointPosition`, `Trigger`); only what is missing is defined here.

| Interface | Used by |
|---|---|
| `action/SetLiftHeight` | Lift supervisor (`lolo_controller`): move the forks to a height above the floor |
| `msg/SafetyState` | Published by `lolo_safety` on `/lolo_safety/state` |
| `msg/LiftStatus` | Published by the lift supervisor on `/lift_supervisor/status` |

Values such as the 0.045 m fork offset and the 0.045 to 2.045 m range are PROVISIONAL (see
`docs/04_ROS2_CONTROL.md`). These interfaces are **not safety functions**.
