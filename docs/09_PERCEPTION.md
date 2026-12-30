# 09 — Perception: pallet ArUco markers (`lolo_perception`)

Status 2026-12-07: **built; basic detection in Gazebo passed (user-reported).** Range and accuracy not yet measured. Simulation values, all provisional.

## 1. Design

`camera_fork` image + camera info → `aruco_node` → marker IDs and poses → (later) docking.

| Interface (relative, so a namespace gives one per robot) | Type |
|---|---|
| in: `camera_fork/color/image_raw`, `camera_fork/color/camera_info` | `sensor_msgs` |
| out: `aruco/markers` | `lolo_interfaces/ArucoMarkers` |
| out: `aruco/poses`, `aruco_dock_pose` (only `target_marker_id`) | `PoseArray`, `PoseStamped` |
| out: `aruco/image_raw` (drawn only while subscribed) | `Image` |
| TF: `camera_fork_optical_frame` → `aruco_<id>` | |

Poses are in the camera optical frame. Marker frame: X right, Y up, Z out of the face.

Reference: [autonomous-mini-forklift `forklift_aruco`](https://github.com/ROS2-AMR-Manipulation-Course/autonomous-mini-forklift/tree/main/src/forklift_aruco) (Apache-2.0, `main`, commit not pinned).

| Taken | Changed |
|---|---|
| Node outputs, target-marker dock pose, `DICT_4X4_100`, marker image generator | TF instead of fixed camera mount parameters (the camera rises with the forks); OpenCV 4.6 API; depth input and odom/map output left out; own detector settings |

## 2. Marker and pallet

| Item | Value | Class |
|---|---|---|
| Position | Centre block, both entry faces (0.88 m wide since 2026-12-08; assumed fork entry faces) | [A] |
| Black square | 60 mm, on a 90 × 76 mm white plate | chosen |
| Models | `lolo_gazebo/models/pallet_aruco_0..8`, from `tools/generate_marker_pallets.py` (empty or loaded copy of the pallet replaced) | |
| Construction | Thin boxes, no texture; visual only | |
| Camera profile | `sensors:=vision`: `light` plus 1280×720 colour at 10 Hz | sim choice |

Since 2026-12-07 every pallet of `lolo_warehouse_dev.sdf` carries its own ID, the same ID on front and rear (table `DEV_PALLET_MARKERS` in `tools/generate_warehouse.py`). Names and poses are unchanged; the full and physics worlds are unchanged.

| ID | Pallet | Load | ID | Pallet | Load |
|---|---|---|---|---|---|
| 0 | `slot_B1E_L0` | loaded | 5 | `slot_C3E_L1` (upper) | loaded |
| 1 | `slot_B2W_L0` | empty | 6 | `staging_P1` | loaded |
| 2 | `slot_B3W_L1` (upper) | empty | 7 | `dock_in_DI1` | loaded |
| 3 | `slot_C1W_L0` | loaded | 8 | `dock_out_DO1` | empty |
| 4 | `slot_C3W_L0` | empty | | | |

User-reported 2026-12-07: detection with the new IDs is correct in Gazebo (distances and which IDs were checked not recorded). The spawn step in section 3 was for the first test and must not be used in the dev world now (it would duplicate ID 0).

## 3. Test steps

See the commands in `lolo_perception/launch/aruco.launch.py` and below.

```bash
colcon build --symlink-install --packages-select lolo_interfaces lolo_perception lolo_description lolo_gazebo
ros2 launch lolo_gazebo robot_sim.launch.py world:=lolo_warehouse_dev.sdf sensors:=vision ekf:=true safety_gate:=true x:=-8.0
ros2 run ros_gz_sim create -world lolo_warehouse -name pallet_aruco_0 -file $(ros2 pkg prefix lolo_gazebo)/share/lolo_gazebo/models/pallet_aruco_0/model.sdf -x -10.49 -y -6.75 -z 0.002
ros2 launch lolo_perception aruco.launch.py target_marker_id:=0
ros2 topic echo /aruco/markers
```

Expected: marker 0, `position.z` about 1.7 m, `position.x` near 0, `position.y` about +0.22.

With `x:=-8.0`, localization needs `initial_x:=1.75` (the saved map origin is the default spawn).

## 4. Offline check (not a Gazebo test)

`pytest src/lolo_perception/test`: the model boxes projected into a virtual 1280×720 camera; 3 IDs, both faces, 0.8 to 2.0 m: 18 of 18 detected, position error under 30 mm. Lighting, noise, blur and Gazebo rendering are not represented.

Corner refinement window: 5 px (default) gave 134 mm error at 1.5 m, 2 px gave 6 mm.

## 5. Gazebo result (2026-12-07, user-reported)

The user ran the steps of section 3 and reported the result as expected (marker 0, about 1.7 m). Measured numbers and logs were not recorded.

Build note: `lolo_interfaces` had been built earlier without `--symlink-install`; `build/` and `install/` of that package had to be removed once.

## 6. Three markers per face (2026-12-08, approved; offline-tested; Gazebo dock pose confirmed by the user)

> **Changed 2026-12-17 (section 8):** the ids are now n, n + 30 and n + 60, and ids from 90 up are ignored. The numbers 10, 20 and 30 below describe the earlier scheme.

One marker gave the angle wrong by 8° and 16° in Gazebo ([10_DOCKING.md](10_DOCKING.md) §5). Each face of a dev-world pallet now carries:

| Marker | ID | Position |
|---|---|---|
| centre | n (0 to 8) | centre block |
| left (viewer) | n + 10 | outer block, 0.385 m from centre |
| right (viewer) | n + 20 | outer block, 0.385 m from centre |

- `aruco_dock_pose` and TF `aruco_<n>`: one pose of the centre position, computed from all visible markers of pallet n. Dock pose only with at least 2 markers (`min_dock_markers`).
- `aruco/markers` and `aruco/poses`: the single markers.
- IDs of 30 and above are ignored (the white plate was sometimes read as another ID); a combined pose with more than 2 px reprojection error is dropped.
- Offline: 74 checks pass; with simulated pixel noise at 0.8 to 2.0 m, position within 20 mm and angle within 1°.
- This supersedes the single-marker description in sections 1, 2 and 4 where they differ.

## 7. Open items

Gazebo detection range and accuracy against ground truth; entry face confirmation; real camera, marker print and calibration; false detections; docking (needs reversing, which navigation does not allow yet).

## 7. Two outer markers instead of three (2026-12-11, tried and reverted)

Tried on request: centre marker removed from the pallet generator, docking programs needing two markers. Static accuracy was acceptable (angle up to 0.82 deg at 1.46 m), but the full docking approach in Gazebo failed more often than with three markers, and a misplaced marker was no longer rejected by the pose fit. The user chose to go back to three markers; the source was restored. Details and numbers: [10_DOCKING.md](10_DOCKING.md) sections 8.11 and 8.12.

## 8. Id scheme extended to 30 pallets (2026-12-17, approved by the user; offline-tested, not seen in Gazebo)

**Why.** The racks of `lolo_warehouse_v2.sdf` hold 14 static pallets that should all carry markers, and the old scheme had only 10 pallet numbers (0 to 9; 9 is the charger).

| | Before | Now |
|---|---|---|
| Centre marker (viewer sees) | n | n |
| Left marker | n + 10 | **n + 30** |
| Right marker | n + 20 | **n + 60** |
| Pallet numbers | 0 to 9 | **0 to 29** (`ID_STEP` 30 in `lolo_perception/detector.py`) |
| Ignored by the detector | ids of 30 and above | **ids of 90 and above** |

Dictionary `DICT_4X4_100` has 100 ids, so pallet 29 uses 29, 59 and 89 (the last allowed).

**Pallet numbers in use [V: generator and world files]**

| Numbers | Where | Model |
|---|---|---|
| 0 to 8 | the dev-world pallets (table in section 2) and, in `lolo_warehouse_v2.sdf`, 0 to 6 on the IN and S spots | `pallet_aruco_0` to `pallet_aruco_8` |
| 9 | charging station (ids 9, 39, 69) | `charging_station_aruco_9` |
| 10 to 23 | the 14 static rack pallets of the v2 world | `pallet_aruco_10` to `pallet_aruco_23` |
| 24 to 29 | free | |

**Effects**
- Every marker model was regenerated (`tools/generate_marker_pallets.py`), so **the marker patterns on pallets 0 to 8 and the charger changed in all worlds**. Earlier results that name marker ids (sections 5 and 6, and [10_DOCKING.md](10_DOCKING.md)) refer to the old patterns.
- Pallet numbers (`target_marker_id`, the `id` of a dock) are unchanged; a dock id of "18" meant pallet 8 before and now means pallet 18.
- **False ids are more likely.** Before, ids of 30 and above were dropped to hide a misreading of the white plate. Now ids up to 89 pass. In the offline test with noise, a render of pallet 7 at 2.0 m returned a stray id 69 (4 of the 72 pose cases). A lone stray id does not make a pallet pose (a pose needs at least 2 consistent markers), and a lone id adds at most 1 to a marker count, while docking needs 3. Not checked in Gazebo.

**Offline result (2026-12-17) [V, run by me]:** `pytest src/lolo_perception/test src/lolo_docking/test`: 164 passed. The 14 rack pallets (numbers 10 to 23) were each rendered on both faces at 1.5 m and all three ids were detected. The perception test now requires the three correct ids and a correct pose, and no other pallet (it used to require exactly the three ids). The old scheme passed all 73 perception tests before the change.

**Not tested:** Gazebo detection of the new patterns, the docking approach with them, the rack pallets seen from the aisle at lift height.
