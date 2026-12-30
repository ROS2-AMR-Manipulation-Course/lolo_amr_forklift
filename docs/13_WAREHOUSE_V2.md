# 13. Warehouse v2 (smart warehouse, two robots)

**Status (2026-12-17):** layout approved. **W1 (static world) approved, built and tested.** Marker pallets on the floor spots and in the racks added (section 6, not yet seen in Gazebo). Level-1 rack picks and level-1 rack drops added in the dock database and the five level-1 pallets made movable (section 7, not yet seen in Gazebo). Roof, 6 m walls and a dark interior added (section 8, 2026-12-22, generated and checked in the file, not yet seen in Gazebo). W2–W6 are proposed, not approved.

## 1. Approved layout

![Warehouse v2 layout, draft v2](images/warehouse_v2_layout_draft.png)

| Item | Value (all ESTIMATED design values) |
|---|---|
| Size | 40 × 30 m (old: 24 × 18 m); wall height 6.0 m since 2026-12-22 (section 8) |
| Outer roads | 3.5 m, one-way ring, counter-clockwise |
| Centre road | 4.5 m, two-way |
| Racks | Blocks A (west) and B (east), 4 rows each; rows 2 and 3 back to back |
| Aisles | About 4.5 m |
| East side | Inbound IN1–IN4, outbound OUT1–OUT4, dock doors |
| West side | Staging S1–S3, chargers 1 and 2, parking |
| Moving obstacles | D1–D3 workers, D4 cart |

Difference from the drawing: a rack row will be two existing rack modules (`RACK_W` 2.56 m, so 5.12 m), not 5.75 m [V: `tools/generate_warehouse.py`].

## 2. Build stages

Each stage needs its own approval. The next one starts after the previous one is verified.

| Stage | Work | Files | Done when |
|---|---|---|---|
| **W1 Static world** | Walls, floor, road markings, racks, columns, zones, charger posts. No moving objects, no marker pallets | New `lolo_gazebo/tools/generate_warehouse_v2.py` (reuses the helpers of `generate_warehouse.py`) and `worlds/lolo_warehouse_v2.sdf`; `CMakeLists.txt` only if a new model is needed | World loads; robot spawns at charger 1; lidar publishes; real-time factor recorded |
| **W2 Map and navigation** | SLAM map (user drives), localisation, Nav2 goals on roads and into aisles | `lolo_slam/maps/warehouse_v2_sim.*`; spawn and map origin handling in `lolo_bringup` | Goals to each zone succeed; results recorded |
| **W3 Docking and missions** | Pallets with markers on IN and S spots, drop positions, charger 1, task manager mission | `dock_database.yaml`, `sim_charger.py` (charger pose becomes a parameter), tests, docs 10 and 12 | One pick, one drop, one charge and one mission succeed |
| **W4 Moving obstacles** | D1–D4 | World generator; possibly costmap settings | Each obstacle seen in `/scan` and the costmap; robot behaviour recorded |
| **W5 Lanes** | Keep-right and one-way rules | Navigation config (method TBD) | Robot follows the ring direction on test goals |
| **W6 Second robot** | Namespaces, second spawn, charger 2, task sharing | See [MULTI_ROBOT_NAMESPACE_ARCHITECTURE.md](MULTI_ROBOT_NAMESPACE_ARCHITECTURE.md) | Separate design and approval first |

The old worlds and their generator stay unchanged in W1 and W2.

## 3. Decisions and risks

| Topic | Recommendation [R] | Reason / risk |
|---|---|---|
| Dock database | Replace the dev-world positions with v2 positions in the one file, at W3 | Keeps one file. **Pick, drop and charge then stop working in the old dev world** |
| Marker ids | Pallets 0–6 on IN1–IN4 and S1–S3; charger 9 | Existing models; no new markers needed |
| Moving obstacles | Models with collision shapes moved along fixed paths, rather than Gazebo `<actor>` | An actor has no collision. Either way, lidar detection must be tested |
| Lanes | Decide at W5 | Painted lines do nothing for Nav2. A keep-out mask separates areas but does not by itself set a direction. Route-server availability on Jazzy: TBD |
| Performance | Measure at W1 and W4 | A larger world, two robots and moving objects may slow the simulation |
| Safety | Simulation only | Stopping for a moving worker is a test result, not a safety function |

## 4. Testing and validation

### W1 static world (2026-12-16)

Files: new `lolo_gazebo/tools/generate_warehouse_v2.py` and `worlds/lolo_warehouse_v2.sdf`; no other source file changed [V: compared with a copy taken before]. `lolo_gazebo` built.

![World v2 from above](images/warehouse_v2_world_w1.png)

Headless test (domain 94): `bringup.launch.py world:=lolo_warehouse_v2.sdf x:=0.0 y:=0.0 mode:=mapping gui:=false rviz:=false teleop:=false`.

| Check | Result [V] |
|---|---|
| Robot spawn | At (-18.29, -5.0), in front of charger 1; controllers activated |
| `/scan` | 10 Hz (sim time), 720 beams, 657 hits, 1.93–29.84 m |
| `/map` (SLAM) | Publishes; robot not driven, so no usable map yet |
| Real-time factor | About 1.0, **headless, no Nav2, no perception** |

Not tested: Gazebo window, RViz, driving, navigation, docking.

In this world there are no moving obstacles and no marker pallets yet; the rack cargo is static. Differences from the drawing: rack rows are 5.12 m; some decoration (pallet stacks, pallet jack, hand cart) is along the north wall. The launch still defaults to the old world, its spawn pose and its map, so pass `world:=`, `x:=` and `y:=`. The test above used the world **before** the shift in section 5; its spawn pose (-18.29, -5.0) is now (0, 0).

## 5. Home position at world zero (2026-12-17)

The whole world was shifted by (+18.29, +5.0) m so that the home position in front of charger 1 is the world origin (0, 0). Before, it was (-18.29, -5.0). Layout, sizes and the arrangement inside the building are unchanged.

| Item | Before | Now |
|---|---|---|
| Home (spawn, tail-first in front of charger 1) | (-18.29, -5.0) | **(0, 0), yaw 0** |
| Charger 1 post | (-19.75, -5.0) | (-1.46, 0) |
| Charger 2 post | (-19.75, -8.2) | (-1.46, -3.2) |
| Building (walls, inside) | x -20 to 20, y -15 to 15 | x -1.71 to 38.29, y -10 to 20 |

- **Where:** `shift_to_home()` in `lolo_gazebo/tools/generate_warehouse_v2.py` applies the shift to the generated `worlds/lolo_warehouse_v2.sdf`. `HOME` and `CHARGERS` in that file still hold the design values before the shift. Regenerate with `python3 -B tools/generate_warehouse_v2.py`. All values are ESTIMATED simulation choices.
- **Checked [V]:** all 67 lights, models and includes moved by exactly (+18.29, +5.0), and `gz sdf -k` reports the file valid (with the package `models` folder on `SDF_PATH`).
- **Not tested by me:** Gazebo window, spawn, scan, navigation, docking. Mapping and a first navigation run were done by the user (below), without logs.
- **Spawn:** since 2026-12-21 the bringup takes the home position from the world name (see below), so no `x:=0.0 y:=0.0` is needed. The old launch default (-9.75, -6.75) is outside the building walls.
- **Map, remade from (0, 0) (2026-12-17):** the user mapped again with the robot spawned at (0, 0) and saved `lolo_slam/maps/warehouse_v2_sim.{yaml,pgm}`. Measured from the files [V]: 1113 x 825 cells at 0.05 m, `origin: [-9.751, -16.454, 0]`, and the wall lines lie at x -1.80 to 38.40, y -10.05 to 20.10 **in the map frame**. The shifted world has its walls at x -1.71 to 38.29, y -10 to 20, so the `map` frame and the `world` frame are the same (agreement about 0.1 m, the wall thickness). The old map made at (-18.29, -5.0) was overwritten.
- **Use with navigation (updated 2026-12-21):** `bringup.launch.py` now has a table of worlds ([11_BRINGUP.md](11_BRINGUP.md)): `lolo_warehouse_v2.sdf` is the **default world**, its home position and map origin are (0, 0), and its map is `warehouse_v2_sim.yaml`. So the whole command is below. Checked by a script only, the launch itself was not run; it needs `colcon build --symlink-install --packages-select lolo_bringup lolo_slam`. Before, the AMCL start pose came from the dev-world origin and you had to pass the pose and the map.

```bash
ros2 launch lolo_bringup bringup.launch.py task_manager:=false       # navigation, docking, lift; add docking:=false for navigation only
```

  The dev world needs `world:=lolo_warehouse_dev.sdf`. `target_marker_id` is no longer a bringup argument.
- **Navigation:** the user recorded a navigation run in this world with DWB on 2026-12-17 (video, not part of the workspace). It was reviewed by eye only; there are no logs, so there is no verified result yet. Controller findings and tuning are in [08_NAVIGATION.md](08_NAVIGATION.md) section 11.
- **Other files that still use old v2 numbers:** none found in source files except this document. The dock database still holds old dev-world positions (W3).

## 6. Marker pallets on IN and S spots and in the racks (2026-12-17)

Seven movable ArUco pallets on the floor spots and 14 static ones in the racks were added to the world (the pallet part of stage W3; the rest of W3 is not done). Each is the existing model `pallet_aruco_<id>` (made by `tools/generate_marker_pallets.py`, three markers per fork entry face, both x faces) [V: model files exist for ids 0 to 8].

| Spot | Model | ArUco id | World position (x, y) | Class |
|---|---|---|---|---|
| IN1 | `pallet_aruco_0` | 0 | (36.89, 14.3) | ESTIMATED design value |
| IN2 | `pallet_aruco_1` | 1 | (36.89, 12.4) | ESTIMATED |
| IN3 | `pallet_aruco_2` | 2 | (36.89, 10.5) | ESTIMATED |
| IN4 | `pallet_aruco_3` | 3 | (36.89, 8.6) | ESTIMATED |
| S1 | `pallet_aruco_4` | 4 | (0.09, 13.8) | ESTIMATED |
| S2 | `pallet_aruco_5` | 5 | (0.09, 11.6) | ESTIMATED |
| S3 | `pallet_aruco_6` | 6 | (0.09, 9.4) | ESTIMATED |

- **Placement:** pallet centre at the centre of each painted spot (`SPOTS` in the generator, plus the shift of section 5), z = 0.002 m, yaw 0 (long side along x), as the dock pallets of the old world. The pallet is 1.2 x 0.88 m, the spot outline 1.3 x 0.9 m.
- **Movable:** `<static>false</static>`, so the forks can lift them. The mass is the model's test mass (20 kg empty, 50 kg loaded), not a load capacity.
- **Ids:** pallet numbers 0 to 6 as in the plan of section 3. Numbers 7 and 8 are free; 9 is charger 1; 10 to 23 are the rack pallets (below); 24 to 29 are free. A pallet n carries markers n, n + 30 and n + 60 (scheme extended on 2026-12-17, see [09_PERCEPTION.md](09_PERCEPTION.md) section 8).
- **Where:** `MARKER_PALLETS`, `marker_pallets()` and `RACK_FIRST_ID` in `lolo_gazebo/tools/generate_warehouse_v2.py`; regenerate with `python3 -B tools/generate_warehouse_v2.py`.

### Rack pallets (pallet numbers 10 to 23)

The 14 static cargo pallets of the racks (`LOADS` in the generator) became `pallet_aruco_10` to `pallet_aruco_23`, in the order of `LOADS`: A11W_L0 = 10 up to B42E_L0 = 23 (names `cargo_<block><row><module><W|E>_L<level>` are unchanged). They keep the old rack positions (yaw 90 deg, entry faces toward the aisles) and stay `<static>true</static>`, so they cannot be lifted. The models are loaded 50 kg pallets with markers on both entry faces (`generate_marker_pallets.py`, `RACK_MARKER_IDS`).

**Side effects of this change.** The id scheme change regenerated all marker models, including the charger and the dev-world pallets; `lolo_gazebo/CMakeLists.txt` now installs `pallet_aruco_10` to `_23`; `lolo_perception` (`ID_STEP` 30) and `lolo_docking` (`SLOT_STEP` 30) changed; see [10_DOCKING.md](10_DOCKING.md) section 12.
- **Checked [V]:** the world passes `gz sdf -k` (with the package `models` folder on `SDF_PATH`); the 7 floor poses are the spot centres plus the shift; the 14 rack pallets sit at the old cargo poses; 164 unit tests of `lolo_perception` and `lolo_docking` pass; the rack models were detected offline on both faces at 1.5 m.
- **Not tested:** Gazebo window (pallets stand on the floor and in the racks, markers face the aisles), marker detection from the camera in Gazebo, lifting, the effect on `/scan` and AMCL. The rack pallets are 0.88 m wide (widened marker model) instead of 0.8 m: the clearance to the rack posts was only checked by calculation (two pallets at +-0.6 m in a 2.56 m bay).
- **Still open for W3:** the dock database now has v2 entries (section 7), none of them driven yet. Documents 10 (section 12) and 12 (dock names, charger list) follow. The saved v2 map was made before the pallets existed; Nav2 will see them in its costmaps, and AMCL may match slightly worse near them. Remap if drift appears.

## 7. Dock database for the v2 world (2026-12-17)

`lolo_docking/config/dock_database.yaml` now holds docks for this world; the old dev-world entries stay in the same file under their own heading (tests and the old world use them). The old recommendation "replace the dev-world positions" (section 3) was **not** followed, because the unit tests read those entries. Full table, rules and checks: [10_DOCKING.md](10_DOCKING.md) section 12.2.

| Group | Docks | Class |
|---|---|---|
| Charging stations (nose-first only; the tail-first docks were removed 2026-12-17) | charger 1 (`charging_station_front`, unchanged: it is at home in both worlds); charger 2 (`charging_station_2_front`, new, no simulated charging signal yet) | ESTIMATED, not tested |
| Pick, floor pallets | `pick_IN1` to `pick_IN4` (pallets 0 to 3), `pick_S1` to `pick_S3` (pallets 4 to 6) | ESTIMATED |
| Pick, rack pallets | `pick_A11W_L0`, `pick_A22W_L0`, `pick_A42E_L0`, `pick_B11E_L0`, `pick_B31W_L0`, `pick_B42E_L0` (pallets 10, 13, 16, 17, 20, 23: floor level); `pick_A12E_L1`, `pick_A21E_L1`, `pick_A41W_L1`, `pick_B22E_L1`, `pick_B32W_L1` (pallets 11, 12, 15, 19, 21: level 1, forks raised) | ESTIMATED |
| Drops (11) | `drop_rack_A41W`, `_A41E`, `_B41W`, `_B41E` (row 4, floor level); `drop_rack_A41E_L1`, `drop_rack_B41W_L1`, `drop_rack_B41E_L1` (row 4, **level 1**, beam 1.40 m, added 2026-12-21, see [10_DOCKING.md](10_DOCKING.md) section 16); `drop_OUT1` to `drop_OUT4` | ESTIMATED |

- **Interpretation to confirm:** "rack 4" = four empty floor slots of row 4 (two in block A, two in block B); "out rack 4" = the four outbound spots.
- **Level-1 rack picks (2026-12-18):** `pick_A12E_L1`, `pick_A21E_L1`, `pick_A41W_L1`, `pick_B22E_L1`, `pick_B32W_L1` (pallets 11, 12, 15, 19, 21; beam 1.40 m; `beam_height: 1.40`, `lift: 1.55`). The forks are raised to 1.465 m before docking and lowered to 0.15 m after the pull-out. The world now makes these five pallets movable (`MOVABLE_LEVELS` in `generate_warehouse_v2.py`; the other rack pallets stay static). ESTIMATED, unit-tested only; **not seen in Gazebo**: first check that the pallets stay on the beams. Details and the P6 test stages: [10_DOCKING.md](10_DOCKING.md) section 13.
- **Level-1 rack drops (2026-12-21):** `drop_rack_A41E_L1`, `drop_rack_B41W_L1`, `drop_rack_B41E_L1` (row 4, level 1, beam 1.40 m, from the north aisle, same poses as the floor drops of row 4). The workflow raises the carried pallet to 1.55 m at the staging pose, docks, sets the pallet on the beam (forks at 1.465 m), drives out 1.15 m and lowers the forks to 0.045 m. Slot A41W at level 1 holds pallet 15. No placement check (`drop_check_placement: false`). ESTIMATED, unit-tested only (176 tests); **not run in Gazebo**. Details and risks: [10_DOCKING.md](10_DOCKING.md) section 16.
- **Left out:** pick entries for the 3 pallets at rack level 2 (14, 18, 22; beam 2.70 m is above the 2.045 m lift reach).
- **Checked [V]:** all docks load; footprint at every pick pose, staging pose and OUT drop is free on the new v2 map. **Not tested:** any docking in Gazebo, the rack drops at the final pose, fork entry into rack pallets.
- **Launch:** `/dock_pallet` and `/charge_dock` now set the ArUco target themselves, so no `target_marker_id:=` is needed (10_DOCKING.md section 12.3). Example: `ros2 action send_goal /dock_pallet lolo_interfaces/action/DockPallet "{dock_id: pick_S3}" --feedback`.
- **Open for stage W3:** task manager dock names and charger list; `sim_charger.py` pose for charger 2; first Gazebo run of each entry.

## 8. Roof, wall height and dark lighting (2026-12-22)

Requested by the user: close the top of the warehouse with a roof and make the lighting dark. Changed only in `tools/generate_warehouse_v2.py`; `worlds/lolo_warehouse_v2.sdf` was regenerated from it (do not edit the SDF by hand). The old-world generator `generate_warehouse.py` and its worlds are unchanged.

| Item | Before | After | Class |
|---|---|---|---|
| Wall height | 3.0 m (`WALL_H`) | 6.0 m, set as `gw.WALL_H = 6.0` in the v2 `main()` only | ESTIMATED, real building height TBD |
| Roof | none | model `warehouse_roof`, one box 40.4 × 30.4 × 0.1 m, centre z = 6.05 m, static, visual and collision, grey | ESTIMATED |
| Point lamps (6) | z = 3.8 m, diffuse 0.25 | z = 5.5 m (under the roof), diffuse 1.0 1.0 0.92 and `<intensity>` 1.5 (about 3 × the first dark setting of 0.5, same day), range 18 m unchanged | ESTIMATED |
| Ambient | 0.50 | 0.30 0.30 0.36 (3 × the first dark setting of 0.10) | ESTIMATED |
| Background | 0.70 0.72 0.75 | 0.02 0.02 0.03 | ESTIMATED |
| Sun / fill diffuse | 0.70 / 0.30 | 0.09 / 0.06 (3 × the first dark setting; shadows are off, so they would light the room through the roof) | ESTIMATED |

**Why 6 m:** the racks are 3.0 m high (`RACK_H`), so a roof on the old 3 m walls would touch the rack tops. 6 m leaves 3 m above the racks and above the 2.045 m lift reach. Alternatives were 4.5 m (1.5 m above the racks, tight) and 8–10 m (high-bay look, but the robot looks small). No real building height is known.

**Checked [V], from the generated file:** the roof model, wall top at z = 6 and the lamp poses are present; the new world file parses as XML. **Not tested:** the world in Gazebo, how dark it looks, and camera / ArUco detection in the dark.

**Risks and open points**
- The roof has collision, so a 3D lidar or depth camera sees it; a 2D lidar at low height does not [A]. The saved v2 map should not change, but remake it if scan matching drifts.
- Camera-based work (ArUco docking) may get worse in the dark. If detection fails, raise the lamp diffuse or the ambient before touching the marker code.
- Lighting was raised 3× on 2026-12-22 at the user's request after the first dark setting. A first try with lamp diffuse 1.5 was **rejected by Gazebo** (`Error Code 34: The value <diffuse>1.5 1.5 1.38 1</diffuse> is invalid`: colour components must be 0 to 1, user log 2026-12-22), so the extra brightness now comes from the lamp `<intensity>` element (`gz sdf -k` reports the world without its model includes as valid [V]; the brightness in Gazebo is not seen yet). Raise the lamp count or brightness if the aisles are too dark for the rack pallet picks.
- The dock database, the map and the spawn pose are unaffected (no x/y positions changed).
- A copy of the files from before this change is in the session scratchpad only; it is not kept in the project.
