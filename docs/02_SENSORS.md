# Step 05A and 06C: Sensors (integration design and simulation)

| Item | Value |
|---|---|
| Date | 2026-12-03 (consolidation) |
| Consolidates | `SENSOR_INTEGRATION_DESIGN.md`, `STEP_05A_IMPLEMENTATION_REPORT.md`, `SENSOR_SIMULATION_DESIGN.md`, `SENSOR_TOPIC_MAPPING.md`, `SENSOR_SIMULATION_VALIDATION.md` (superseded by this file) |
| Status | Each part keeps its own status and date. **Statuses were not updated:** some parts predate later work (see the table below) |
| Related | [Project overview](PROJECT_OVERVIEW.md), [System architecture](SYSTEM_ARCHITECTURE.md) |

This file merges closely related documents into one (documentation rule of 2026-12-03). Each part is the original document unchanged except for heading levels (one level deeper) and links (rewritten to this file). No measured value, status or source tag was edited.

| Part | Original file | Title | Status line of that part |
|---|---|---|---|
| [1](#part-1-sensor-integration-design-step-05a) | `SENSOR_INTEGRATION_DESIGN.md` | Sensor Integration Design (Step 05A) | **A1–A6 approved and implemented, 2026-11-30.** Sensor identities and poses stay provisional. Results: `02_SENSORS.md`. Wording such as "proposed" below describes the design as approved |
| [2](#part-2-step-05a-implementation-report-sensor-frames) | `STEP_05A_IMPLEMENTATION_REPORT.md` | Step 05A Implementation Report: Sensor Frames | Implemented; **awaiting user review** |
| [3](#part-3-step-06c-sensor-simulation-design) | `SENSOR_SIMULATION_DESIGN.md` | Step 06C: Sensor Simulation Design | **Approved on 2026-12-01 (06B accepted, S2–S7) and implemented.** Sections 1–8 are the proposal as approved; §9 records what differs. Results: [validation](#part-5-step-06c-sensor-simulation-validation) |
| [4](#part-4-step-06c-sensor-topic-mapping) | `SENSOR_TOPIC_MAPPING.md` | Step 06C: Sensor Topic Mapping | **Implemented.** Topic names, types, frames and rates checked at run time ([validation](#part-5-step-06c-sensor-simulation-validation) T1–T3) |
| [5](#part-5-step-06c-sensor-simulation-validation) | `SENSOR_SIMULATION_VALIDATION.md` | Step 06C: Sensor Simulation Validation | **Run. One acceptance test fails (I2 forward acceleration), and the `full` speed target is missed in the large warehouse. Awaiting your review** |

## Part 1: Sensor Integration Design (Step 05A)

| Item | Value |
|---|---|
| Date | 2026-11-30 |
| Status | **A1–A6 approved and implemented, 2026-11-30.** Sensor identities and poses stay provisional. Results: `02_SENSORS.md`. Wording such as "proposed" below describes the design as approved |
| Scope | Sensor architecture, CAD evidence and mounting poses for `lolo_description` |
| Not included | Gazebo plugins, sensor data, drivers, Step 06 |

The Step 05A brief names the workspace `lolo_arm_forklift`. That folder does not exist; this design uses `lolo_amr_forklift`.

### Classification used here

| Class | Meaning in this document |
|---|---|
| CONFIRMED | Read directly from a project CAD or drawing file. It confirms that **geometry exists**, never which hardware it is |
| ESTIMATED | Calculated from CAD geometry, for example a centre or a face angle |
| PROVISIONAL | An assumption used for design until someone confirms it |
| UNKNOWN | No usable evidence |

**No sensor identity on the LOLO robot is CONFIRMED.** No drawing or file name identifies a sensor (text search of the seven drawing PDFs, and visual review of the Body and fork-carriage drawings).

### 1. Reeman reference analysis

#### 1.1 Sources

| ID | Source | Limit |
|---|---|---|
| W1 | [Rhinoceros product page](https://reemanbot.com/products/rhinoceros-autonomous-forklift), read 2026-11-30 through a page-fetch tool. Only model code shown: RBOT30F | Marketing page |
| W2 | [Stackman 1200 product page](https://reemanbot.com/products/stackman-1200-autonomous-forklift), same date and method | A different product (1200 kg; W1 states 1500 kg) |
| I1 | `docs/images/robot_real/robot_component.png`, supplied by the user, Reeman branding | Appears to be a different model: its forks and mast differ from the LOLO CAD |
| T1 | Sensor table pasted by the user | No source link; OEM part numbers "Not publicly disclosed" |
| R1 | `docs/images/robot_real/L1.png`–`L14.png`, renders of the robot | Appearance only |
| C1 | LOLO STL meshes and drawing PDFs | Geometry only |

#### 1.2 What each source states

| Subsystem | W1 (RBOT30F) | W2 (Stackman 1200) | I1 | T1 |
|---|---|---|---|---|
| Navigation LiDAR | "60m Single-line Laser Radar" | 60 m single-line | "60m LIDAR", top | 1 × 60 m, top |
| Body LiDAR | "laser radar" for avoidance; **no count** | ×3, 20 m (also "3D LiDAR … 270°", inconsistent) | Two low corner lasers | Up to 3, "depending on RBOT30F hardware revision" |
| 3D cameras | "3D cameras"; **no count** | "Dual 3D cameras"; spec table lists one pallet recognition camera, IP65, 8 m | "3D Visual Pallet Recognition" between forks | 2, avoidance and pallet recognition |
| ToF | Not mentioned | "dual TOF laser sensors"; spec row reads "×25 m", probably ×2, 5 m | Not labelled | Yes; no count |
| Ultrasonic | Not mentioned | Not mentioned | Not labelled | Yes; no count |
| Fork-tip protection | Not mentioned | Not mentioned | Fork-tip laser and impact protection | Not listed |
| Safety bumper | Not mentioned | "bumper sensors" | "safety contact" | Touch edge / bumper |
| Pallet-in-place | Not mentioned | Not mentioned (ToF is said to help pallet recognition) | "Pallet in place detection" | Not listed |
| Other | — | "Pull-wire Sensor", 3 m, purpose not stated | Charging contacts, E-stops, switches, display | — |
| IMU, encoders | Not mentioned | Not mentioned | Not labelled | Not listed |

#### 1.3 Findings

1. **T1 is not supported by W1 as an RBOT30F specification.** W1 gives no count for body LiDARs or 3D cameras and does not mention ToF, ultrasonic or a safety edge. W1 does not mention "up to 3 units" or hardware revisions. Several T1 entries resemble W2.
2. **Ultrasonic sensors** appear only in T1. Neither web page mentions them.
3. **Fork-tip lasers** appear only in I1.
4. Per `CLAUDE.md`, no Reeman range, quantity or accuracy value becomes a LOLO value. These sources only help to interpret LOLO CAD geometry.

### 2. Sensor subsystem architecture

```mermaid
flowchart LR
    subgraph Body["On base_link (stationary)"]
        NAV["A. Navigation LiDAR (1)"]
        PRO["B. Corner LiDARs (2 mounts found)"]
        SIDE["Side devices (4, type UNKNOWN)"]
        TOP["Tilted mast-top unit (1, type UNKNOWN)"]
        BMP["G. Safety contact edge (1)"]
    end
    subgraph Fork["On fork_carriage_link (moves)"]
        CAM["C. Fork-centre 3D camera (1)"]
        PIP["Pallet-in-place flap (signal, no frame)"]
    end
    NONE["No CAD location: third LiDAR, ultrasonic, fork-tip laser, IMU"]
```

Rules:
- Every installed sensor gets a **mounting link** (where it is bolted) and a **sensor frame** (where it measures). Both use fixed joints.
- A link is instantiated only for an approved sensor. Other types get a **reusable Xacro macro with no instance**, so the model can accommodate them without inventing hardware.
- The URDF publishes no data. `robot_state_publisher` is the only publisher of these transforms.

### 3. Sensor quantity and placement

| Subsystem | Reference | Evidence on LOLO | Proposed now | Quantity class |
|---|---|---|---|---|
| A. Navigation LiDAR | 1 | Cylinder at mast top | **1** | PROVISIONAL |
| B. Body LiDAR | Up to 3 | Two mirrored corner mounts. No third matching mount seen in the views checked (not an exhaustive search) | **2** | PROVISIONAL |
| C. 3D cameras | 2 | Fork-centre faceplate. Second unit not identified | **1** | PROVISIONAL |
| D. ToF | W2: probably 2 | No identified location. Side devices are possible | **0** | UNKNOWN |
| E. Ultrasonic | "Multiple" (brief, T1) | No identified location. Side devices are possible | **0** | UNKNOWN |
| F. Fork-tip laser | 2 (I1) | **None seen**: tines end in solid tapers in the CAD views and renders | **0** | UNKNOWN |
| G. Safety contact edge | 1 | Curved strip round the drive end | **1** | PROVISIONAL |

**Do the cameras also recognize pallets?** I1 shows pallet recognition at the fork-centre position, and T1 gives both cameras both roles. The fork-centre unit faces the pallet, so a pallet-recognition role is plausible (PROVISIONAL). No separate pallet camera is proposed. It faces only the fork direction, so it cannot cover obstacles in other directions.

**Second 3D camera:** the only candidate noticed is the tilted unit under the top LiDAR (MT). It could also be a floor warning spotlight: a finned housing with a downward-facing window. It faces the drive end and downward. Identity UNKNOWN.

**Side devices (SD):** each has one round window of roughly 20–25 mm by eye. This does not resemble a two-lens 3D camera in these views. ToF, ultrasonic, photoelectric sensor or lamp are all possible.

### 4. CAD evidence and mounting positions

#### 4.1 Conventions

- Positions are in **metres in `base_link`**, with the mast and forks at the exported (lowest) pose. `base_link` is the CAD origin: millimetres ÷ 1000.
- +X points to the drive-wheel end ("front"), +Y is left, +Z is up. Height above ground = Z + 0.10635.
- RPY is the direction the **sensor frame +X axis** faces, in radians. Positive pitch tilts downward.

#### 4.2 Evidence

| ID | CAD evidence | Drawing evidence |
|---|---|---|
| NAV | Separate Body mesh body, x 206.1…271.1, y ±32.5, z 1738.3…1782.2 mm. About 42 mm square middle section in a Ø65 envelope | Shown at the mast top in the Body drawing; not labelled or dimensioned |
| PL | At x 976, y ±327 mm: square flanges turned 45° with four holes; seat faces z 73–75; upper flange from z 115. The space between is empty: no scanner body is clearly modelled | Not dimensioned. The 651 mm and 797 mm dimensions in the top view match the **castor** positions, not these mounts |
| FC | Faceplate at x −189.5, y ±45.5, z 142…203 mm, facing −X, with round and slot openings; housing about 48 mm deep behind it | Fork drawing side view; not labelled |
| MT | Separate mesh body, x 297.4…359.9, y ±24.2, z 1648…1704 mm; faces tilted 70° from horizontal | Shown angled in the Body side view |
| SD | Four wedge housings, mirrored left and right, 40 mm tall, reaching y ±443 mm. Window on the end facing yaw ±146° (back toward the fork end, outward) | Shown on both sides in the Body drawing |
| BMP | Separate mesh body, x 915.2…1109.1, y −459.0…454.5, z −26.2…9.8 mm | Drive-end strip; 913.49 mm overall width |
| PIP | Angled plate from about (x −180, z 93) to (x −282, z −42) mm, **89 mm beyond the fork load face** (x −194), with a small roller-like part behind it | Flap and roller visible in the fork drawing |

![Corner mounts and fork centre](images/sensors/cad_corner_mounts_fork_centre.png)

![Side devices](images/sensors/cad_side_devices.png)

![Side device end faces](images/sensors/cad_side_device_ends.png)

In these plots, colours show depth or direction only.

#### 4.3 Records for the proposed set

| Sensor ID | Type | Parent → mounting link | XYZ (m) | XYZ class | RPY (rad) | RPY class | Confidence in identity | Height above ground (m) |
|---|---|---|---|---|---|---|---|---|
| NAV | 2D navigation LiDAR | `base_link` → `lidar_nav_link` | 0.2386, 0, 1.760 | ESTIMATED | 0, 0, 0 | PROVISIONAL | Good (CAD shape, I1, W1) | 1.866 |
| PL-L | 2D protection LiDAR | `base_link` → `lidar_front_left_link` | 0.976, 0.327, 0.095 | ESTIMATED | 0, 0, 0.785 | PROVISIONAL | Good for the location (I1, CAD mount) | 0.201 |
| PL-R | 2D protection LiDAR | `base_link` → `lidar_front_right_link` | 0.976, −0.327, 0.095 | ESTIMATED | 0, 0, −0.785 | PROVISIONAL | As PL-L | 0.201 |
| FC | 3D camera | `fork_carriage_link` → `camera_fork_link` | −0.1895, 0, 0.1725 | ESTIMATED | 0, 0, 3.1416 | ESTIMATED (face normal) | Good (I1, CAD faceplate) | 0.279 (forks down) |
| BMP | Contact edge | `base_link` → `safety_bumper_link` | 0, 0, 0 (link origin; geometry keeps CAD coordinates) | PROVISIONAL | 0, 0, 0 | PROVISIONAL | Good for shape; switch function PROVISIONAL | 0.080…0.116 |

`fork_carriage_link` coincides with the CAD frame at zero lift, so the FC values are the same in both frames at that pose.

What each position means:

| ID | Point used | Missing measurements |
|---|---|---|
| NAV | Centre of the cylinder body | Model; scan-plane height; zero-angle direction; field of view; upright or inverted; range, rate, resolution |
| PL | Mount axis, middle height of the empty space (z 75–115 mm) | Model; scan-plane height; yaw and mounting direction; visible angle through the body slot; performance |
| FC | Centre of the faceplate, not an optical centre | Model; lens positions; reference imager; field of view; depth range, especially minimum; resolution |
| BMP | — | Switch type, zones, travel, trigger force, stopping distance, wiring |

#### 4.4 Recorded locations, not proposed for links yet

| ID | XYZ (m) | RPY (rad) | Height (m) | Class | Why waiting |
|---|---|---|---|---|---|
| SD upper left / right | about 0.196, ±0.425, 0.641 | 0, 0, ±2.548 | 0.747 | ESTIMATED pose, UNKNOWN type | Type unknown |
| SD lower left / right | about 0.644, ±0.425, 0.447 | 0, 0, ±2.548 | 0.554 | ESTIMATED pose, UNKNOWN type | Type unknown |
| MT | about 0.343, 0, 1.657 | 0, 1.222, 0 | 1.763 | ESTIMATED pose, UNKNOWN type | Camera or spotlight |
| Third LiDAR, ToF, ultrasonic, fork-tip laser, IMU | UNKNOWN | UNKNOWN | UNKNOWN | UNKNOWN | No CAD location |

SD positions are near the window end of each housing and are less precise than the angles.

PIP is an on/off signal in hardware. It needs no TF frame. It is part of the fixed carriage mesh, so it does not move in the model.

### 5. Sensor link and joint table (proposed)

All joints are `fixed`. "Identity" means zero offset: a placeholder for the datasheet offset (PROVISIONAL).

| Joint | Parent | Child | Origin |
|---|---|---|---|
| `lidar_nav_mount_joint` | `base_link` | `lidar_nav_link` | §4.3 NAV |
| `lidar_nav_frame_joint` | `lidar_nav_link` | `lidar_nav_frame` | Identity |
| `lidar_front_left_mount_joint` | `base_link` | `lidar_front_left_link` | §4.3 PL-L |
| `lidar_front_left_frame_joint` | `lidar_front_left_link` | `lidar_front_left_frame` | Identity |
| `lidar_front_right_mount_joint` | `base_link` | `lidar_front_right_link` | §4.3 PL-R |
| `lidar_front_right_frame_joint` | `lidar_front_right_link` | `lidar_front_right_frame` | Identity |
| `camera_fork_mount_joint` | `fork_carriage_link` | `camera_fork_link` | §4.3 FC |
| `camera_fork_optical_joint` | `camera_fork_link` | `camera_fork_optical_frame` | rpy −π/2, 0, −π/2 |
| `safety_bumper_joint` | `base_link` | `safety_bumper_link` | Identity |

Naming pattern: `<type>_<place>[_<side>]_link` and `..._frame`. Reserved for later: `camera_mast_*`, `lidar_<place>_*`, `tof_<place>[_<side>]_*`, `ultrasonic_<place>[_<side>]_*`, `fork_tip_laser_left_*`, `fork_tip_laser_right_*`.

These names replace `laser_frame`, `camera_link` and `camera_optical_frame` in the earlier architecture and description designs (see §13.3).

No inertial data is added (the model has none yet).

### 6. TF2 architecture

```mermaid
flowchart TD
    BF[base_footprint] --> BL[base_link]
    BL --> NL[lidar_nav_link] --> NF[lidar_nav_frame]
    BL --> LL[lidar_front_left_link] --> LF[lidar_front_left_frame]
    BL --> RL[lidar_front_right_link] --> RF[lidar_front_right_frame]
    BL --> SB[safety_bumper_link]
    BL --> MI[mast_inner_link] -->|prismatic| FC[fork_carriage_link]
    FC --> CL[camera_fork_link] --> CO[camera_fork_optical_frame]
```

- All sensor transforms are static and come from the URDF through `robot_state_publisher`.
- FC moves because its parent chain contains the two lift joints. No node publishes its transform separately.
- **Avoid duplicates:** Gazebo bridges must not publish these transforms. A hardware camera driver that publishes its own TF must have that disabled, or use a separate subtree below `camera_fork_link` with different frame names.
- Sensor messages must set `header.frame_id` to the sensor frame (cameras: the optical frame).

### 7. Camera optical frames

Following [REP 103](https://www.ros.org/reps/rep-0103.html):

| Frame | X | Y | Z |
|---|---|---|---|
| `camera_fork_link` | Forward (out of the lens; robot −X) | Left | Up |
| `camera_fork_optical_frame` | Right in the image | Down in the image | Forward |

The fixed rotation from link to optical frame is rpy (−π/2, 0, −π/2). Colour and depth imagers normally have separate offsets. Add frames for them only when the camera datasheet is known.

### 8. Fork-tip sensor architecture

- The model has **no separate left and right fork links**. Both tines are part of `fork_carriage_link`, which is the actual moving link. Fork-tip frames would be its children and would follow both lift stages automatically.
- Tine-width adjustment is TBD. If the real forks move sideways, new fork links are needed first; that changes the approved mechanical architecture and needs separate approval.
- No sensor opening, bracket or cable route was seen at the tips. The CAD tine is 35 mm thick at full section and thins at the tip, so a sensor may need a tine design change.
- **Proposal:** write the macro, create **no instance**. Position UNKNOWN. The existing `fork_tip_frame` is a handling reference, not a sensor frame.

### 9. Physical bumper architecture

- The contact edge is a **mechanical part**, not a range sensor.
- Its shape is already visible in the chassis mesh. `safety_bumper_link` needs no new visual.
- Today the collision shapes near it are simple chassis boxes (`end_strip` covers only the middle ±0.30 m of the end; the corners are covered by coarse skirt boxes). They do not follow the curved edge.
- **Proposal:** give the link its own collision segments following the CAD curve, and adjust the overlapping chassis boxes so the edge is the first thing touched. This changes the collision count and must be checked in RViz.
- Future simulation: SDF conversion may merge fixed-joint links into their parent and rename collisions. A contact sensor needs a stable collision name, so this must be tested, including options that preserve the fixed joint.
- A simulated or ROS-level contact signal is **not** a safety function. A real touch edge needs a safety-rated circuit that stops the robot without ROS.

### 10. Xacro organization

```text
urdf/
├── lolo.urdf.xacro           # unchanged include of sensors.xacro
├── sensors.xacro             # includes the files below and creates approved instances
└── sensors/
    ├── navigation_lidar.xacro
    ├── protection_lidar.xacro
    ├── vision_cameras.xacro
    ├── tof_sensors.xacro          # macro only
    ├── ultrasonic_sensors.xacro   # macro only
    ├── fork_tip_sensors.xacro     # macro only
    └── safety_bumper.xacro
```

- Keeping `sensors.xacro` at its current path avoids a change to the top file. The brief shows it inside `sensors/`; either works, and this is the smaller change.
- Poses become named properties with their class in a comment.
- Each macro takes `name`, `parent`, `xyz` and `rpy`. It has no default pose, so a sensor cannot appear without one.
- `CMakeLists.txt` already installs the whole `urdf` folder.

### 11. RViz visualization

- **Geometry:** where the CAD already shows a part (NAV, FC, BMP) add no new visual. No scanner body is clearly modelled at the corner mounts.
- **Optional markers:** launch argument `show_sensor_markers` (default `false`): small coloured shapes at each sensor frame, with a short arrow for its forward direction. They are markers, not sensor dimensions, and have no collision. Each needs its own link, because RViz showed one material per link in Step 05.
- **TF display:** enable the sensor frames to check positions and axes.

| Check | Expected result |
|---|---|
| `check_urdf` | One tree; the nine joints in §5 present |
| Frame positions with `tf2_echo` | Match §4.3 within rounding |
| Left and right | `+Y` is left; yaw values mirrored |
| Optical frame | Blue (Z) axis points out of the faceplate; green (Y) points down |
| Lift sliders | `camera_fork_*` rises with the forks (stage 1 plus stage 2 in independent mode; twice the stage value in linked mode). Other sensor frames do not move |
| Bumper | Collision segments follow the CAD edge |
| Regression | Existing joints and visuals unchanged |

No LaserScan, PointCloud2, image, range or contact data is produced.

### 12. Future Gazebo Harmonic integration

> **Update 2026-12-01 (Step 06C):** the three LiDARs, the RGB-D camera, the contact edge and a virtual `imu_link` are now simulated. [02_SENSORS.md](#part-3-step-06c-sensor-simulation-design) and [02_SENSORS.md](#part-4-step-06c-sensor-topic-mapping) replace this section for them. ToF, ultrasonic and fork-tip sensors are not simulated. The table below is the earlier plan.

The sensor type names and bridge message mappings below were **PROVISIONAL** when written.

| Sensor | Future output (ROS) | Candidate Gazebo approach | Frame | Topic (proposal) |
|---|---|---|---|---|
| Navigation LiDAR | `sensor_msgs/LaserScan` | `gpu_lidar`, one horizontal layer | `lidar_nav_frame` | `/scan` |
| Protection LiDARs | `LaserScan` each | `gpu_lidar` | each `..._frame` | `/scan_front_left`, `/scan_front_right` |
| 3D camera | `Image`, `CameraInfo`, depth, point cloud | `rgbd_camera` or `depth_camera` | `camera_fork_optical_frame` | `/camera_fork/...` |
| ToF | `sensor_msgs/Range` | Narrow ray sensor plus a conversion node, unless a native range output is verified | `tof_*_frame` | TBD |
| Ultrasonic | `Range` | Same approach; it does not reproduce sonar behaviour such as glass or soft surfaces | `ultrasonic_*_frame` | TBD |
| Fork-tip laser | `Range` | Same approach | `fork_tip_laser_*_frame` | TBD |
| Safety contact edge | Contact state (message TBD) | `contact` sensor on the bumper collision | `safety_bumper_link` | `/safety/bumper_contact` |

- References: [Gazebo Harmonic sensors](https://gazebosim.org/docs/harmonic/sensors/), [ros_gz bridge (jazzy branch)](https://github.com/gazebosim/ros_gz/tree/jazzy/ros_gz_bridge).
- Simulated optical-frame handling must be tested: set the message frame to the optical frame while keeping the sensor pose in the body convention.
- Performance values (range, field of view, rate, noise) come from a datasheet or an approved, labelled simulation value. The 60 m, 20 m, 8 m and 5 m figures in §1 are **not** to be used by default.
- Sensor placement inside a housing: a simulated LiDAR or camera at the centre of the CAD part may see its own visual mesh. Test minimum range, the frame offset, or visibility masking.
- Several rendering sensors add GPU load.

### 13. Unknown parameters and engineering risks

#### 13.1 Unknown

All sensor models and part numbers; installed quantities; electrical and data interfaces; range, field of view, rate, resolution and noise; scan planes, optical centres and calibration; time synchronization; side-device and mast-unit identity; IMU; encoders and fork height sensing (these normally report as joint feedback and need no sensor frame); pallet-in-place and pallet-load signals; bumper electrics; charging contact frame.

#### 13.2 Risks

| ID | Risk | Basis | Action |
|---|---|---|---|
| SR-01 | Model shows sensors the real robot does not have | No identity is confirmed; T1 differs from W1 | Approve per sensor; get a bill of materials or supplier data |
| SR-02 | No identified low-level coverage toward the **fork end**. Corner LiDARs are likely blocked by the body; FC covers only its field of view | ESTIMATED from layout | Coverage study before navigation work |
| SR-03 | A load can block FC. The camera is about 0.23 m above the fork top and 4.5 mm behind the load face. Blocking depends on pallet and load shape; very close depth may also be below the camera's minimum | ESTIMATED | Test with defined pallet and load models |
| SR-04 | The raised inner mast enters the NAV height at about 0.10–0.14 m of first-stage lift (top 1.639 m; NAV part z 1.738–1.782 m) and can mask part of the fork-end view. The carriage backrest can too at larger lifts | ESTIMATED; actual scan plane unknown | Angle filter that depends on lift position, after coverage analysis |
| SR-05 | NAV at about 1.87 m does not see low obstacles; a map made at that height differs from obstacles near the floor | ESTIMATED | Keep mapping and obstacle sensing as separate roles |
| SR-06 | Wrong yaw or inverted mounting of corner LiDARs | PROVISIONAL RPY | Measure on hardware; check with real scans |
| SR-07 | Self-hits in simulated and real scans | Sensors sit inside or near the body | Angle or box filters |
| SR-08 | Several scan sources: SLAM Toolbox normally takes one scan topic; costmaps can take several | Design | Keep `/scan` for NAV; decide merging later |
| SR-09 | Software sensing mistaken for safety protection | — | Rated safety devices and circuits are required on hardware, independent of ROS |

#### 13.3 Documents to update after approval

`docs/SYSTEM_ARCHITECTURE.md` (frame and scan topic names), `docs/01_ROBOT_DESCRIPTION.md` (§3.7, link table, TF diagram), `docs/PROJECT_OVERVIEW.md` (sensor open question), `src/lolo_description/README.md`, and a Step 05A implementation report. The colours in `tools/make_visual_meshes.py` currently treat the red NAV part as a lamp; this affects appearance only.

### Approval record

The user replied "Approve 1–5, you may edit for Step 05A." on 2026-11-30. Items 1–5 of that request correspond to A1–A5; the editing permission is A6, for Step 05A only.

#### Items

| # | Decision | Recommendation |
|---|---|---|
| A1 | Create NAV, PL-L, PL-R, FC with the poses in §4.3, labelled provisional | Approve |
| A2 | Create `safety_bumper_link` with new collision segments (§9) | Approve |
| A3 | ToF, ultrasonic, fork-tip files as macros with no instance | Approve |
| A4 | Third LiDAR, second camera (MT) and side devices wait for evidence | Approve |
| A5 | Add `show_sensor_markers` (default off) | Approve |
| A6 | Permit Claude to edit `lolo_description` and these documents for Step 05A, as an exception to `CLAUDE.md`; otherwise Claude supplies code for you to apply | Your choice |

## Part 2: Step 05A Implementation Report: Sensor Frames

| Item | Value |
|---|---|
| Date | 2026-11-30 |
| Status | Implemented; **awaiting user review** |
| Approval | "Approve 1–5, you may edit for Step 05A." A one-step exception to `CLAUDE.md`, which is unchanged |
| Design | `02_SENSORS.md` |

**No sensor identity is confirmed. Poses are estimated from CAD shapes or assumed, not calibrated.** No Gazebo plugin, sensor data or Step 06 work was added.

### 1. Implemented

| Approved item | Result |
|---|---|
| 1. Top LiDAR, two corner LiDARs, fork camera | `lidar_nav_*`, `lidar_front_left_*`, `lidar_front_right_*`, `camera_fork_link` and `camera_fork_optical_frame` |
| 2. Safety bumper | `safety_bumper_link` with 10 collision segments; no new visual |
| 3. ToF, ultrasonic, fork-tip | Macros with no instance and no default pose |
| 4. Waiting items | Third LiDAR, mast-top tilted unit, side devices, IMU: not added |
| 5. Markers | `show_sensor_markers`, default `false` |

### 2. File changes (`src/lolo_description`)

| File | Change |
|---|---|
| `urdf/sensors.xacro` | Common macros, includes, five approved instances (four sensors and the bumper) |
| `urdf/sensors/` (new, 7 files) | One module per sensor type and the bumper |
| `urdf/chassis.xacro` | Collision shapes near the drive end only: stepped back inside the bumper outline. The two `end_strip` shapes and `end_centre` were replaced by the bumper segments and a smaller `end_plate`; the enclosure is now four boxes |
| `urdf/materials.xacro`, `urdf/lolo.urdf.xacro` | Marker colours, `show_sensor_markers` argument |
| `launch/display.launch.py` | New argument; the wheel-marker description now says white |
| `rviz/display.rviz` | **Sensor frames** display (off by default) with a name filter |
| `tools/make_visual_meshes.py` | One comment; meshes not regenerated |
| `README.md` | Sensor frames and argument |

Documents: this report (new); notes in `02_SENSORS.md`, `SYSTEM_ARCHITECTURE.md`, `01_ROBOT_DESCRIPTION.md` and `PROJECT_OVERVIEW.md`; images in `images/sensors/`.

### 3. Validation

The static checks compared the new Xacro output with a copy taken before the change. The RViz filter was changed after them; it does not affect the URDF.

| Check | Result |
|---|---|
| Build (`colcon build --packages-select lolo_description --symlink-install`) | Succeeds |
| `check_urdf`: defaults, launch settings, markers, linked lift, see-through | All pass |
| Existing joints | None removed or changed (defaults and launch settings) |
| Existing links | Only `base_link` changed (collision shapes) |
| Visuals with markers off | Identical |
| Added with launch settings | 9 joints, 9 links, as designed |
| Collision shapes | 69 → 81 |
| Frame poses (computed from the URDF) | Match design §4.3; left and right mirrored |
| Optical frame axes at zero lift | Z toward robot −X, Y down, X toward +Y |
| Lift, computed, independent (0.3 + 0.2 m) | Camera and `fork_tip_frame` rise 0.5 m; top LiDAR, left corner LiDAR and bumper do not move |
| Lift, computed, linked (stage 0.3 m) | Camera and fork tip rise 0.6 m |
| Live TF (`tf2_echo`, independent) | Camera z 0.172 → 0.672 m; top LiDAR stays at 1.760 m |
| `ros2 launch ... show_sensor_markers:=true gui:=false` | Nodes started. On timed shutdown the log reports `joint_state_publisher` exit code −2 (interrupt signal) |
| RViz logs for the later direct-node runs | No errors or warnings |
| Base-link collision box corners beyond the bumper outline | None |
| Other CAD chassis vertices beyond the outline, x > 0.915 m | None |
| CAD originals | No file modified after 2026-11-28 (date check; no checksum comparison) |

Not tested: the slider window with the new model, Gazebo, contact behaviour, any sensor data, hardware.

![Sensor frames](images/sensors/rviz_sensor_frames.png)

![Sensor markers: green top LiDAR, blue corner LiDARs](images/sensors/rviz_sensor_markers.png)

![Camera frame with lift 0.3 + 0.2 m](images/sensors/rviz_lifted_camera.png)

![Bumper collision plan view, before and after](images/sensors/bumper_collision_plan.png)

The plan view is drawn from the URDF with a script, not captured from RViz.

### 4. Known limits

- The bumper segments are straight chords. Some CAD strip points lie up to 3.5 mm outside the drawn outline.
- The first segment (right side) overlaps `side_beam_right` slightly near x = 0.915 m. Both are rigidly attached to the chassis; check it when contact sensing is simulated.
- The rounded drive-end corners of the chassis are stepped boxes, which leave small parts of the CAD corners uncovered.
- Marker balls can be hidden inside CAD parts; the bars show direction. Markers are not sensor sizes.
- The corner LiDAR frames sit inside the body slot. Visibility angles are not analyzed.
- Risks SR-01 to SR-09 in the design remain open.

### 5. Test incidents

| Incident | Detail |
|---|---|
| Another project's window captured | The screenshot script took the first RViz window it found, so two captures showed another running project's window (a robot arm). Both image files were deleted and were not copied into the workspace. The script now matches the test configuration name |
| Other ROS processes | A `robot_state_publisher` from another project (domain 22) was running. It was identified and left alone. LOLO tests used domain 41, localhost, after an empty-domain check |
| RViz frame filter | The first saved filter showed every frame; replaced by a name filter and rechecked |
| Bumper RViz view | The captured camera view differed from the test settings, so the bumper was checked with the plan plot instead |

### 6. How to view

```bash
colcon build --packages-select lolo_description --symlink-install
source install/setup.bash
ros2 launch lolo_description display.launch.py show_sensor_markers:=true
```

In RViz, enable **Sensor frames** for axes and names, or **Collision geometry** for the bumper. Rebuild is needed because new files and folders were added.

### 7. Still needed

Sensor models and datasheets or a bill of materials; identity of the side devices and mast-top unit; any third LiDAR or IMU; measured mounting poses; a coverage study, especially toward the fork end.

## Part 3: Step 06C: Sensor Simulation Design

| Item | Value |
|---|---|
| Date | 2026-12-01 |
| Status | **Approved on 2026-12-01 (06B accepted, S2–S7) and implemented.** Sections 1–8 are the proposal as approved; §9 records what differs. Results: [validation](#part-5-step-06c-sensor-simulation-validation) |
| Related | [Topic mapping](#part-4-step-06c-sensor-topic-mapping), [validation](#part-5-step-06c-sensor-simulation-validation), [sensor integration (Step 05A)](#part-1-sensor-integration-design-step-05a) |

The brief names the workspace `lolo_arm_forklift`. That folder does not exist; the project is `lolo_amr_forklift`.

**Tags:** [V] verified by inspection (installed files, project files, source code or calculation) · [R] proposed · [A] assumption · TBD unknown. All sensor performance values here are **simulation choices**, not specifications of any LOLO or Reeman sensor.

### 1. Prerequisites

| Step | State found | Formal approval |
|---|---|---|
| 05 robot description | Implemented and tested | Report says "awaiting review". You approved its look and moved on |
| 05A sensor frames | Implemented | Report says "awaiting user review" |
| 06A Gazebo and warehouse | Implemented and tested | Reports say "awaiting review" |
| 06B drivetrain and lift | Implemented; lift fix and colour fix tested without the Gazebo window. P1, P3, P5, D1, D5–D11 not rerun after the lift fix | **Not approved yet** |

**Result:** nothing that sensor simulation depends on is missing technically, but **06B is not signed off**. Implementation of 06C should not start before you accept 06B. Several requested sensors do **not** exist in the approved robot description (§2).

### 2. Which sensors the approved robot supports [V]

| Brief item | In the approved description | Proposal |
|---|---|---|
| A. 2D navigation LiDAR | **Yes:** `lidar_nav_frame` | Simulate |
| (Drive-end corner LiDARs) | **Yes:** `lidar_front_left_frame`, `lidar_front_right_frame` (2D) | Simulate as 2D scans |
| B. 3D LiDAR | **No** | Do not simulate. Needs evidence, a position and approval |
| C. RGB camera | **Yes:** fork-centre 3D camera, `camera_fork_optical_frame` | Simulate |
| D. Depth camera | The same device | One RGB-D sensor, not a second camera |
| E. IMU | **No** frame; no CAD location | Your decision (S3) |
| F. Ultrasonic | **No** instance (macro only; quantity and position UNKNOWN) | Do not simulate |
| G. Fork-tip laser, ToF | **No** instance; no fork-tip sensor seen in the CAD | Do not simulate |
| G. Safety contact edge | **Yes:** `safety_bumper_link` with 10 collision boxes | Optional contact signal (S4) |

No sensor identity on LOLO is confirmed; types and poses stay PROVISIONAL.

### 3. Current simulation [V]

| Item | Finding |
|---|---|
| Versions | gz-sensors 8.2.2, ros_gz 1.0.24 packages, Gazebo Harmonic, ROS 2 Jazzy |
| Sensor libraries | `gpu_lidar`, `camera`, `depth_camera`, `rgbd_camera`, `imu` present. **No sonar or ultrasonic sensor** among the installed libraries. LiDAR simulation here uses `gpu_lidar` |
| Systems | `sensors`, `imu` and `contact` system plugins are installed. **None is loaded** by the three LOLO worlds (only physics, user commands, scene broadcaster) |
| Bridge | `config/bridge.yaml` bridges `/clock` only |
| Bridge mappings | `LaserScan`, `Range` (from a Gazebo LaserScan), `Image`, `CameraInfo`, `PointCloud2`, `Imu`, `Contacts` are available; options include `lazy` and `qos_profile` |
| Not installed | `depth_image_proc`, `laser_filters`. `rqt_image_view` and `robot_localization` are installed |
| Hardware | i7-12700KF (20 threads), 31 GiB RAM, RTX 4080 SUPER 16 GB, driver 580.178.04. Gazebo's render log shows it using the NVIDIA GPU. Graphics mode "on-demand" |

### 4. Findings that shape the design

#### 4.1 Sensors survive model conversion [V]

A temporary copy of the simulation model with probe sensors was converted with `gz sdf -p`. Gazebo merges the fixed sensor frames into `base_footprint` (the camera into `fork_carriage_link`). Sensor poses and `gz_frame_id` are kept, for example NAV at (0.2386, 0, 1.8664) from `base_footprint`. The only messages are warnings that `gz_frame_id` is not part of SDF; the installed sensor library reads it. Runtime behaviour is not tested.

#### 4.2 Depth camera point cloud frame (source code, to verify at run time)

In the gz-sensors 8 branch source, the RGB-D point cloud stores **X forward, Y left, Z up**, but its header uses the **optical** frame ID when one is set. ROS would then show the cloud rotated. Images and `CameraInfo` correctly use the optical frame. The branch source may differ from the installed 8.2.2.

[R] Verify first. If confirmed, a small relay node in `lolo_gazebo` relabels only the cloud as `camera_fork_link` (S5). No TF is added.

#### 4.3 Range limits and clipping

| Fact | Design |
|---|---|
| The top LiDAR origin is **inside** its CAD housing (35 mm radius tube) | LiDAR minimum range 0.10 m [R]. It is **assumed** that nearer surfaces are not seen; test L1 |
| A seated pallet face is about **0.094 m** from the camera face | With a 0.1 m render near clip the camera could see **through** the pallet. [R] Render clip 0.02 m, depth clip 0.10 m, so the pallet reads "too close" |
| RGB and depth share one camera element, with a separate optional depth clip (source) | [R] Colour far 60 m, depth far 5 m |
| LiDAR and camera noise: **Gaussian only** (source) | Fixed standard deviation, not growing with distance; no dropouts, glass, reflectivity or sunlight effects |
| Rendering sensors see **visual** meshes, not collision shapes | The robot blocks itself as in §4.4 |
| `Range` from the bridge is the shortest ray and is labelled **INFRARED** (source) | Relevant only if range sensors are approved later |

#### 4.4 How much the robot blocks its own LiDARs (calculated from CAD) [V for the geometry]

Method: horizontal slice of the chassis, inner mast and carriage STL meshes at the sensor height, rays every 0.5° from the sensor position, hits nearer than 0.10 m ignored. It ignores wheels, castors, loads, the real scan-plane height and the real scanner window.

**Top navigation LiDAR** (0° = drive end, ±180° = fork end; `h` = `mast_lift_joint`, plane at CAD z = 1.760 m):

| `h` (m) | Blocked | Blocked directions (deg) |
|---|---|---|
| 0 – 0.12 (checked 0, 0.05, 0.08, 0.10, 0.12) | 0 % | none |
| 0.122 – 0.14 (checked 0.122, 0.13, 0.14) | **27.9 %** | ±130…180: **whole fork-end sector** |
| 0.15 – 0.18 | about 10.7 % | ±130…149 |
| 0.20 | 12.9 % | −154…−130, 130…151 |
| 0.40 / 0.60 | 15.6 % / 18.3 % | mainly ±124…155 |
| 0.80 | 25.4 % | ±124…158 and ±168…180 |
| 1.00 | 15.7 % | ±124…155 |

Only the listed heights were calculated. The result is sensitive to the scan height: at `h` = 0.12 it is 27.9 % for a plane 15 mm lower and 0 % at 15 mm higher.

**Corner LiDARs** (z = 0.095 m, angles in the robot frame):

| Sensor | Unblocked directions | Of an assumed 270° field |
|---|---|---|
| Front left | −70° … 148° | about 81 % |
| Front right | −148° … 70° | about 81 % |
| Both | **Nothing between ±148° and 180°** (64° toward the forks) | |

This confirms risk SR-02: **at low height no LiDAR looks directly toward the fork end.** The top LiDAR does, but at about 1.87 m above the floor it cannot see low obstacles (SR-05).

**Camera** (assumed 80° × 64° view): the tines come into view about 0.37 m ahead of the camera. This is a hand calculation, not a render.

### 5. Proposed architecture

```mermaid
flowchart LR
    subgraph GZ["Gazebo Harmonic"]
        SYS["sensors (ogre2), imu*, contact* systems"]
        L["gpu_lidar x3"]
        C["rgbd_camera x1"]
        I["imu x1 *"]
        B["contact x1 *"]
    end
    BR["lolo_sensor_bridge<br/>ros_gz_bridge, lazy"]
    RL["cloud frame relay<br/>(only if 4.2 is confirmed)"]
    L --> BR --> S["/scan, /scan_front_left, /scan_front_right"]
    C --> BR --> IM["/camera_fork/... images + camera_info"]
    BR --> RL --> PC["/camera_fork/depth/points"]
    I --> BR --> IMU["/imu/data"]
    B --> BR --> BC["/safety/bumper_contact"]
    RSP["robot_state_publisher"] --> TF["/tf, /tf_static (only source of sensor TF)"]
```
`*` only if approved (S3, S4).

#### 5.1 Proposed simulation values (SIMULATION CHOICES)

| Sensor | Parameter | `full` | `light` |
|---|---|---|---|
| NAV | Field / samples | 360° / 1440 (0.25°) | 360° / 720 |
| | Range / rate | 0.10–30 m / 10 Hz | 0.10–30 m / 10 Hz |
| | Noise σ | 0.01 m | 0.01 m |
| Corner LiDARs (each) | Field / samples | 270° / 540 (0.5°) | 270° / 270 |
| | Range / rate | 0.10–10 m / 10 Hz | 0.10–10 m / 5 Hz |
| | Noise σ | 0.01 m | 0.01 m |
| RGB-D | Image / horizontal view | 640 × 480 / 80° | **off** |
| | Rate | 15 Hz | |
| | Depth range | 0.10–5.0 m | |
| | Colour clip | 0.02–60 m | |
| | Noise σ | colour 0.007; depth 0.005 m. Whether one setting can give both is checked at run time | |
| IMU* | Rate | 100 Hz | 100 Hz |
| | Noise σ | gyro 0.002 rad/s, accel 0.02 m/s²; bias zero at first | same |
| Bumper* | Rate | 50 Hz | 50 Hz |

The Reeman figures (60 m, 20 m, 8 m) are not used. Scans are published **raw**: robot self-hits stay visible, as they would from hardware without a filter. Filtering, including a lift-dependent mask for NAV, is later perception work.

#### 5.2 Profiles

Launch argument `sensors:=off|light|full`. [R] Default `off`, so the 06B behaviour and test results stay the same. With `off`, no sensor or sensor system is loaded.

#### 5.3 Frames and TF

| Sensor | `frame_id` | Parent chain |
|---|---|---|
| NAV | `lidar_nav_frame` | `base_link` |
| Corner LiDARs | `lidar_front_left_frame`, `lidar_front_right_frame` | `base_link` |
| Colour, depth, camera info | `camera_fork_optical_frame` | `camera_fork_link` → `fork_carriage_link` (moves with the lift) |
| Point cloud | `camera_fork_link` (see §4.2) | same |
| IMU* | `imu_link` | `base_link` |
| Bumper* | `safety_bumper_link` | `base_link` |

The bridge publishes **no TF**. `robot_state_publisher` stays the only source of sensor transforms. Sensor poses are attached to the existing frames; no existing frame moves.

#### 5.4 IMU option (S3)

No IMU location is known. [R] Add a **virtual** `imu_link` fixed at the `base_link` origin with identity rotation (X forward, Y left, Z up), tagged PROVISIONAL. This changes the robot description, so it needs your approval. Gazebo's orientation output is relative to a reference chosen by the simulator (verify at run time); it is not a compass heading and not proof that a real IMU would give orientation.

#### 5.5 Safety bumper (S4)

Conversion renames the 10 boxes to `base_footprint_fixed_joint_lump__bumper_segment_<n>_collision_<m>` [V]. A contact sensor must refer to these generated names; whether one sensor can cover all 10 must be tested. The numbers can change if the model changes, so a test will check them. The signal is simulation data, **not a safety function**.

#### 5.6 Planned file changes (after approval)

| File | Change |
|---|---|
| `lolo_description/config/sim_sensors.yaml` (new) | Values in §5.1 per profile |
| `lolo_description/urdf/gazebo_sensors.xacro` (new); `lolo.urdf.xacro` | Sensor definitions, only with `use_sim` and a profile |
| `lolo_description/urdf/sensors/imu.xacro` (new, S3) | Virtual IMU frame |
| `lolo_gazebo` worlds through `tools/generate_warehouse.py` | Add the sensor-related system plugins. Impact: worlds then load a renderer even without sensors; if that affects `off`, plugins are added at launch instead |
| `lolo_gazebo/config/bridge_sensors.yaml` (new), `launch/robot_sim.launch.py` | Separate sensor bridge and profile argument; clock bridge unchanged |
| `lolo_gazebo/tools/validate_sensors.py` (new), relay script if needed | Tests |

No package installation, no CAD change, and no SLAM, Nav2 or perception code.

### 6. Performance plan

Unmeasured: the cost of rendering. The robot visuals alone are about 5.2 million triangles, and each rendering sensor draws the scene, a 360° LiDAR in more than one pass [A]. Rough image data in `full`: about 14 MB/s colour and 18 MB/s depth at 15 Hz (calculated, before the point cloud, which is only converted when subscribed).

| Measure | How |
|---|---|
| Baseline | `off`, then add one sensor at a time, then `light`, `full` |
| Real-time factor | Gazebo world statistics, mean and minimum over 60 s |
| Rates | Message count per **simulation** second and per wall second |
| GPU | `nvidia-smi` utilisation and memory, with a baseline taken first |
| CPU, memory | Test processes only |
| Conditions | Headless and with the window; **no other simulation running** (another workspace's Gazebo was seen running on 2026-12-01) |

If `full` is too slow, in this order and with your approval: lower camera rate or size, fewer LiDAR samples, lighter **derived** robot visual meshes. Hiding the robot from the sensors is not proposed, because it would remove real self-blocking.

### 7. Risks and limitations

| ID | Risk | Action |
|---|---|---|
| S06C-1 | Simulated sensors may not match the real ones in any value | Keep all values in one YAML file; replace with datasheets |
| S06C-2 | Fork-end blind area at low height (§4.4) | Report; no invented sensor |
| S06C-3 | Lift changes what NAV sees; scan height unknown | Record by test; mask later |
| S06C-4 | Point cloud frame (§4.2) | Verify before using any cloud |
| S06C-5 | Triangle count may limit the real-time factor | Measure first |
| S06C-6 | RViz must use **best effort** QoS for sensor topics | RViz config |
| S06C-7 | Bumper collision names are generated | Automatic check |

### 8. Decisions needed

| # | Decision | Recommendation |
|---|---|---|
| S1 | Accept Step 06B (prerequisite) | Try it with the Gazebo window, then accept |
| S2 | Simulate NAV, two corner LiDARs and one RGB-D camera; **no** 3D LiDAR, ultrasonic, ToF or fork-tip sensors | Approve |
| S3 | IMU: add the virtual provisional `imu_link` (§5.4), or leave the IMU out | Add it |
| S4 | Safety-edge contact signal | Include, as simulation data only |
| S5 | Point cloud: verify, and add the relay only if needed | Approve |
| S6 | Values and profiles in §5.1–5.2, default `off` | Approve |
| S7 | Permit Claude to edit `lolo_description` and `lolo_gazebo`, build, run isolated tests and update documents for Step 06C (exception to `CLAUDE.md`) | Your choice |

After implementation, update `02_SENSORS.md` §12 and `SYSTEM_ARCHITECTURE.md` (sensor topics; it also still uses the old lift joint name).

### 9. Implementation record (2026-12-01)

Implemented: the NAV and two corner LiDARs, one RGB-D camera, a virtual `imu_link` with an IMU, the safety-edge contact signal, the `sensors:=off|light|full` profiles and a separate sensor bridge. `lolo_controller` was not changed. No package was installed and no CAD or mesh file was changed in this step.

| Topic of §4–§5 | Result at run time |
|---|---|
| §4.2 point cloud frame | **Confirmed wrong** in the installed version: the cloud data uses body axes but carries the optical frame ID. The relay `lolo_gazebo/scripts/cloud_frame_relay.py` changes only the frame ID: `/camera_fork/depth/points_raw` → `/camera_fork/depth/points`. The raw topic stays visible and must not be used |
| §4.3 minimum range | LiDAR: surfaces nearer than 0.10 m read **`-inf`**, no return reads `+inf`. A consumer must **not** treat `-inf` as free space |
| §4.3 camera clipping | A flat target at 0.06 m reads `-inf`. At 0.094 m (seated load face) about 80 % of pixels read `-inf` and the rest 0.100–0.120 m, because depth noise lifts them over the limit. No pixel showed anything behind the target |
| §5.1 depth noise 0.005 m | **Cannot be set separately.** The single image noise value (0.007) also acts on depth: about 6.9 mm measured. The approved colour value was kept. Changing it to 0.005 would give less noise in both (not tested) |
| §5.4 IMU | Works for rest, rotation, turning and orientation. **Forward acceleration from speeding up or braking is not shown** (validation I2) |
| §5.5 bumper | One contact sensor covers the 10 generated collision names. Messages appear only during contact; the reported rate was not measured |

Other changes needed during implementation:

| Change | Reason |
|---|---|
| With sensors on, `robot_sim.launch.py` starts the same three controllers with its own spawner and longer time limits | The first `full` start failed: "Switch controller timed out after 5 seconds" while the renderer loaded the meshes. It is in `lolo_gazebo`; with `sensors:=off` the unchanged `lolo_controller` launch file is used |
| `gui:=false` now also passes `--headless-rendering` to Gazebo | Rendering sensors without a window |
| With sensors on, the Gazebo window is started separately, after the sensors exist (`scripts/open_gui_when_ready.py`); closing it stops the server. A paused start (`run:=false`) keeps the normal combined start, where the lidar panel may draw at the origin | "Visualize lidar" drew at the world origin (validation §5) |
| Sensor, IMU and contact system plugins are in all three worlds (§5.6) | Measured impact with `sensors:=off`: see validation §4 |
| New `config/sensors.rviz`, used by `rviz:=true` when sensors are on | Best-effort displays for scans and cloud. Camera images: use `rqt_image_view` |
| The bridge uses two files, `bridge_sensors_light.yaml` and `bridge_sensors_full.yaml` | One per profile |

Known harmless log message: gz_ros2_control prints `IMU sensor 'imu' not found in hardware_info, skipping.` The IMU is a Gazebo sensor, not a ros2_control interface.

### References

- [Gazebo Harmonic sensors](https://gazebosim.org/docs/harmonic/sensors/) (not re-read in this step)
- [gz-sensors, `gz-sensors8` branch](https://github.com/gazebosim/gz-sensors/tree/gz-sensors8): `Sensor.cc`, `RgbdCameraSensor.cc`, `PointCloudUtil.cc`, `Lidar.cc`, `GpuLidarSensor.cc`
- [ros_gz 1.0.24 `sensor_msgs.cpp`](https://github.com/gazebosim/ros_gz/blob/1.0.24/ros_gz_bridge/src/convert/sensor_msgs.cpp)
- [REP 103](https://www.ros.org/reps/rep-0103.html)

## Part 4: Step 06C: Sensor Topic Mapping

| Item | Value |
|---|---|
| Date | 2026-12-01 |
| Status | **Implemented.** Topic names, types, frames and rates checked at run time ([validation](#part-5-step-06c-sensor-simulation-validation) T1–T3) |
| Design | [02_SENSORS.md](#part-3-step-06c-sensor-simulation-design) |

All sensor topics go **Gazebo → ROS** (`GZ_TO_ROS`) through `ros_gz_bridge`, in `lolo_gazebo/config/bridge_sensors_<profile>.yaml`, with `lazy: true`, so a sensor is rendered only while something subscribes. Rates are the `full` profile per **simulation** second; all values are simulation choices. In `light`, the corner LiDARs run at 5 Hz and there are no camera topics.

### 1. Mapping

| Gazebo sensor | Gazebo topic | ROS topic | ROS type | Gazebo type | `frame_id` | Rate | QoS |
|---|---|---|---|---|---|---|---|
| `lidar_nav` (`gpu_lidar`) | `/lolo/lidar_nav` | `/scan` | `sensor_msgs/msg/LaserScan` | `gz.msgs.LaserScan` | `lidar_nav_frame` | 10 Hz | SENSOR_DATA |
| `lidar_front_left` (`gpu_lidar`) | `/lolo/lidar_front_left` | `/scan_front_left` | LaserScan | LaserScan | `lidar_front_left_frame` | 10 Hz | SENSOR_DATA |
| `lidar_front_right` (`gpu_lidar`) | `/lolo/lidar_front_right` | `/scan_front_right` | LaserScan | LaserScan | `lidar_front_right_frame` | 10 Hz | SENSOR_DATA |
| `camera_fork` (`rgbd_camera`) | `/lolo/camera_fork/image` | `/camera_fork/color/image_raw` | `sensor_msgs/msg/Image` | `gz.msgs.Image` | `camera_fork_optical_frame` | 15 Hz | SENSOR_DATA |
| | `/lolo/camera_fork/depth_image` | `/camera_fork/depth/image_raw` | Image | Image | `camera_fork_optical_frame` | 15 Hz | SENSOR_DATA |
| | `/lolo/camera_fork/camera_info` | `/camera_fork/color/camera_info` and `/camera_fork/depth/camera_info` | `sensor_msgs/msg/CameraInfo` | `gz.msgs.CameraInfo` | `camera_fork_optical_frame` | 15 Hz | SENSOR_DATA |
| | `/lolo/camera_fork/points` | `/camera_fork/depth/points_raw` (**do not use**: wrong frame ID) | `sensor_msgs/msg/PointCloud2` | `gz.msgs.PointCloudPacked` | `camera_fork_optical_frame` | 15 Hz | SENSOR_DATA |
| | relay `lolo_cloud_frame_relay` (ROS only) | **`/camera_fork/depth/points`** | PointCloud2 | – | `camera_fork_link` | 15 Hz | SENSOR_DATA |
| `imu` (`imu`) | `/lolo/imu` | `/imu/data` | `sensor_msgs/msg/Imu` | `gz.msgs.IMU` | `imu_link` | 100 Hz | SENSOR_DATA |
| `bumper` (`contact`) | `/lolo/bumper` | `/safety/bumper_contact` | `ros_gz_interfaces/msg/Contacts` | `gz.msgs.Contacts` | message header; collision names are generated | only during contact | default reliable |

The bumper message is simulation data, not a safety function. The LiDARs may also publish `<topic>/points` in Gazebo; these are not bridged.

Not simulated (not in the approved robot): 3D LiDAR, ultrasonic and ToF (`sensor_msgs/Range`), fork-tip lasers.

Already present and unchanged: `/clock` (`rosgraph_msgs/msg/Clock`, bridge), `/joint_states`, `/tf`, `/tf_static`.

### 2. Data conventions (observed)

| Topic | Observed |
|---|---|
| Scans | Counter-clockwise about the frame +Z, zero along +X. No return = `+inf`. **Nearer than the minimum range = `-inf`.** NAV `full`: 1440 rays, −180…179.75°; corners: 540 rays, ±135° |
| Colour image | `rgb8`, 640 × 480 |
| Depth image | `32FC1`, metres. Beyond 5 m = `+inf`, nearer than 0.10 m = `-inf` |
| Point cloud | Fields `x, y, z, rgb`, 640 × 480; X forward, Y left, Z up |
| Camera info | fx = fy = 381.36, cx 320, cy 240; `plumb_bob` with zeros. Both camera-info topics carry the same data |
| IMU | Body axes; +9.80 m/s² on Z at rest; orientation covariance[0] = 0. Forward speed changes are **not** in the acceleration (validation I2) |
| Stamps | Simulation time |

### 3. QoS

Sensor streams use the `SENSOR_DATA` profile (best effort). A subscriber that asks for reliable delivery receives nothing, so RViz displays and test nodes must use best effort. `/clock` is unchanged.

## Part 5: Step 06C: Sensor Simulation Validation

| Item | Value |
|---|---|
| Date | 2026-12-01 |
| Status | **Run. One acceptance test fails (I2 forward acceleration), and the `full` speed target is missed in the large warehouse. Awaiting your review** |
| Design | [02_SENSORS.md](#part-3-step-06c-sensor-simulation-design) |
| Test script | `lolo_gazebo/tools/validate_sensors.py` (R1: `validate_physics.py`) |
| Conditions | Gazebo Sim 8.15.0, gz-sensors 8.2.2, ROS 2 Jazzy; i7-12700KF, RTX 4080 SUPER. Own ROS domain 41 and own Gazebo partition. Headless unless stated |

All results are **simulation results**. All sensor values are simulation choices; they are not specifications of any real sensor.

### 1. Rules

- Ground truth from Gazebo poses. Targets are test boxes added at known positions.
- All limits are **proposed simulation acceptance values**.
- Unless stated, tests ran with `sensors:=full` in `lolo_physics_test`.

### 2. Results

| ID | Test | Accept when | Measured result | Verdict |
|---|---|---|---|---|
| T1 | Topics per profile | `off` none; camera absent in `light` | `off` 0 sensor topics; `light` 5 of 5; `full` 10 of 10, all with data (relay input topic not counted) | **Pass** |
| T2 | Types and rates | As in the topic mapping | Types correct. Per simulation second: scans 10.0 Hz (`light` corners 5.0), IMU 100.0, images 15.1. Rays 1440 / 540 (`light` 720 / 270). `rgb8`, `32FC1`, cloud `x y z rgb` | **Pass** |
| T3 | Frames and TF | Frames match; one source per transform | All frames correct in `light`, `full` and the dev warehouse; TF lookup at message time succeeded for all; TF only from `robot_state_publisher` and `tricycle_controller` | **Pass** |
| T4 | TF positions | Within 1 mm; camera rises 1.0 m at 0.5 m per stage | Error 0.00 mm at both heights; optical axes correct | **Pass** |
| L1 | Self-blocking, open floor, lift 0 | Agrees with the CAD calculation within 3° | NAV: none. Front left: −89…−69° and 149…180°. Front right: −179…−149° and 69…90°. 19.3 % of each corner scan; nothing unexplained. `light` agrees | **Pass** |
| L2 | Box distance and bearing | Mean error < 0.02 m | NAV largest 5.7 mm (12 boxes), front left 3.6 mm, front right 9.4 mm (9 each). See note 1 | **Pass** |
| L3 | Warehouse walls (dev warehouse, home pose) | Matches world geometry | 5 bearings toward the west and south walls: largest error 7.3 mm; 1440 of 1440 rays returned. Racks were not checked against geometry | **Pass** (walls) |
| L4 | NAV while lifting | Record | At 10 heights, 0–1.0 m: largest difference from the calculated blocked share 0.3 percentage points. At 0.13 m per stage, 28.1 % is blocked (the whole fork-end sector) | Recorded |
| L5 | Noise, flat target at 3 m | Within 20 % of 10 mm | NAV 10.41 mm; front left 11.25 mm (150 scans) | **Pass** |
| C1 | Image orientation | Not mirrored or rotated | Red left, green right, blue above, as expected | **Pass** |
| C2 | Camera info and projection | Error < 3 px | fx = fy = 381.36 (matches 80°); errors 0.54, 0.54, 0.28 px | **Pass** |
| D1 | Depth at 0.3, 1, 2, 4 m | Mean error < 0.02 m | Largest 1.4 mm. Frame-to-frame noise 6.84–6.92 mm (note 2) | **Pass** |
| D2 | Outside the depth range | No see-through | 0.06 m: 100 % `-inf`. 0.094 m: 80 % `-inf`, 20 % 0.100–0.119 m, nothing from behind. 6 m: 100 % `+inf` (note 3) | **Pass** |
| D3 | Point cloud frame | Cloud lies on the target | Wall expected at x = −2.189 m: relayed cloud −2.189 m. The raw cloud would appear at (−0.19, 2.00), 90° wrong. Checked by numbers; not checked visually against a target in RViz | **Pass** |
| D4 | Pallet pickup view | Record | Image below: approach, seated, lifted 50 mm | Recorded |
| I1 | IMU at rest, 6000 samples | Z 9.8 ± 0.1; others near zero | Mean (0.000, 0.000, 9.800) m/s²; noise 0.0201 m/s² and about 0.0020 rad/s (set 0.02 and 0.002); gyro mean ≤ 0.00004 rad/s | **Pass** |
| I2 | Straight acceleration | Sign and size correct | Robot speeds up at +0.300 m/s²; **IMU X reads 0.000**. Braking is also missing (§3) | **FAIL** |
| I2 | Constant turns | Yaw rate within 5 % | Error 0.1 % left, 0.3 % right; sideways acceleration +0.072 / −0.073 m/s² against +0.073 / −0.072 expected | **Pass** |
| I2 | Orientation after turns (added) | Within 1° of ground truth | +146.13° and +0.52°, both equal to ground truth | **Pass** |
| U1 | Ultrasonic | – | No ultrasonic sensor in the approved robot | N/A |
| B1 | Safety-edge contact | Correct side; none standing | 0 contacts in 5 s standing. Post left: contact at y = +0.270 m; right: −0.270 m, x = 1.104 m; only bumper collision names. One segment hit on each side; the other segments were not each touched (all 10 names are in the model) | **Pass** |
| K1 | Simulation clock | Follows pause and resume | One `/clock` publisher; paused 4 s: no scans, clock fixed; 30 scans in 3 s after resume; stamps increasing. Scan age at arrival: median 28 ms, maximum 176 ms (simulation time, test subscriber) | **Pass** |
| R1 | 06B regression: P2, P4, D1, D3–D7, D9, D11, F1–F6, F8, H1–H10 | Same results as 06B | **`off`: 40 pass, 0 fail. `full` with every sensor topic subscribed: 40 pass, 0 fail.** D10 (record only) and the P0, P1, P3, P5 world and settings checks were not rerun here | **Pass** |
| Extra | Cloud relay when unused | Idle | Subscribers on the raw cloud: 0 → 1 with a listener → 0 after it left | **Pass** |

Notes:

1. The plan said 1, 3 and 8 m. Behind the robot the far box was moved to 5 m, because the test world's rack stands about 8 m away; the first run measured the rack (6.98 m).
2. The approved design intended 5 mm depth noise. The single noise setting (0.007) also acts on depth, so depth noise is about 7 mm. The value was not changed.
3. The first D2 run failed a stricter script rule (every pixel `-inf` at 0.094 m). The rule was corrected to the plan's "no see-through", then rerun. Software that uses depth must expect a mix of `-inf` and about 0.10–0.12 m on a seated load.

![Camera and depth views of the pallet: approach, seated, lifted](images/gazebo/sensor_camera_pallet.png)

![RViz with the three scans, the camera cloud and image, full profile](images/gazebo/sensor_rviz_full.png)

The RViz picture was taken before the image panel was removed from `sensors.rviz`. The robot looks darker and redder than the real colours there, because the simulation model uses the Gazebo colour meshes.

### 3. Open failure: IMU forward acceleration

| Check | Result |
|---|---|
| Robot, start to 0.5 m/s and stop | IMU X averaged about 0.000 m/s² (within ±0.011 per 0.25 s) throughout; ground-truth speed changed by 0.5 m/s |
| Free test box with IMU, free fall | Z = 0.000: correct |
| Same box resting | Z = 9.800: correct |
| Same box pushed (temporary world) | X = +3.060 m/s², true value +3.060: **correct** |

So the simulator's IMU sensor can report forward acceleration, but on LOLO it does not. **The cause is not found.** A possible factor is that the robot is moved by velocity-commanded wheel joints; this has not been tested. The signal was not patched or computed from ground truth.

**Effect:** do not use the simulated accelerometer for speed estimation in later localization work. Yaw rate, orientation and turning acceleration matched ground truth. Behaviour on slopes, bumps and lifting was not tested.

### 4. Performance

Method: 60 simulation seconds per row while driving back and forth, raw test subscribers to the listed topics. GPU values are whole-GPU `nvidia-smi` readings (baseline before testing: 0 %, 438 MiB). CPU and memory cover the simulation processes, not the test subscriber. The rate column shows scans / images / IMU **per wall second**.

| World | Profile and subscribed topics | Window | Real-time factor mean / min (1 s) | Rates (wall) | GPU mean / max, memory | CPU cores / memory |
|---|---|---|---|---|---|---|
| dev | `off` | no | 1.000 / 0.999 | – | 0 / 0 %, 438 MiB | 0.84 / 0.5 GB |
| dev | `light`, all | no | 0.998 / 0.982 | 10.1, 5.1 / – / 101 | 29 / 56 %, 1422 MiB | 1.37 / 3.4 GB |
| dev | `full`, nothing subscribed | no | 1.000 / 0.995 | – | 0 / 0 %, 1439 MiB | 1.00 / 3.4 GB |
| dev | `full`, NAV only | no | 0.999 / 0.987 | 10.2 / – / – | 37 / 61 % | 1.57 / 3.5 GB |
| dev | `full`, one corner LiDAR only (*) | no | 0.999 / 0.984 | 10.2 / – / – | 33 / 64 % | 1.43 / 3.5 GB |
| dev | `full`, IMU only (*) | no | 0.998 / 0.988 | – / – / 101 | 24 / 47 % | 1.17 / 3.5 GB |
| dev | `full`, three scans | no | 1.000 / 0.996 | 10.2 / – / – | 38 / 39 % | 1.63 / 3.5 GB |
| dev | `full`, images | no | 0.999 / 0.982 | – / 15.4 / – | 6 / 8 % | 1.49 / 3.5 GB |
| dev | `full`, point cloud | no | 0.999 / 0.993; repeat 0.998 / 0.988 | cloud 15.3 | 6–11 / 8–30 % | 1.73–1.84 / 3.5 GB |
| dev | `full`, **everything** | no | **0.802 / 0.551**; repeat **0.852 / 0.631** | 8.2–8.7 / 12.4–13.1 / 82–87; cloud 5.7–6.1 | 35–38 / 57–96 %, about 1.5 GB | 1.9–2.0 / 3.5 GB |
| demo | `light`, all | no | 0.980 / 0.930 | 10.0, 5.0 / – / 100 | 40 / 87 %, 2176 MiB | 1.97 / 4.3 GB |
| demo | `full`, everything | no | **0.573 / 0.426** | 5.8 / 8.8 / 58; cloud 5.0 | 44 / 85 %, 2230 MiB | 2.02 / 4.4 GB |
| dev | `light`, all | Gazebo + RViz | 0.988 / 0.965 | 10.0, 5.0 / – / 101 | **96** / 98 %, 2891 MiB | 2.28 / 9.0 GB |
| dev | `full`, everything | Gazebo + RViz (with image panel) | 0.866 / 0.745 | 8.8 / 13.3 / 88; cloud 12.9 | 80 / 98 %, 2963 MiB | 4.33 / 9.2 GB |

(*) Measured later, while an RViz from another workspace (separate ROS domain, not touched) was open. This may have raised the GPU readings. The other rows were measured before that program started.

| Target | Result |
|---|---|
| `light` ≥ 0.9 | **Met** (0.980–0.998) |
| `full` ≥ 0.7, dev warehouse | **Met** (0.80–0.87) |
| `full` ≥ 0.7, demo warehouse | **Not met** (0.57) |

Observations, with causes **not investigated**:

- Each sensor group alone runs at about real time. The slowdown appears when all `full` topics are subscribed together, including the large image and cloud messages and the Python test subscriber.
- In the headless "everything" runs, only about 7 cloud messages arrived per simulation second, against 15 alone: best-effort messages were lost somewhere on the way to the test subscriber.
- Rates per wall second fall with the real-time factor.

**Advice:** use `sensors:=light` for daily work; use `full` only when the camera is needed, preferably in the dev warehouse.

### 5. Problems found and fixed during implementation

| Problem | Fix |
|---|---|
| First `full` start: `joint_state_broadcaster` failed with "Switch controller timed out after 5 seconds" | With sensors on, `lolo_gazebo` starts the controllers with longer time limits. `lolo_controller` unchanged |
| Point cloud had the wrong frame ID | Relay (D3) |

Remaining log messages: the harmless `IMU sensor 'imu' not found in hardware_info` warning. Throttled `Command of at least one joint is out of limits` messages (`mast_lift_joint` at its lower limit; `steering_joint` during turns) appeared in some test runs; the matching tests passed. Their origin was not investigated in this step. Gazebo often needs a forced stop after Ctrl+C.

#### Reported by the user: Gazebo "Visualize lidar" drew in the wrong place (launch fix)

| Item | Finding (2026-12-01) |
|---|---|
| Symptom | Rays of `/lolo/lidar_nav` and `/lolo/lidar_front_right` started at the world origin, not at the robot. The tests above had not covered this panel |
| Panel behaviour (`gz-sim8` branch source) | It draws at (0, 0, 0) until it finds a sensor entity with a `SensorTopic` tag equal to the chosen topic |
| Tag (measured, headless) | Correct on all three LiDARs. Added after the renderer creates the sensor; seen on the world update stream |
| Likely cause | The window ignores update messages until it has processed its first world copy (`GuiRunner.cc`), so it can miss the tag. The lost message itself was not observed |
| Manual check by the user | A window opened after startup draws the rays **on the robot** |
| Fix (approved) | With sensors on and a window wanted, `robot_sim.launch.py` starts the server alone; `scripts/open_gui_when_ready.py` opens the window once the `lidar_nav` tag exists, and stops the server when the window closes |
| Automatic start, tested | Window opened after 9–10 s with the warehouse and robot shown; `/scan` publishing |
| Closing, tested | First version left the server process running after the window closed (found in testing, fixed with the `/server_control` stop request). Then: signalling only the window, and signalling only the launch, each left no test process. On 2026-12-02: a SIGINT sent to the whole launch process group (what terminal Ctrl+C does) left no test process after 25 s. The window's close request (sent through the X server, not by mouse) opened Gazebo's dialog **"Do you really want to exit?" (CANCEL / OK)** and nothing stopped until OK; Gazebo's default `dialog_on_exit` is `true`. **Clicking OK by hand is still to be confirmed** |
| Unchanged modes, tested | `sensors:=off` with a window and `gui:=false`: helper not started, 3 controllers active |
| Still to confirm (user) | (1) The lidar panel **in the automatically opened window**. (2) The ✕ button followed by **OK** in the exit dialog stops the whole simulation. Both need mouse clicks |

Windowed speed measured again with this start (dev warehouse, RViz, 60 s): `light` real-time factor 0.960 mean / 0.880 min, GPU 96 %; `full`, everything, 0.853 / 0.653, GPU 83 %, cloud 11.7 per wall second (`sensors.rviz` now has no image panel). Programs from another workspace were running afterwards; its Gazebo started during the `full` measurement, so that row may be affected. These values replace neither table row above; they are close to them.

### 6. What passing does not show

Real sensor range, accuracy, reflectivity, glass or soft surfaces, sunlight, dropouts, calibration, delays and time synchronization; real scan-plane heights and mounting positions (all PROVISIONAL); the real IMU location (virtual); any safety function. Not tested: long runs, several robots, other computers, the demo warehouse sensor accuracy, and loaded-pallet sensor views beyond D4.


## Update 2026-12-03: namespaced sensor topics and frames

Sensor topics and the `frame_id` of Gazebo sensor messages follow the xacro argument `robot_id`; the full table is in [Step 05 robot description, update 2026-12-03](01_ROBOT_DESCRIPTION.md#update-2026-12-03-robot_id-argument-multi-robot-namespaces). With `robot_id` empty nothing changes, so the measurements and statuses in this file stay valid. With an id, `lolo_gazebo` bridge files, `validate_sensors.py` and `cloud_frame_relay.py` still use the old names and must be updated before a namespaced sensor run (not done, see [Multi-robot namespace architecture](MULTI_ROBOT_NAMESPACE_ARCHITECTURE.md)).


## Update 2026-12-03 (Phase 5): sensor validation for namespaced robots

`validate_sensors.py --robot-id <id> <world> <profile> <tests>`: the tests keep single-robot names; every topic is mapped into `/<id>/...`, frames get `<id>/`, the Gazebo model is `<id>`, and graph queries strip the prefix again. T3 now also accepts the TF publisher pair `ekf_filter_node` + `robot_state_publisher` (used with `ekf:=true`). Same one-robot-per-world limit for pose lookups as in [03_GAZEBO.md](03_GAZEBO.md).

Results [T, 2026-12-03, headless, two robots, `sensors:=light`]: T1, T2, T3, T4 and I1 PASS for `lolo_01` and `lolo_02` (T2 rates 10, 5, 5 and 100 Hz as set; T4 error 0.00 mm; I1 gyro std 0.00198 to 0.00204). Single robot with `ekf:=true`: T1 to T4 PASS. Not run: `sensors:=full` (camera), L, C, D, B and K tests.
