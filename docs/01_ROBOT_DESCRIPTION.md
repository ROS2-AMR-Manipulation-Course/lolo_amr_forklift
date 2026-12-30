# Step 05: Robot Description

| Item | Value |
|---|---|
| Date | 2026-12-03 (consolidation) |
| Consolidates | `ROBOT_DESCRIPTION_DESIGN.md`, `STEP_05_IMPLEMENTATION_REPORT.md` (superseded by this file) |
| Status | Each part keeps its own status and date. **Statuses were not updated:** some parts predate later work (see the table below) |
| Related | [Project overview](PROJECT_OVERVIEW.md), [System architecture](SYSTEM_ARCHITECTURE.md) |

This file merges closely related documents into one (documentation rule of 2026-12-03). Each part is the original document unchanged except for heading levels (one level deeper) and links (rewritten to this file). No measured value, status or source tag was edited.

| Part | Original file | Title | Status line of that part |
|---|---|---|---|
| [1](#part-1-lolo-amr-forklift--robot-description-design) | `ROBOT_DESCRIPTION_DESIGN.md` | LOLO AMR Forklift — Robot Description Design | (no status line) |
| [2](#part-2-step-05--urdfxacro-implementation-and-rviz-visualization) | `STEP_05_IMPLEMENTATION_REPORT.md` | Step 05 — URDF/Xacro Implementation and RViz Visualization | (no status line) |

## Part 1: LOLO AMR Forklift — Robot Description Design

**Date:** 2026-11-27  
**Status:** Proposed design (Step 04), awaiting review. No URDF, Xacro, launch file or derived mesh exists.  
**Related:** [CLAUDE.md](../CLAUDE.md), [PROJECT_OVERVIEW.md](PROJECT_OVERVIEW.md), [SYSTEM_ARCHITECTURE.md](SYSTEM_ARCHITECTURE.md)

> **Update 2026-12-01:** the description has since been implemented (Step 05 reports), so the status line above is historical. Changes since this design: in **simulation** the two lift joints have no mimic and are commanded together ([03_GAZEBO.md](03_GAZEBO.md#part-6-step-06b-validation-report)); a virtual `imu_link` was added at the `base_link` origin ([02_SENSORS.md](02_SENSORS.md#part-3-step-06c-sensor-simulation-design)).

### Classification

| Tag | Meaning |
|---|---|
| **[V]** | Verified: read from a drawing or measured directly on a CAD mesh |
| **[D]** | Derived: calculated or interpreted from verified geometry; needs confirmation |
| **[R]** | Recommended, not yet approved |
| **[A]** | Assumption or placeholder |
| **TBD** | **Requires Engineering Confirmation** |

**CAD values are design geometry, not measurements of a physical robot.** Design proposals (names, files, structure) are [R] unless tagged otherwise.

---

### 1. Introduction and Scope

This document defines how the existing LOLO CAD assets should become a ROS 2 robot description. The user implements it.

**In scope:** CAD analysis, links, joints, meshes, inertial data needs, Xacro layout, TF, ros2_control, Gazebo, RViz and validation.  
**Out of scope:** implementation, mesh editing, controller tuning.

#### 1.1 Method

- All seven STL meshes were analysed with temporary scripts outside the workspace: bounds, connected components, planar cross-sections and least-squares circle fits.
- All seven DAE files were checked for units, node transforms, bounds, triangle counts and materials.
- All seven PDF drawings were rendered and read.
- Circle-fit values are quoted to 0.1 mm or 0.05 mm. That reflects the mesh, not a manufacturing tolerance.
- Nothing was built, loaded in RViz or Gazebo, or measured on hardware.

#### 1.2 Key results of this step

| # | Result | Class |
|---|---|---|
| K1 | The mast is a **two-stage (duplex) mast**: fixed outer rails and cylinder barrels on the Body, a moving inner mast, and a carriage on two chains with 2:1 reeving | [D], strong geometric evidence |
| K2 | **Ground is at z = −106.35 mm** in the CAD frame. The load-wheel mesh sits 6.35 mm above the Body's axle bosses. This replaces the earlier estimate of −100. | [D] |
| K3 | The drive wheel and drive unit share a local frame; the vertical axis through the disc passes through the wheel centre | [D] |
| K4 | A Body circular feature at exactly x = 804.0, y = 0 gives the steering-axis position | Feature [V], role [D] |
| K5 | The drive unit has **no matching mounting interface** in the Body mesh | [V] for the search performed |
| K6 | The two fork tines are separate mesh bodies; no adjustment actuator was identified | [V] / TBD |

---

### 2. Existing CAD Resource Inventory

All paths are relative to `src/lolo_description/`. A search found **no** STEP, IGES, Fusion archive, SolidWorks, DXF/DWG, OBJ or glTF files, and **no** URDF, Xacro, SDF or RViz files. The package has no launch or configuration files. `urdf/` is empty.

#### 2.1 Coordinate frames in the assets

| Frame | Assets | Definition |
|---|---|---|
| **CAD assembly frame** | Body, Lifting_Part, Fork_Holder, Big_Wheel, Castor_Wheel | mm, Z up. Origin on the lateral centreline near the load-wheel axle. Forks toward −X, tiller toward +X [V]. |
| **Drive local frame** | Main_Wheel, Main_Wheel_Motor | mm, Z up, own origin [V]. Wheel axle along Y through the origin. |

#### 2.2 Meshes

Bounds in mm, in the frame above [V]. Every file name carries a mass; see §9.

| Asset (`meshes/stl/`, `meshes/dae/`) | Component | X; Y; Z bounds | STL triangles / size | DAE triangles / size | Use |
|---|---|---|---|---|---|
| `Body_702.229Kg` | Chassis, outer mast, cylinder barrels, covers, tiller, fittings | −110…1109.1; −459…454.5; −41.35…1783.3 | 1,965,992 / 98 MB | 1,961,342 / 165 MB | `base_link` visual after simplification |
| `Lifting_Part_116.084Kg` | Inner mast, cylinder rods, sheaves, chains | −106.5…98.2; ±282.3; −12.7…1639.3 | 2,705,394 / 135 MB | 2,705,393 / 234 MB | Inner mast visual; heavy simplification |
| `Fork_Holder_148.894Kg` | Carriage, backrest, two tines, centre bracket | −1264…68.4; ±450; −96.35…826.65 | 398,648 / 20 MB | 398,597 / 32 MB | Carriage visual |
| `Big_Wheel_19.446Kg` | Load wheel (one, +Y side) | ±100; 350…430; ±100 | 10,016 / 0.5 MB | 10,016 / 0.65 MB | Both load wheels |
| `Castor_Wheel_6.175Kg` | Castor wheel and bracket (one, −Y side), merged | 725.2…850.2; −379…−272; −106.35…45.65 | 73,076 / 3.7 MB | 73,076 / 5.7 MB | Both castors |
| `Main_Wheel_27.866Kg` | Drive wheel with hub | ±105; −110…40; ±105 | 5,656 / 0.3 MB | 5,656 / 0.4 MB | Drive wheel |
| `Main_Wheel_Motor_72.583Kg` | Steering disc, wheel bracket, two motor-like cylinders | ±220; ±219.9; −45…180 | 4,562 / 0.2 MB | 4,562 / 0.3 MB | Steering link visual |

Mesh quality [V]: Big_Wheel, Main_Wheel and Main_Wheel_Motor are closed. Castor_Wheel has 4 non-manifold edges, Fork_Holder 405, Lifting_Part 3,425 and Body 16,540.

**Missing or uncertain:** assembly placement of the drive parts; separate castor wheel and bracket; materials and colours; sensor identities.

#### 2.3 Drawings (`meshes/drawing/`, one A3 page each, Fusion)

| File | Title block | Dimensions shown (mm) [V] | Gives | Does not give |
|---|---|---|---|---|
| `Body_702.229Kg.pdf` | LOLO 1200_2 | 1219.03/1219.3, 913.49/913.5, 1839.17, 1824.65, 878.87, 700, 651, 797, 790.72 | Envelope, castor spacing | Ground datum, meaning of the 700 spacing |
| `Lifting_Part_116.084Kg.pdf` | Lifting Part | 1652, 1571, 204.71, 169.2, 98, Ø40 | Mast part size, rod diameter | Stroke |
| `Fork_Holder_148.894Kg.pdf` | Fork Holder | 1332.42, 923, 75, 35, Ø70, Ø3.51 | Tine thickness, roller diameter | Tine width and spacing, travel |
| `Main_Wheel_Motor_72.583Kg.pdf` | Main Wheel Motor | Ø440×50, Ø90, Ø85, Ø60, 225, 185, 175, 135, 120, 100, 90, 85, 80, 40 | Drive unit shape | Motor data, mounting height |
| `Main_Wheel_27.866Kg.pdf` | Main Wheel | Ø210, 80, 142, 148, 150, R5, R30 | Drive wheel | Tyre material |
| `Big_Wheel_19.446Kg.pdf` | Left Wheel | Ø200, 80, Ø60×10 | Load wheel | Bearing details |
| `Castor_Wheel_6.175Kg.pdf` | Sheet1 | Ø100, 152, 98, 100, 107, 58, 54, Ø30 | Castor envelope | Swivel or suspension behaviour |

No drawing shows joint travel, tolerances, materials or sensors.

---

### 3. Mechanical Assembly Analysis

#### 3.1 Views of the existing CAD

These are renders of the project's STL meshes. Where the CAD gives no placement, the image caption says the placement is proposed.

![Isometric view](images/robot_description/assembly_isometric.png)

![Side view with derived ground line](images/robot_description/assembly_side.png)

![Top view](images/robot_description/assembly_top.png)

![View from the fork end](images/robot_description/assembly_fork_end.png)

#### 3.2 Chassis

[V] The Body mesh has 37 connected components. The largest includes the structure, the side housings around the load wheels (x −110…116) and the outer mast. Others form covers, the tiller and fittings. The drive end underneath is largely open.

#### 3.3 Wheels

| Item | Evidence | Conclusion | Open |
|---|---|---|---|
| Load wheels | [V] Ø200×80. Body has Ø60 circular bosses on **both** sides at x = 0, **z = −6.35**, seen at \|y\| 339–348. The wheel drawing has a Ø60×10 recess. | [D] Two load wheels, centres (0, ±390, −6.35) | Braked or free |
| Castors | [V] Ø100 wheel, width 54 (drawing). Wheel axle at (775.2, −325.5, −56.3). Ø30 top circle on the vertical line (810.2, −325.5). Ø10 circle on a horizontal axis at (837.9, ·, −2.9) and a curved slot. Body has hole patterns near x = 783 and 843, \|y\| 295. | [D] Two castors at \|y\| = 325.5 (651 spacing), with 35.0 mm offset between the top vertical line and wheel axle | Whether it swivels; whether the pivot and slot are suspension or adjustment |
| Drive wheel | [V] Ø210×80, hub toward local −Y to −110 | [D] Single wheel on the centreline | Which side the hub faces when installed |

**Ground level [D].** With ground at z = −106.35:

| Check | Height above ground |
|---|---|
| Castor wheel bottom | 0.00 mm |
| Load wheel bottom, centre at z = −6.35 | 0.00 mm |
| Tine underside | 10.00 mm |
| Tine top surface | 45.00 mm |
| Lowest Body point | 65.00 mm |

The round values and the Body axle bosses agree. The exported Big_Wheel mesh is therefore treated as 6.35 mm high. Confirm in the source assembly.

#### 3.4 Drive and steering unit

![Drive area](images/robot_description/drive_area.png)

[V] In the drive local frame:
- Disc Ø440, z 130…180, centred on the vertical axis through the origin, with a Ø60 centre bore and eight Ø10 holes on a 248 mm bolt circle.
- Bracket occupying x ±50, **y 40…120**, from z −45 up to the disc. The tyre ends at **y = +40**, so wheel and bracket meet without overlapping.
- Ø85 cylindrical feature on the **Y axis through the origin**, which is the wheel axle line.
- Ø90 vertical cylinder centred at (120.2, −120.2).

[D] The two frames form one steerable drive module. The wheel centre lies on the disc's vertical axis, so the CAD indicates **no trail and no lateral steering offset**. This matches the assumption in the tricycle kinematic model.

[V] The Body mesh contains concentric circles (Ø40–121) at exactly **(804.0, 0)** near the top cover, under the tiller. [D] This is the steering axis. It agrees with the drawing dimensions (790.72 from a reference at x ≈ 13).

[V] No counterpart of the 248 mm bolt circle was found in the Body mesh. [D] The vertical position follows only from placing the wheel on the ground: axle at **z = −1.35**, disc from z 128.65 to 178.65. With this placement, no Body geometry was found within 215 mm of the axis below z = 197.

**TBD:** which cylinder is traction and which is steering; gear or chain transmission (none is modelled); steering limits and zero direction; encoders; brake.

#### 3.5 Mast and lift mechanism

![Mast sections](images/robot_description/mast_sections.png)

![Moving parts](images/robot_description/mast_and_forks.png)

| Element | Mesh | Geometry [V] |
|---|---|---|
| Outer rails | Body | Channel profiles, x −90…13, \|y\| ≈ 250…290 |
| Cylinder barrels (2) | Body | Ø70 with Ø40 inner surface, axis x = 50.9, \|y\| = 247.8, z ≈ 102…1433 |
| Inner rails and cross-members | Lifting_Part | Profiles nested with the outer rails, x −106.5…−8, \|y\| ≈ 205…270, z −12.7…1639.3 |
| Cylinder rods (2) | Lifting_Part | Ø40, same axes as the barrels, z 67.3…1450.3 |
| Main chain sheaves | Lifting_Part | Ø109.8 circle centred at x = 25.7, z = 1527.3 |
| Main chains (2) | Lifting_Part | Planes \|y\| = 162.7. One run ends at z ≈ 1408 (x ≈ 90); the other at z ≈ 279 (x ≈ −43). |
| Chain anchors | Body | Fittings at \|y\| ≈ 140…180, x 77…104, z 1240…1424 |
| Carriage chain ends | Fork_Holder | Geometry within **1.6 mm** of both lower chain ends |
| Carriage rollers | Fork_Holder | Ø69.9, axis along Y at x = −44.0, z = 29.7 and 297.6, within the inner rails |
| Guide features | Lifting_Part / Body | Circles at (x −48.1, z 24.8) on the inner mast and (x −48.2, z 1599.8) on the outer mast |
| Third loop | Lifting_Part | One side only, y ≈ −141…−120, ends z ≈ 185 and 811. **Purpose TBD** (hose, cable or chain). |

**Interpretation [D]:**
1. Each chain runs from a fixed anchor on the outer mast, over a sheave on the inner mast, down to the carriage.
2. The cylinders raise the inner mast by `h`. Fixed chain length then raises the carriage by **`2h`**: `h` with the inner mast and `h` relative to it.
3. No separate free-lift cylinder was identified. [D] The inner mast therefore rises from the start of every lift, so overall height increases with fork height.
4. The rods appear retracted, supporting the assumption [A] that the export is the lowest fork position.

**Travel (TBD).** The rated and software limits are unknown. [D] The tightest rough geometric bound found is the chain end reaching the sheave: about `h ≤ 1.19 m`, or **fork travel ≤ about 2.38 m**. It ignores fittings, stops, cylinder seal length and required roller overlap. **Do not use it as a joint limit.**

**Tilt, reach and side-shift:** no mechanism for these was identified.

#### 3.6 Forks

[V] Each tine is a separate connected body:
- 100 wide, at y ±(175…275): 550 outer width, 350 inner gap.
- 35 thick: z −96.35…−61.35. The tip tapers from about 10.5 mm thick near x = −1255; full thickness is reached by about x = −800.
- Vertical shank x −194…−159, up to z 443.65, with a local upper hook reaching x = −129.
- **Length from shank load face to tip: 1070.0 mm** (x −194 to −1264).

A centre bracket with a sloped plate reaches x ≈ −283 within y ±70, **forward of the load face**. Its function is TBD. It affects how fully a pallet can be seated.

[D] The tines look like hook-on forks that may be repositioned by hand. No powered spacing mechanism was identified. TBD.

#### 3.7 Sensors, electronics and other items

> **Update 2026-11-30 (Step 05A):** provisional sensor frames are now in the model. `02_SENSORS.md` supersedes the candidate table, the sensor rows of the link tables and the sensor frame names in the TF diagram of this document. No sensor identity is confirmed.

**No sensor, electronic unit, battery or computer is identified by name in any asset.** The following are geometry candidates only. Appearance is not identification.

| ID | Location in CAD frame (mm) | Height above ground (m) [D] | Appearance | Identity |
|---|---|---|---|---|
| C1 | x 206…271, y ±32.5, z 1738…1782 | 1.85…1.89 | Ø65 cylinder at mast top | TBD (possibly LiDAR) |
| C2 | x 297…360, y ±24, z 1648…1704 | 1.76…1.81 | Small angled unit below C1 | TBD (possibly camera) |
| C3 | x −33…271, y −375…−320, z 1285…1488 | 1.39…1.59 | Flat panel on the −Y side | TBD (screen-like) |
| C4 | x 915…1109, y −459…455, z −26…10 | 0.08…0.12 | Curved strip around the drive end | TBD (bumper-like) |
| C5 | Near (977, ±330), low on the drive-end corners | TBD | Diamond-shaped features | TBD |
| C6 | Near (761, −295), z 834…878 | 0.94…0.98 | Mushroom-shaped knob | TBD (button-like) |
| C7 | x 675…865, y ±212, z 780…1423 | 0.89…1.53 | Tiller handle | Manual control [D] |

No battery, motor controller or wiring is represented in a way that can be identified.

---

### 4. Robot Dimensions and Mechanical Parameters

CAD frame; millimetres. "Measured" means measured on the CAD mesh.

| Parameter | Value | Source | Class |
|---|---|---|---|
| Overall length with forks | 2373.1 | Mesh bounds x −1264…1109.1 | [V] assembled bounds |
| Body length | 1219.14 (drawing 1219.03/1219.3) | Mesh, drawing | [V] |
| Overall width | 913.5 | Mesh, drawing | [V] |
| Overall height above ground, lowered | 1889.65 | Top 1783.3 + 106.35 | [D] |
| Body mesh height | 1824.65 | Mesh, drawing | [V]; drawing also shows 1839.17, unexplained (TBD) |
| Enclosure side-wall half-width | about 407.5 | Section | [V] approx. |
| Ground clearance, lowest Body point | 65.0 | §3.3 | [D] |
| Wheelbase (load axle to steering axis) | 804.0 | Body circle | [D] |
| Load-wheel track (centre to centre) | 780 | One mesh at y 390, symmetric bosses | [D] |
| Load wheel diameter × width | 200 × 80 | Drawing, mesh | [V] |
| Drive wheel diameter × width | 210 × 80 | Drawing, mesh | [V] |
| Castor diameter × width | 100 × 54 | Drawing; diameter also fitted | [V] |
| Castor lateral spacing | 651 | Drawing; mesh −325.5 | [V] spacing, [D] second position |
| Castor vertical line / wheel axle x | 810.2 / 775.2 | Fits | [V] features |
| Fork length (load face to tip) | 1070.0 | Tine bodies | [V] |
| Fork width / thickness | 100 / 35 | Mesh; 35 also on drawing | [V] |
| Fork outer width / inner gap | 550 / 350 | Mesh | [V] |
| Fork load-face x | −194.0 | Section | [V] |
| Fork top / underside above ground, lowered | 45.0 / 10.0 | §3.3 | [D] |
| Carriage width / height | 900 / 923 | Mesh, drawing | [V] |
| Fork spacing adjustment | TBD | No actuator identified | TBD |
| Inner mast height | 1652 | Mesh, drawing | [V] |
| Carriage travel per mast travel | 2 : 1 | §3.5 | [D] |
| Mast travel, fork travel, lift speed | TBD | | TBD |
| Steering range and rate | TBD | | TBD |
| Sensor types and positions | TBD | §3.7 candidates only | TBD |
| Mass, centre of mass, payload | TBD | §9 | TBD |

Reeman product values are deliberately absent; they describe a different machine.

---

### 5. CAD-to-URDF Conversion Strategy

URDF uses metres, kilograms and radians. Axes follow [REP-103](https://github.com/ros-infrastructure/rep/blob/master/rep-0103.rst).

#### 5.1 Frame choices

| Choice | Decision [R] | Reason |
|---|---|---|
| `base_link` origin | **The CAD assembly origin** | Assembly-frame meshes need no hidden offsets. It lies on the load-wheel axle in x and y, **6.35 mm above the axle** in z. |
| Forward | +X toward the drive wheel | Required by the `tricycle_controller` geometry (architecture F1). The robot reverses into pallets. Needs your confirmation. |
| `base_footprint` | Ground projection of `base_link`: `base_link` is at z = +0.10635 | Ground becomes z = 0 |

Conversion: `URDF position = CAD position (mm) / 1000`, then expressed relative to the parent link. Height above ground = `(z_CAD + 106.35) / 1000`.

#### 5.2 Steps (for the user)

1. Confirm the blocking items in §16.2, or approve written placeholders.
2. Preserve the original CAD files unchanged.
3. Produce simplified visual meshes as new files (§8).
4. Write dimensions once, in a Xacro properties file, each commented with its source and class.
5. Build the chain link by link: chassis, drive, load wheels, castors, mast, carriage.
6. Check each addition in RViz against §15 before continuing.
7. Add collision, then inertial data, then ros2_control and Gazebo tags.

Do not use an automatic CAD-to-URDF exporter on these meshes: they carry no joints or assembly structure.

---

### 6. Link Architecture

#### 6.1 Links

| Link | Contents (visual) | Why it is a separate link |
|---|---|---|
| `base_footprint` | none | Ground reference; root; no inertial |
| `base_link` | Body: chassis, outer mast, barrels, covers, tiller, fittings | Main rigid body |
| `load_wheel_left_link`, `load_wheel_right_link` | Big_Wheel | Rotate |
| `steering_link` | Main_Wheel_Motor | Rotates about the steering axis |
| `drive_wheel_link` | Main_Wheel | Spins |
| `castor_left_link`, `castor_right_link` | Castor_Wheel (whole) | Version 1: fixed. Separate for collision and friction settings and a later joint upgrade. |
| `mast_inner_link` | Lifting_Part | Translates |
| `fork_carriage_link` | Fork_Holder, including both tines | Translates relative to the inner mast |
| `fork_heel_frame` | none | Load reference: centreline, load face, tine top |
| `fork_tip_frame` | none | Insertion reference: centreline, tip plane, tine top |
| sensor links | TBD | One per **confirmed** sensor; a camera also needs an optical frame |

**Not separate links:**
- **Left and right forks:** no relative motion is shown. They stay in `fork_carriage_link`. Add links only if powered spacing or side-shift is confirmed.
- **Outer mast and cylinder barrels:** fixed, so part of `base_link`.
- **Rods:** move with the inner mast.
- **Chains, sheaves, mast rollers, tiller:** no TF or physics need.

#### 6.2 Future castor upgrade

If the castors swivel and this matters, add `castor_*_swivel_link` and `castor_*_wheel_link`. This needs a re-export that separates wheel and bracket, because they are one connected mesh. Any suspension pivot needs its own confirmed joint.

---

### 7. Joint Architecture

#### 7.1 Hierarchy

```mermaid
flowchart TB
    BF["base_footprint"] -->|"fixed"| BL["base_link"]
    BL -->|"continuous"| LWL["load_wheel_left_link"]
    BL -->|"continuous"| LWR["load_wheel_right_link"]
    BL -->|"revolute Z"| ST["steering_link"]
    ST -->|"continuous Y"| DW["drive_wheel_link"]
    BL -->|"fixed in v1"| CL["castor_left_link"]
    BL -->|"fixed in v1"| CR["castor_right_link"]
    BL -->|"prismatic Z, actuated"| MI["mast_inner_link"]
    MI -->|"prismatic Z, mimic 1:1"| FC["fork_carriage_link"]
    FC -->|"fixed"| FH["fork_heel_frame"]
    FC -->|"fixed"| FT["fork_tip_frame"]
```

#### 7.2 Joint table

Origins are relative to the parent frame, in metres, at zero joint position. All origin rotations are zero unless stated.

| Joint | Parent → child | Type | Axis | Origin x, y, z | Range | Purpose | Evidence |
|---|---|---|---|---|---|---|---|
| `base_footprint_joint` | base_footprint → base_link | fixed | – | 0, 0, 0.10635 | – | Ground offset | [D] K2 |
| `load_wheel_left_joint` | base_link → load_wheel_left_link | continuous | 0 1 0 | 0, 0.390, −0.00635 | unlimited | Passive rolling | [D] |
| `load_wheel_right_joint` | base_link → load_wheel_right_link | continuous | 0 1 0 | 0, −0.390, −0.00635 | unlimited | Passive rolling | [D] |
| `steering_joint` | base_link → steering_link | revolute | 0 0 1 | 0.804, 0, −0.00135 | **TBD** | Steering | Axis [D]; z from ground contact |
| `drive_wheel_joint` | steering_link → drive_wheel_link | continuous | 0 1 0 | 0, 0, 0 | unlimited | Traction | [D] K3; powered status TBD |
| `castor_left_joint` | base_link → castor_left_link | fixed | – | 0.7752, 0.3255, −0.05635 | – | Support (simplified) | [D]; real motion TBD |
| `castor_right_joint` | base_link → castor_right_link | fixed | – | 0.7752, −0.3255, −0.05635 | – | Support (simplified) | [D] |
| `mast_lift_joint` | base_link → mast_inner_link | prismatic | 0 0 1 | 0, 0, 0 | lower 0 [A]; upper **TBD** | Lift actuation `h` | [D] K1 |
| `fork_carriage_joint` | mast_inner_link → fork_carriage_link | prismatic, mimic `mast_lift_joint`, multiplier 1, offset 0 | 0 0 1 | 0, 0, 0 | same as above | Chain-driven carriage | [D] 2:1 reeving |
| `fork_heel_joint` | fork_carriage_link → fork_heel_frame | fixed, yaw π | – | −0.194, 0, −0.06135 | – | Load reference | [V] geometry |
| `fork_tip_joint` | fork_carriage_link → fork_tip_frame | fixed, yaw π | – | −1.264, 0, −0.06135 | – | Insertion reference | [V] geometry |

The heel and tip frames are rotated so their **X axis points in the insertion direction**.

**Fork height:** `tine top above ground = 0.045 + 2·h` metres, where `h` is `mast_lift_joint`.

**Positive directions:** positive steering turns the +X heading toward +Y; positive wheel rotation rolls toward +X at zero steering; positive lift is up.

**Limits.** URDF requires effort and velocity limits on revolute and prismatic joints. All real values are TBD. For visualization only, you may approve placeholders marked [A] in the code, for example steering ±1.5708 rad and `h` from 0 to 0.50 m, with arbitrary effort and velocity. They must not reach control or hardware configuration.

#### 7.3 Change from the Step 03 architecture

The architecture assumed one `fork_lift_joint` and a static `mast_link`. [R] Replace them with `mast_lift_joint`, the mimic `fork_carriage_joint`, and no `mast_link`, because the outer mast belongs to `base_link`. `fork_supervisor` converts between fork height and `h`. The public fork interface still uses **fork height**.

| Option | For | Against |
|---|---|---|
| Two joints with mimic **(recommended)** | Shows true mast height for collision checking; matches the mechanism | Needs mimic support across the stack; controller units are half the fork height |
| One carriage joint, mast static | Simplest; commanded value equals fork travel | Wrong mast geometry and height while raised |
| Two independently commanded joints | No mimic dependence | Invents an actuator and can drift from the real coupling |

---

### 8. Mesh Integration Strategy

#### 8.1 Scale and format

| Format | Content [V] | Result if used directly |
|---|---|---|
| STL | Millimetres | Needs `scale="0.001 0.001 0.001"` |
| DAE | Millimetre vertices, unit declared as 1 m, node scale 0.01, Z up, no materials | [D] Likely **10× too large** if the loader honours the file. Not tested. A URDF scale of 0.1 might compensate, but behaviour can differ between loaders. |

**[R]** Do not use the current DAE files. For derived meshes, export **in metres with transforms applied**. Binary STL with URDF materials is sufficient, since the current DAEs add no appearance. Use DAE only if multiple colours per link are wanted, and then verify scale in both RViz and Gazebo.

#### 8.2 Origins and placement

**[R]** Keep each derived mesh in its original coordinates, changing only units and triangle count. Place it with the visual origin. This keeps derived files traceable to the CAD.

Visual origin = pose that maps mesh coordinates into the link frame, in metres:

| Link | Mesh | Visual origin xyz | rpy | Note |
|---|---|---|---|---|
| `base_link` | Body | 0, 0, 0 | 0 0 0 | |
| `mast_inner_link` | Lifting_Part | 0, 0, 0 | 0 0 0 | |
| `fork_carriage_link` | Fork_Holder | 0, 0, 0 | 0 0 0 | |
| `load_wheel_left_link` | Big_Wheel | 0, −0.390, 0 | 0 0 0 | Mesh centre is at y = +0.390, z = 0 |
| `load_wheel_right_link` | Big_Wheel | 0, 0.390, 0 | 0 0 π | Rotated, not mirrored; keeps the recess inward |
| `castor_right_link` | Castor_Wheel | −0.7752, 0.3255, 0.05635 | 0 0 0 | Exported position |
| `castor_left_link` | Castor_Wheel | −0.7752, 0.3255, 0.05635 | 0 0 0 | Same offset: the link is 0.651 m toward +Y [D] |
| `steering_link` | Main_Wheel_Motor | 0, 0, 0 | 0 0 0 or π (TBD) | Side on which the bracket sits |
| `drive_wheel_link` | Main_Wheel | 0, 0, 0 | match `steering_link` | Hub opposite the bracket |

Never use negative scale to mirror a mesh; it can invert surface normals.

#### 8.3 Visual simplification

Triangle budgets are starting targets [R], to adjust after viewing.

| Mesh | Now | Target | Approach |
|---|---|---|---|
| Body | 1.97 M | ≤ 100 k | Remove hidden internals, fasteners and fine detail, then decimate |
| Lifting_Part | 2.71 M | ≤ 40 k | The two main chain bodies and third loop hold about 1.7 M triangles. Replace them with thin strips or remove them. |
| Fork_Holder | 399 k | ≤ 30 k | Decimate; keep tine faces and silhouette exact |
| Castor_Wheel | 73 k | ≤ 5 k | Decimate |
| Others | 5–10 k | keep | Scale only |

Chain runs are part of the inner-mast mesh. In animation they move rigidly with it, which is visually inaccurate. Removing them or leaving this limitation are both acceptable for version 1.

After simplification, check envelope bounds against the original: within 2 mm generally, and tighter on fork surfaces.

#### 8.4 Collision geometry

**[R] Use primitives. Do not use any original mesh for collision.** Values below are approximate envelopes in the CAD frame, in metres, to be refined visually. Convert them to link-relative poses.

| Link | Element | Shape | x range | y range | z range |
|---|---|---|---|---|---|
| base_link | Enclosure | box | 0.120 … 1.065 | ±0.408 | 0.100 … 0.880 |
| base_link | Side beams, drive-end skirt | boxes | fit to mesh | ±(0.29 … 0.45) | −0.041 … 0.100 |
| base_link | Load-wheel housings (2) | box | −0.110 … 0.116 | ±(0.320 … 0.450) | fit above the wheel |
| base_link | Drive-end strip C4 | 3 boxes following the curve | 0.915 … 1.109 | −0.459 … 0.455 | −0.026 … 0.010 |
| base_link | Outer rails (2) | box | −0.090 … 0.013 | ±(0.250 … 0.290) | −0.012 … 1.640 (fit) |
| base_link | Barrels (2) | cylinder r 0.035 | axis 0.0509 | ±0.2478 | 0.102 … 1.433 |
| base_link | Tiller | box | 0.675 … 0.865 | ±0.212 | 0.780 … 1.423 |
| base_link | Mast-top equipment | boxes | fit C1–C3 | | 1.285 … 1.783 |
| mast_inner_link | Inner rails (2) | box | −0.1065 … −0.008 | ±(0.205 … 0.270) | −0.0127 … 1.639 |
| mast_inner_link | Top cross-member | box | fit | ±0.270 | fit near top |
| fork_carriage_link | Backrest and carriage plate | box(es) | −0.194 … −0.119 (fit) | ±0.450 | −0.045 … 0.827 |
| fork_carriage_link | Tine blades (2) | box, plus tapered tip hull | −1.264 … −0.159 | ±(0.175 … 0.275) | −0.09635 … −0.06135 |
| fork_carriage_link | Tine shanks (2) | box | −0.194 … −0.159 | ±(0.175 … 0.275) | −0.096 … 0.444 |
| fork_carriage_link | Centre bracket | box or hull | −0.283 … −0.159 | ±0.070 | fit |
| wheel links | Wheels | cylinder, axis Y (rotate π/2 about X) | radii 0.100 (load), 0.105 (drive); length 0.080 |||
| castor links | Contact | sphere r 0.050 at the link origin | low friction (§13) |||
| steering_link | Disc | cylinder r 0.220, length 0.050 | optional; it lies inside the chassis outline |||

- A single blunt box per tine hides the tip taper and affects pallet insertion. Use a tapered convex shape for the tip if insertion contact matters.
- Overlapping chassis, mast and carriage collisions are expected. Keep model self-collision off.
- The enclosure and beams must not touch the ground or the wheels' contact areas.

#### 8.5 File organization and paths

| Location | Content | Installed |
|---|---|---|
| `meshes/visual/` | Simplified meshes, metres | yes |
| `meshes/collision/` | Only meshes that primitives cannot replace | yes |
| originals | Current `stl/`, `dae/`, `drawing/` | **no** |

References take the form `package://lolo_description/meshes/visual/base_link.stl`. They resolve only after the directories are installed by `CMakeLists.txt`. No absolute or user paths. Gazebo must also resolve these URIs; verify its resource path setup.

The originals total hundreds of megabytes, so installing all of `meshes/` would copy them. [R] Either keep them where they are and install only the two new folders, or move them to a workspace folder such as `cad/original/`. Moving them is your decision. Three files exceed GitHub's 100 MB limit, so settle Git LFS or external storage before the first commit. Record each derived file's source, tool, settings and triangle count in a short manifest.

---

### 9. Inertial Properties

#### 9.1 Status: no usable inertial data exists

[D] Each filename mass divided by its mesh volume gives about 7,570–7,860 kg/m³, close to solid steel. These look like CAD default-material results. Volumes of the open meshes are also unreliable. **Do not use the filename masses as physical values.** The assets contain no centre-of-mass or inertia tensor data.

A uniform-density centroid computed from a mesh is **not** a centre of mass, so none is given here.

#### 9.2 Required data

For every moving or structural link: mass, centre of mass in the link frame, and the inertia tensor about the centre of mass, with its orientation.

| Link | Importance | Can CAD supply it? | Preferred source |
|---|---|---|---|
| `base_link` | Critical: stability and traction. Includes outer mast, battery, electronics. | Only with correct materials and all internal parts | Weigh the vehicle; axle load measurements; tilt test or competent analysis for centre of mass height |
| `mast_inner_link` | High: raises the centre of mass | With real materials; rods, chains, oil | Weighing or supplier data plus CAD |
| `fork_carriage_link` | High: moves far, and overhangs | With real materials | Weighing plus CAD |
| `drive_wheel_link`, `steering_link` | Medium: traction and steering response | With motor and gearbox data | Supplier data plus CAD |
| Load wheels, castors | Low, but must be physically valid | With tyre and hub materials | Supplier data or weighing |
| Pallet and load models | Critical for simulation of handling | Not in CAD | Defined test cases |
| Payload | Critical | No | Requirement and stability analysis |

CAD can calculate mass properties **only after** materials or measured masses are assigned per part. Ask for a CAD mass-properties report per link, stating units and reference point.

#### 9.3 Placeholders for simulation

If real data is unavailable, you may approve estimates:
- Store them in one file, `config/inertial_estimates.yaml`, with the method and the word ESTIMATE on every entry.
- Calculate tensors from primitive shapes. Solid box: `Ixx = m(y² + z²)/12`, and similarly for the other axes. Solid cylinder with axis `a`: `Ia = m·r²/2`, others `m(3r² + L²)/12`. Combine parts with the parallel-axis theorem.
- Require positive mass, positive principal moments and `I1 + I2 ≥ I3`.
- Avoid extreme mass ratios between connected links, which can destabilize physics.
- Do not use estimated results for load rating, stability or hardware tuning.

#### 9.4 Stability

[D] The fork load face is 0.194 m beyond the load-wheel axle, and the tines reach 1.264 m beyond it. No exported structure supports them. A load 500 mm from the face sits **0.694 m outside the axle**. Capacity and stability remain **TBD**. Correct-looking simulation does not resolve this.

---

### 10. Xacro Package Structure

#### 10.1 Proposed tree

```
src/lolo_description/
├── CMakeLists.txt            # add install() rules
├── package.xml               # description; runtime dependencies
├── LICENSE
├── urdf/
│   ├── lolo.urdf.xacro       # top level: arguments, includes, assembly
│   ├── properties.xacro      # dimensions, once, with source and class
│   ├── materials.xacro
│   ├── inertial_macros.xacro
│   ├── chassis.xacro         # base_footprint, base_link
│   ├── drivetrain.xacro      # steering, drive wheel, load wheels, castors
│   ├── mast_fork.xacro       # inner mast, carriage, fork frames
│   ├── sensors.xacro         # empty until sensors are confirmed
│   ├── ros2_control.xacro
│   └── gazebo.xacro          # Gazebo-only tags, conditional
├── meshes/
│   ├── visual/
│   └── collision/
├── config/
│   ├── inertial_estimates.yaml   # only if approved
│   └── display_joints.yaml       # optional GUI settings
├── launch/
│   └── display.launch.py
├── rviz/
│   └── display.rviz
└── docs/MESH_MANIFEST.md     # origin of each derived mesh
```

The empty `include/` and `src/` template folders are unnecessary for a description package; removing them is optional. Wheels and drivetrain share one file because their dimensions are linked. Files may be split later if they grow.

#### 10.2 Xacro arguments

| Argument | Purpose |
|---|---|
| `use_ros2_control` | Include control tags (off for plain visualization) |
| `use_sim` | Select Gazebo hardware plugin and include Gazebo tags; otherwise the future hardware plugin |
| `controllers_file` | Controller YAML path, **supplied by the caller** so description does not depend on `lolo_controller` |

Use a `prefix` or namespace argument only if multi-robot operation is approved.

#### 10.3 Package rules

- Runtime dependencies: `xacro`, `robot_state_publisher`, `joint_state_publisher_gui`, `rviz2`.
- No controller code and no controller YAML here. All drive, steering, wheel and fork **control** belongs to `lolo_controller`.
- No `lolo_forklift_controller` package.
- Worlds and pallets belong to `lolo_gazebo`.

---

### 11. TF2 Frame Architecture

#### 11.1 Tree

```mermaid
flowchart TB
    map -->|"SLAM or AMCL"| odom
    odom -->|"controller or EKF"| base_footprint
    base_footprint -->|"static"| base_link
    base_link --> load_wheel_left_link
    base_link --> load_wheel_right_link
    base_link --> steering_link
    steering_link --> drive_wheel_link
    base_link -->|"static"| castor_left_link
    base_link -->|"static"| castor_right_link
    base_link --> mast_inner_link
    mast_inner_link --> fork_carriage_link
    fork_carriage_link -->|"static"| fork_heel_frame
    fork_carriage_link -->|"static"| fork_tip_frame
    base_link -.->|"TBD, static"| laser_frame
    base_link -.->|"TBD, static"| imu_link
    base_link -.->|"TBD, mount"| camera_link
    camera_link -.->|"static"| camera_optical_frame
```

#### 11.2 Publishers

| Transforms | Static or dynamic | Publisher |
|---|---|---|
| `map → odom` | dynamic | `slam_toolbox` while mapping **or** AMCL while localizing |
| `odom → base_footprint` | dynamic | `tricycle_controller` **or** EKF, exactly one |
| All fixed URDF joints | static (`/tf_static`) | `robot_state_publisher` |
| Wheels, steering, mast, carriage | dynamic (`/tf`) | `robot_state_publisher`, from `/joint_states` |

- `robot_state_publisher` receives the processed Xacro as `robot_description`.
- `/joint_states` has **one source per mode**: `joint_state_publisher_gui` for display, or `joint_state_broadcaster` with control. Never both.
- No extra static transform publishers for anything in the URDF, and no separate fork TF node.
- Display mode has no `map` or `odom`; use `base_footprint` as the fixed frame.
- [V] [REP-105](https://github.com/ros-infrastructure/rep/blob/master/rep-0105.rst): odometry supplies the continuous transform below `odom`; localization publishes `map → odom`.
- With the controller as publisher, set `base_frame_id: base_footprint` and `enable_odom_tf: true`. With an EKF, disable controller TF.

#### 11.3 Fork motion in TF

When `h` changes, `mast_inner_link` rises by `h` relative to `base_link`, and `fork_carriage_link` by a further `h`. The heel and tip frames follow, rising `2h`. A carriage-mounted sensor would move with them; a mast-mounted one would move by `h` only if mounted on the inner mast.

Verify that the selected joint-state source and `robot_state_publisher` both handle the mimic joint.

---

### 12. ros2_control Integration Design

#### 12.1 Joints

| Joint | Actuated | Command interface | State interfaces | Controller |
|---|---|---|---|---|
| `steering_joint` | yes [D] | position | position | `tricycle_controller` (candidate) |
| `drive_wheel_joint` | yes [D] | velocity | position, velocity | same |
| `mast_lift_joint` | yes [D] | position (hardware may need velocity or valve control) | position, velocity | one fork controller; evaluate `joint_trajectory_controller` |
| `fork_carriage_joint` | no (chain) | **none** | position, velocity | none |
| load wheels | no | none | position, velocity | none |
| castors (v1) | fixed | none | none | none |
| all other joints | fixed | none | none | none |

Controllers: `joint_state_broadcaster`, one drive controller and one fork controller. Not one per joint.

- [V] [gz_ros2_control](https://control.ros.org/jazzy/doc/gz_ros2_control/doc/index.html) supports mimic joints; a mimic joint must have no command interface, and may have state interfaces.
- **Change from Step 03:** it modelled the load wheels as static at first. [R] Use passive `continuous` joints with state-only interfaces, so they roll in physics and have TF. Fixed wheel collisions would have to slide.

#### 12.2 Controller parameters from the description

| Parameter | Value | Class |
|---|---|---|
| `traction_joint_name` | `drive_wheel_joint` | [R] |
| `steering_joint_name` | `steering_joint` | [R] |
| `wheelbase` | 0.804 m | [D] |
| `wheel_radius` | 0.105 m nominal | CAD [V]; loaded rolling radius TBD |

[V] [tricycle_controller](https://control.ros.org/jazzy/doc/ros2_controllers/tricycle_controller/doc/userdoc.html) takes `TwistStamped` and drives one traction-and-steering wheel. Its stop-time steering behaviour is covered in architecture §8.4. Controller YAML lives in `lolo_controller`.

#### 12.3 Simulation versus hardware

| Item | Simulation | Hardware |
|---|---|---|
| `<hardware>` plugin | `gz_ros2_control/GazeboSimSystem` | Future plugin in `lolo_controller` |
| Controller manager | Created by `gz_ros2_control::GazeboSimROS2ControlPlugin` | `ros2_control_node` |
| Actuated joint feedback | Simulated | Encoders and fork sensor (TBD) |
| Mimic carriage state | Simulated | Computed from the lift feedback; it hides chain slack or failure unless separately sensed |
| Passive wheel states | Simulated | No sensor expected: the hardware layer must supply a defined display value, or TF for those links will be missing |
| Homing, limit switches, brake, pressure | Optional models | Required design inputs (TBD) |

Joint names, units and signs are identical in both. The real lift may be hydraulic; position command in simulation does not prove it can be controlled that way.

---

### 13. Gazebo Integration Design

Target: Gazebo Harmonic with ROS 2 Jazzy.

| Topic | Design |
|---|---|
| Files | Description holds model and robot-specific Gazebo tags; `lolo_gazebo` holds worlds, spawn, bridge and pallets |
| Control | `gz_ros2_control` only. **No** native diff-drive or joint-position plugins on the same joints. |
| Spawn | Root `base_footprint` on the ground plane, with at most a very small drop |
| Wheel contact | Drive and load wheels use cylinder collisions with friction set per surface (values TBD) |
| Castors | Version 1: fixed spheres with near-zero friction |
| Five contacts | Five rigid contacts are over-constrained and may unload the drive wheel. Start with castors at nominal height. If traction is erratic, test a small castor clearance (an [A] value, documented) or model compliance after the suspension is confirmed. Raising castors changes lateral support, so treat it as a simulation simplification. |
| Fixed joints | [A] URDF-to-SDF conversion may merge fixed-joint links into their parents. Verify the converted model; preserve joints or set friction on the correct collision as needed. |
| Mast | Prismatic joints need effort, velocity and damping values (TBD placeholders). Test mimic behaviour **under load** with the selected physics engine. |
| Self-collision | Off |
| Pallet handling | Compare real contact friction with an attach/detach joint. Attachment is more stable but cannot validate insertion, slip or load stability. Belongs to a later stage. |
| Sensors | Add only after identification, with the Gazebo sensor system plugins and bridge entries. A **simulation-only placeholder sensor** needs approval and a name or comment that marks it as such. |
| Time | `use_sim_time` on all ROS nodes; one `/clock` bridge |

#### Future Nav2 inputs

| Input | Value |
|---|---|
| Robot base frame | `base_footprint` |
| Unloaded outline [D] | Enclosing rectangle x −1.264…1.109, y ±0.459 before safety margin. A fitted polygon may follow the contour. |
| Loaded outline | Depends on pallet size and seating depth (TBD) |
| Overhead height [D] | 1.89 m lowered; increases with lift |
| Sensors | Coverage of −X travel, forks and load is required; TBD |

---

### 14. RViz Visualization Design

`display.launch.py` (to be written by you):
1. Process `lolo.urdf.xacro` with `use_ros2_control:=false`.
2. Start `robot_state_publisher`.
3. Start `joint_state_publisher_gui`.
4. Start RViz with `display.rviz`.

| RViz setting | Value |
|---|---|
| Fixed frame | `base_footprint` |
| Grid | XY at z = 0, representing ground |
| RobotModel | Visual on; a saved toggle for collision |
| TF | On, with selectable frame names |

Expected sliders: `steering_joint`, `drive_wheel_joint`, both load wheels, and `mast_lift_joint`. The carriage should follow without its own independent control.

Sensor visualization is added per confirmed sensor (frame, then data).

#### 14.1 First milestone (M1): valid static description

| Required | Not required |
|---|---|
| Xacro processes; `check_urdf` accepts the tree | Gazebo |
| Correct scale and placement of all seven parts | Real inertial values |
| Joints in §7 move on the correct axes | ros2_control |
| Fork carriage rises twice as far as the base-relative mast travel | Final joint limits |
| Primitive collisions reviewed in RViz | Sensors |
| Install rules and `package://` paths work from an installed workspace | Simplified collision hulls beyond primitives |

M1 can use approved placeholders. **M2** adds inertial estimates and stable Gazebo resting behaviour. **M3** adds ros2_control motion. **M4** adds confirmed sensors.

For M1, the original STL files with 0.001 scale could be used briefly if your machine can load them [A]; simplified meshes are required before M2.

---

### 15. Engineering Validation Plan

You run these after implementation and share the output or screenshots. None was run for this design. Typical tools: `xacro`, `check_urdf` and `urdf_to_graphviz` [V, installed], RViz, `tf2_tools view_frames`, `tf2_echo`, `gz sdf`, and `ros2 control` commands where available. Write any generated files outside the source tree.

| # | Test | Purpose | Expected result |
|---|---|---|---|
| 1 | CAD and mesh scale | Catch unit errors | In `base_footprint`: load-wheel top 0.200 m, drive-wheel top 0.210 m, width 0.9135 m, top 1.890 m, length 2.373 m, each within about 2 mm plus rounding |
| 2 | Link and joint hierarchy | Match §6–7 | One root, one parent per link, no unexpected links |
| 3 | Orientation and origin | Catch misplaced meshes | All five wheels' lowest points at z = 0; forks toward −X; wheels spin about their centres without wobble; parts line up as in the §3 views |
| 4 | Visual and collision | Collision covers the robot without false contact | Collision overlay covers the envelope and tines; no collision geometry below ground; tine top at 0.045 m and underside at 0.010 m |
| 5 | Inertial properties | Physical validity | Every moving link has positive mass and a valid tensor; ground links as designed; estimates labelled; no filename mass used |
| 6 | Joint axes and limits | Correct motion | Positive steering turns toward +Y; positive wheel speed rolls toward +X; at `h` = 0.10 m the inner mast rises 0.100 m and the tine top is at 0.245 m; limits stop motion |
| 7 | TF consistency | One connected tree | `tf2_echo base_footprint fork_tip_frame` shows x −1.264, z 0.045 at `h` = 0; no duplicate publishers or missing-transform warnings |
| 8 | URDF/Xacro syntax | Valid model in all argument combinations | Xacro and `check_urdf` succeed for display, simulation and hardware variants (hardware once its plugin tags are defined) |
| 9 | RViz | Visual acceptance | No missing meshes or errors; collision toggle works; sliders move only intended joints; carriage follows |
| 10 | Gazebo compatibility | Stable physics | SDF conversion without relevant errors; frames and friction preserved; rests level without jitter, sinking or creep; drive wheel keeps contact; lift and carriage stay coupled under load |
| 11 | ros2_control readiness | Interfaces match design | Interfaces as in §12; mimic joint has no command interface; controllers activate; one `/joint_states` source; no unclaimed or doubly claimed command joints |
| 12 | Installed-path check | Portability | Model loads from the installed workspace with no absolute paths |

Record each result with date, file versions and evidence. A derived value stays unconfirmed even when the model passes: **these tests prove agreement with this design, not with a physical robot.**

---

### 16. Missing Information and Engineering Risks

#### 16.1 Missing CAD and mechanical information

| Item | Why needed |
|---|---|
| Full assembly with joints (STEP or Fusion) | Confirms drive placement, wheel heights and axes |
| Load wheel 6.35 mm offset | Confirms ground level K2 |
| Castor kinematics | Swivel, suspension, trail |
| Castor wheel and bracket as separate bodies | Needed only for moving castors |
| Third mast loop, centre bracket, C1–C7 | Identification, collision and sensing |
| Straddle or support legs, or confirmation of none | Stability |
| Materials or measured masses | Inertial data |
| Battery, electronics, hydraulic components | Mass and centre of mass |

#### 16.2 Questions

**Needed to finalize the description:**
1. Is the CAD complete, with no support legs missing?
2. Confirm the drive layout: is the single +X wheel both driven and steered?
3. Is +X "forward"?
4. Confirm the drive-unit height, steering axis, bracket side and ground level.
5. Confirm the duplex mast and 2:1 reeving. What is the fork travel?
6. Do the castors swivel or have suspension?
7. May M1 and M2 use labelled placeholder limits and inertial estimates?

**Needed later:** steering range and rate; motors, encoders and transmission; lift actuation and sensing; sensor list and poses; tine adjustment; materials and masses; pallet type.

#### 16.3 Risks

| ID | Risk | Effect | Mitigation |
|---|---|---|---|
| DR-01 | Payload stability unknown | Unsafe or invalid design | Resolve before any capacity claim (§9.4) |
| DR-02 | Drive-unit height is inferred | Wrong ground contact | Confirm from assembly; keep as one property |
| DR-03 | Mast interpretation or travel wrong | Wrong fork motion and collisions | Confirm with mechanical source; test K1 against the real mechanism |
| DR-04 | Castor behaviour unknown | Wrong footprint of contact and handling | Simplified v1; upgrade after confirmation |
| DR-05 | Five-contact physics | Jitter, lost traction | §13 tests |
| DR-06 | Mimic joint behaves differently under load | Mast and carriage separate | Early physics test; fallback is a coordinated two-joint control or a single-joint model, approved first |
| DR-07 | Mesh scale or heavy meshes | Wrong size, poor performance | Metre exports, budgets, primitives |
| DR-08 | Invented or default inertia treated as real | Misleading tuning and stability | §9.3 labelling |
| DR-09 | Simplification alters fork or sensor geometry | Docking errors | Bound checks against originals |
| DR-10 | Large originals installed or committed | Slow builds, unpushable repository | §8.5 |
| DR-11 | Tricycle controller assumptions fail on the real drive | Odometry and path error | K3 confirmation; stage 3 tests |
| DR-12 | CAD differs from the built robot | All geometry off | Measure the physical robot before hardware work |

#### 16.4 Updates needed in earlier documents

These documents were **not modified**. Proposed updates, for your approval:

| Document | Current statement | Update | Type |
|---|---|---|---|
| Overview §3.2, §3.3 | Ground ≈ −100; tine top ≈ 39 mm and underside ≈ 4 mm above ground | −106.35; 45 mm and 10 mm [D] | Correction |
| Overview §5.3 item 8 | Unresolved castor and load-wheel floor mismatch | Explained by the load-wheel mesh height [D] | Correction |
| Overview §3.4 | About 1.88 m high | About 1.89 m | Correction |
| Overview §3.5, fork heel | Heel about x −190 | −194 [V] | Refinement |
| Overview §3.3 | Lifting_Part "likely a moving stage"; stages unknown | Duplex with 2:1 reeving [D] | Refinement |
| Overview AD-5; architecture §7.2, §7.3, §8.3 | One `fork_lift_joint`, `mast_link` | §7.3 of this document | Design change |
| Architecture §7.2, §7.3 | Load wheels static in v1 | Passive continuous (§12.1) | Design change |
| Architecture §7.3 | `base_footprint → base_link` z ≈ 0.100 | 0.10635 [D] | Correction |

---

### 17. Recommendations and Next Steps

1. **Approve or amend** the base frame, forward direction, link and joint tables, and the duplex mast model.
2. Answer §16.2 questions 1–7, or approve placeholders for them.
3. Ask for the source assembly in STEP or Fusion. It would resolve most [D] items.
4. Decide where original CAD lives and how large files are stored, then put the workspace under version control.

#### Recommended implementation order (user implements)

| Order | Work | Check |
|---|---|---|
| 1 | Package metadata, folders, install rules | Tests 12 (initial) |
| 2 | Properties, `base_footprint`, `base_link`, display launch, RViz | Tests 1, 8, 9 |
| 3 | Load wheels and drive module | Tests 2, 3, 6 |
| 4 | Castors (fixed) | Test 3 |
| 5 | Inner mast, carriage, fork frames | Tests 6, 7 |
| 6 | Simplified visual meshes (can start earlier, in parallel) | Tests 1, 3 |
| 7 | Collision primitives | Test 4 → **M1** |
| 8 | Approved inertial estimates and Gazebo tags | Tests 5, 10 → **M2** |
| 9 | ros2_control tags, with `lolo_controller` and `lolo_gazebo` stages | Test 11 → **M3** |
| 10 | Confirmed sensors | Tests 7, 9, 10 → **M4** |

Steps 8–10 reach into later roadmap stages and need their own approval. Step 05 has not been started.

## Part 2: Step 05 — URDF/Xacro Implementation and RViz Visualization

**Date:** 2026-11-27  
**Status:** Implemented and tested on the development computer. **Awaiting review.** Step 06 has not been started.  
**Design:** [01_ROBOT_DESCRIPTION.md](#part-1-lolo-amr-forklift--robot-description-design)

Tags: **[V]** read from a drawing or measured on a CAD mesh · **[D]** derived from CAD geometry, provisional · **TBD** unknown.

### 0. Approval and execution record

| Item | Record |
|---|---|
| Approval | The user approved the Step 04 design as the basis for Step 05 and authorized Step 05 only. |
| Conditions | D1–D7 accepted where supported by the CAD models and drawings; unavailable values stay UNKNOWN/TBD; CAD originals preserved. |
| Who implemented | The user asked to "use the recommended option from Step 04". **Neither option A nor B had been recommended.** The difference was explained, and work proceeded as option A (Claude implements) based on the instruction to proceed with Step 05. |
| `CLAUDE.md` | This was a **Step 05-only exception** to its rule that the user does all implementation. `CLAUDE.md` was not edited, because that was outside the stated scope. The permanent rule is unchanged. |

#### How the decisions were applied

| # | Result |
|---|---|
| D1 | Approved link and joint architecture implemented without changing links, joint types or hierarchy |
| D2 | CAD-derived positions used and marked [D] (§9.1) |
| D3 | **Placeholder limits not used.** The CAD does not support them. Steering and lift are locked (§3.2). |
| D4 | Original STL files, scale 0.001 |
| D5 | No inertial data |
| D6 | Design §10.1 layout, plus `README.md` |
| D7 | ROS 2 Jazzy (the brief mentioned Humble; no Humble installation exists here) |

The brief also named the workspace `lolo_arm_forklift`; the real workspace `lolo_amr_forklift` was used.

### 0.1 Revision 1 (2026-11-30)

Requested by the user in review: steering and fork lift must be controllable from `display.launch.py`, and the robot body must be black. Handled as a revision of Step 05.

| Change | Detail |
|---|---|
| Slider ranges | `display.launch.py` now defaults to `steering_preview_range:=1.5708` and `lift_preview_travel:=0.50` (the values proposed earlier as D3 placeholders) |
| Status of those values | **Placeholders for viewing only. Not CAD-supported and not robot limits.** This revises the earlier D3 handling for the display launch only. The Xacro defaults stay 0, and real limits remain TBD. |
| Colour | Chassis (`base_link`) near-black (0.06 grey, so edges stay visible). Other links unchanged. Display colour only. |
| RViz | Lighter background so the black chassis can be seen |
| Joints | No change to joints, types or the linked two-stage lift |

**Checks after the change:** build and `check_urdf` succeed. `display.launch.py` (headless, empty domain 41) published `steering_joint` ±1.5708 and `mast_lift_joint` 0–0.5. The installed slider-window code, run off-screen on that description, created sliders for both load wheels, the drive wheel, steering and `mast_lift_joint`. Dragging the sliders by hand was not tested. The screenshot below used test positions (lift 0.5 m, steering 0.8 rad); the grid colour was darkened afterwards and not re-captured.

![Revision 1](images/step05/rviz_rev1_black_lifted.png)

Where §1, §3, §5, §6 and §8 say steering and lift are locked by default, that now applies only to the Xacro file used without arguments. The §7 screenshots show the earlier grey chassis.

### 0.2 Revision 2 (2026-11-30)

User feedback: the drive-wheel joint appeared not to work; the single drive wheel is "like a swerve drive wheel"; the fork has two stages.

| Item | Finding or change |
|---|---|
| Drive wheel "not working" | The joint did move. The `Main_Wheel` mesh is round with no angular feature, so spin is invisible, and the chassis hides most of the wheel. |
| `wheel_marker` (launch default `true`) | Yellow stripes on a fixed, display-only `drive_wheel_marker_link` without collision or mass. **Not a mechanical part and not from CAD.** With it there are 13 links and 12 joints. A separate link was needed because RViz drew extra visuals on the wheel link in the wheel colour. |
| `chassis_alpha` (default 1.0) | Optional see-through chassis |
| Swerve-like wheel | The existing chain `steering_joint` then `drive_wheel_joint` already is one steer-and-spin module. Steering **viewing range** widened to ±3.1416 rad. The joint type stays `revolute`; real range is TBD. Unlimited rotation would need a `continuous` joint (approval needed). |
| `independent_lift_stages` (launch default `true`) | Separate sliders: `mast_lift_joint` and `fork_carriage_joint`, each 0 to 0.50 m (viewing placeholder). **This changes the approved linked (mimic) behaviour for the display, at the user's request.** |
| CAD conflict | CAD chain geometry still indicates linked stages (2:1) [D]. Independent mode can show poses the real mechanism may not reach, and the chain mesh moves only with the inner mast. The actual actuation is **TBD**. |
| Xacro defaults | Unchanged design model: mimic linked, no marker, limits locked |

**Checks:** `check_urdf` passes for the Xacro defaults and the launch settings. The installed slider-window code, run off-screen with one `/joint_states` publisher, created six sliders. Moving them changed live TF: drive wheel 1.0 rad gave 57.3 degrees spin; steering 2.0 rad gave 114.6 degrees yaw; stage 1 at 0.2 m raised mast and fork tip by 0.2 m; stage 2 at 0.3 m raised only the fork tip by 0.3 m; together the fork tip was at 0.545 m. (This slider test preceded moving the marker to its own link, which changes none of these joints.) A first attempt was invalid because a second publisher was still running and the test did not publish; it was corrected and repeated. Hand dragging was not tested. Another system's `robot_state_publisher` on domain 87 was left untouched.

The image uses a temporary test copy with the chassis and castor visuals hidden.

![Revision 2: drive wheel spin](images/step05/rviz_rev2_drive_wheel_spin.png)

**Open for later stages:** if the lift stages are really independent, the design (§7), the architecture's fork interface and the controller plan need updating. These documents were not changed.

### 0.3 Revision 3 (2026-11-30)

| Request | Change |
|---|---|
| Fork lift maximum 1.0 | `lift_preview_travel` launch default 0.50 → **1.0 m per stage**; forks can rise up to 2.0 m in total. **Viewing placeholder, not a verified travel limit.** The rough CAD bound for linked motion (design §3.5, about 1.19 m per stage) is not exceeded, but it is not a rated limit. |
| Chassis colour `#202020` | `base_link` colour set to 0.1255 grey (RViz lighting changes how it appears on screen) |
| Question about load-wheel joints | Explained to the user; no change |

Checked with Xacro, `check_urdf` and the launch argument listing. No nodes or RViz were started for this revision.

### 0.4 Revision 4 (2026-11-30): colours from reference images

Requested: colour the robot, wheels, forks and other parts following `docs/images/robot_real/` (14 renders, L1–L14). This replaces the earlier `#202020` chassis setting.

| Part | Setting | Part | Setting |
|---|---|---|---|
| Chassis, mast, forks, drive unit | `#282828` | Drive-end cover | `#E4522F` |
| Tyres | `#C3854F` | Wheel hubs | `#323232` |
| Castor brackets, light bars | `#9D9D9C` | Chains | `#6C6E71` |
| Mast lamps, buttons | `#C21807`, white band `#E4E4E0` | Bumper strip, bumper plate | `#4A4C4E`, `#C9875F` |
| Screen face | `#45585A` | Tiller details | grey, yellow, maroon |
| Small part under the centre bracket | `#35628F` | Wheel marker | white |

Main dark, orange, tyre and bracket settings were compared with pixel samples from reference `L2` (`#242424`, `#CE4A2B`, `#B07847`, `#8D8D8C`) and raised to offset RViz rendering about 10% darker, based on a side-panel and cover comparison. Other colours were chosen by eye. They are **display colours, not paint or material specifications**.

**Method:** one URDF mesh with an STL file can show only one colour, so `tools/make_visual_meshes.py` writes `meshes/visual/*.dae` from the CAD STL files: same triangle count, coordinates in metres, bounds within 0.0004 mm of the STL, one colour per triangle. Parts are selected by separate mesh body or by position. This follows design §8.1 (DAE for several colours per link) without simplification. Collision, joints and TF are unchanged.

| File change | Detail |
|---|---|
| New | `tools/make_visual_meshes.py`, `meshes/visual/` (7 DAE, about 270 MB, generated) |
| Modified | `urdf/` (visual meshes, materials), `CMakeLists.txt`, `README.md`, `docs/MESH_MANIFEST.md` |
| `chassis_alpha` below 1 | Falls back to the one-colour STL chassis |

**Checks:** build succeeds; `check_urdf` passes for the Xacro defaults and launch settings (the see-through variant was checked before the final colour adjustment); 69 collision shapes unchanged; all visual mesh paths exist; RViz showed no warnings or errors. No original CAD file has a modification date after 2026-11-28; the earlier checksum list was lost from temporary storage, so checksums were not compared this time. RViz load time was not measured. Gazebo was not tested.

**Differences that remain:** no logos, lettering or very small details (for example hatch hinges); tiller colour boundaries are approximate; RViz lighting makes some faces, especially fork tops, look nearly black.

![Colours, drive end](images/step05/rviz_rev4_colours_front.png)

![Colours, fork end](images/step05/rviz_rev4_colours_forks.png)

### 1. Implementation summary

- The robot description has 12 links, 11 joints, 69 collision shapes, no inertial, ros2_control or Gazebo elements.
- `display.launch.py` starts `robot_state_publisher`, one joint-state publisher and RViz.
- Xacro processing and URDF parsing succeed. The model displays in RViz.
- All seven CAD meshes were seen rendered in RViz.
- Many positions are **provisional**. Passing tests show the model matches the design, **not** that it matches a physical robot.

### 2. Files created or modified

All under `src/lolo_description/` unless stated.

| File | Change |
|---|---|
| `package.xml` | Modified: description and 8 runtime dependencies (maintainer and license unchanged) |
| `CMakeLists.txt` | Modified: install rules |
| `urdf/lolo.urdf.xacro` | New: top level and arguments |
| `urdf/properties.xacro` | New: shared dimensions with source tags |
| `urdf/materials.xacro` | New: display colours (not from CAD) |
| `urdf/macros.xacro` | New: mesh and collision helpers (not in the design tree) |
| `urdf/chassis.xacro` | New |
| `urdf/drivetrain.xacro` | New |
| `urdf/mast_fork.xacro` | New |
| `urdf/sensors.xacro` | New: intentionally empty |
| `meshes/collision/fork_tine_tip.stl` | New derived collision shape, 28 triangles |
| `launch/display.launch.py` | New |
| `rviz/display.rviz` | New |
| `README.md` | New |
| `docs/MESH_MANIFEST.md` | New |
| `docs/01_ROBOT_DESCRIPTION.md` (workspace) | New |
| `docs/images/step05/*.png` (workspace) | New: 5 screenshots |

Generated by the build, in the workspace root: `build/`, `install/`, `log/`.

**Unchanged:** all 21 STL, DAE and PDF files (checksums compared with those taken before implementation), `CLAUDE.md` and the three earlier documents. The empty `include/` and `src/` folders remain.

### 3. Final link and joint structure

```mermaid
flowchart TB
    BF[base_footprint] -->|fixed| BL[base_link]
    BL -->|continuous| LWL[load_wheel_left_link]
    BL -->|continuous| LWR[load_wheel_right_link]
    BL -->|revolute, locked| ST[steering_link]
    ST -->|continuous| DW[drive_wheel_link]
    BL -->|fixed| CL[castor_left_link]
    BL -->|fixed| CR[castor_right_link]
    BL -->|prismatic, locked| MI[mast_inner_link]
    MI -->|prismatic, mimic| FC[fork_carriage_link]
    FC -->|fixed| FH[fork_heel_frame]
    FC -->|fixed| FT[fork_tip_frame]
```

#### 3.1 Joints (parent frame, metres)

| Joint | Type | Origin x, y, z | Axis | Limits |
|---|---|---|---|---|
| `base_footprint_joint` | fixed | 0, 0, 0.10635 | – | – |
| `load_wheel_left_joint` / `_right_joint` | continuous | 0, ±0.390, −0.00635 | Y | – |
| `steering_joint` | revolute | 0.804, 0, −0.00135 | Z | **TBD (locked)** |
| `drive_wheel_joint` | continuous | 0, 0, 0 | Y | – |
| `castor_left_joint` / `_right_joint` | fixed | 0.7752, ±0.3255, −0.05635 | – | – |
| `mast_lift_joint` | prismatic | 0, 0, 0 | Z | **TBD (locked)** |
| `fork_carriage_joint` | prismatic, mimic ×1 | 0, 0, 0 | Z | follows `mast_lift_joint` |
| `fork_heel_joint` | fixed, yaw π | −0.194, 0, −0.06135 | – | – |
| `fork_tip_joint` | fixed, yaw π | −1.264, 0, −0.06135 | – | – |

Fork top height above ground = `0.045 + 2 × mast_lift_joint` [D].

#### 3.2 How unknown limits are represented

URDF requires a `<limit>` for revolute and prismatic joints. They are set to `lower="0" upper="0" effort="0" velocity="0"`.

- **These zeros mean "not known". They are not robot specifications.** They must be replaced before control or simulation.
- The installed `joint_state_publisher` still publishes locked joints at 0, so TF stays complete. The GUI creates no slider for them (checked in source and by test).
- Two optional arguments, `steering_preview_range` and `lift_preview_travel`, default to 0. A user can supply a value **only to look at the kinematics**. No preview value is stored in the package. These arguments are an addition to the design.

### 4. CAD mesh integration

| Link | Mesh (`meshes/stl/`) | Visual origin (m), rpy |
|---|---|---|
| `base_link` | Body | 0 |
| `mast_inner_link` | Lifting_Part | 0 |
| `fork_carriage_link` | Fork_Holder (both tines) | 0 |
| `load_wheel_left_link` | Big_Wheel | 0, −0.390, 0 |
| `load_wheel_right_link` | Big_Wheel | 0, 0.390, 0; yaw π |
| `steering_link` | Main_Wheel_Motor | 0 |
| `drive_wheel_link` | Main_Wheel | 0 |
| both castor links | Castor_Wheel (translated, not mirrored) | −0.7752, 0.3255, 0.05635 |

- References use `package://lolo_description/meshes/...`. No source file contains an absolute path. The expanded URDF contains one only inside Xacro's automatic header comment.
- Only `meshes/stl` and `meshes/collision` are installed. With `--symlink-install`, installed meshes are links, so the large files are not copied. A normal install would copy about 247 MB. The design (§8.5) had proposed not installing originals; D4 changes that until simplified meshes exist.
- DAE files are not used.
- About 5.25 million triangles are drawn.

#### 4.1 Collision geometry

Boxes, cylinders, spheres and one small hull per tine tip. No CAD mesh is used for collision.

**Changes from the design's approximate table (§8.4), made after measuring the meshes:**
- Side beams extend to z = 0.114 and a few small boxes cover side protrusions that reach \|y\| ≈ 0.450; the design's ±0.408 enclosure did not cover them.
- The enclosure box starts at z = 0.104, not 0.100, so it does not cut the top of the drive wheel (0.10365).
- Added: lift rods, chain sheaves, chain anchors, mast-top structure, side wall plates, rear carriage.
- The tip shape follows the taper in both side and plan view; it can differ from the rounded tip by a few millimetres.
- No collision on `steering_link`.

During this work, a side plate box was first placed too high because ground-based coverage positions were read as CAD coordinates (0.106 m offset). It was re-measured and corrected, and the checks and collision screenshot were repeated.

**Coverage of the visual surface** (100,000 area-weighted samples per link; distance to the nearest collision shape of any link):

| Link | Within 5 mm | Within 25 mm | Largest gap | Main uncovered items |
|---|---|---|---|---|
| `base_link` | 97.7% | 99.5% | 107 mm | A few small fittings |
| `fork_carriage_link` | 99.8% | 100% | 16 mm | – |
| load wheels | 100% | 100% | 0 | – |
| castors | 95.2% | 100% | 22 mm | Bracket (partly covered by chassis boxes; own sphere covers the contact only) |
| `mast_inner_link` | 79.3% | 83.0% | 95 mm | Hanging chains and loop |
| `steering_link` | 85.0% | 88.3% | 106 mm | No own collision |
| `drive_wheel_link` | 76.7% | 82.5% | 70 mm | Inboard hub |

This was measured at the zero pose. **These shapes are not validated as a safety envelope or navigation footprint.**

Wheel clearance: no `base_link` box cuts the load wheels or the straight drive wheel.

### 5. ROS 2 launch architecture

```mermaid
flowchart LR
    X[lolo.urdf.xacro] --> RSP[robot_state_publisher]
    RSP -->|robot_description| JSP["joint_state_publisher<br/>(GUI or non-GUI)"]
    JSP -->|joint_states| RSP
    RSP -->|tf, tf_static| RV[RViz]
    RSP -->|robot_description| RV
```

| Argument | Default |
|---|---|
| `gui` | `true` |
| `rviz` | `true` |
| `rviz_config` | package `rviz/display.rviz` |
| `steering_preview_range`, `lift_preview_travel` | `0.0` |

RViz: fixed frame `base_footprint`, ground grid, robot model, a collision display (off by default) and TF. No `map` or `odom`, no sensor data, no odometry.

```bash
source /opt/ros/jazzy/setup.bash
colcon build --packages-select lolo_description --symlink-install
source install/setup.bash
ros2 launch lolo_description display.launch.py
```

If other ROS systems run on this computer, **use a domain none of them uses** (§6.3).

### 6. Validation commands and actual results

#### 6.1 Static checks (final model)

| Check | Command or method | Result |
|---|---|---|
| Build | `colcon build --packages-select lolo_description --symlink-install` | Success |
| Xacro | `xacro lolo.urdf.xacro`, default and with preview arguments | Success |
| URDF parse | `check_urdf` on both | Success; one root |
| Mesh references | Resolved through the installed package | 8 files found, 0 missing |
| Names | Duplicate check | No duplicates; 12 links, 11 joints |
| Excluded elements | XML count | 0 inertial, 0 gazebo, 0 ros2_control |
| Size | Temporary script: URDF transforms applied to STL vertices | Length 2.3731 m, width 0.9135 m, top 1.8897 m |
| Ground contact | Same script | All five wheels: lowest point 0.0000 m |
| Forks | Same script | Underside 0.010 m, top 0.045 m, tip x −1.264 m |

#### 6.2 Runtime checks (empty ROS domain 41, localhost only)

| Check | Result |
|---|---|
| `display.launch.py gui:=false rviz:=false` (final model) | One publisher each on `/joint_states`, `/tf`, `/tf_static`, `/robot_description` |
| `ros2 topic echo /joint_states --once` | 6 non-fixed joints, all 0.0 |
| `/joint_states` rate | 10.0 Hz |
| TF | 11 transforms, one tree rooted at `base_footprint`; no frame on both `/tf` and `/tf_static` |
| `ros2 run tf2_tools view_frames` | Produced frame graph files (kept in temporary storage) |
| Mimic and axes, **test inputs** steering 0.3 rad, lift 0.10 m (separately started publishers, preview URDF) | `fork_carriage_joint` published 0.10; inner mast rose 0.100 m; fork tip rose from 0.045 to **0.245 m**; steering X axis [0.955, 0.296, 0], so positive turns toward +Y |
| Sliders (installed GUI class run off-screen) | Default: 2 load wheels and drive wheel only. Preview: also steering (±0.5) and lift (0–0.3). No carriage slider. |

The test inputs are arbitrary and are not robot values. The coverage figures and wheel clearance in §4.1 are also from the final model. The TF mimic test and the other RViz screenshots were run before the last side-plate collision correction, which changes no joint or visual.

**Not tested:** dragging sliders by hand; wheel rotation direction by observation (axes were checked in the URDF only); a non-symlink install; another computer; `colcon test` linters.

#### 6.3 Incident: first runtime test joined another running system

The first headless test used ROS domain 87 with localhost discovery. **Another system on this computer was already using that domain.** The existing nodes were listed in the same command that started the launch, so the launch was not stopped when they appeared.

| Item | Detail |
|---|---|
| Duration | About 84 s (17:05:33 to 17:06:57) |
| Nodes seen there | Included a conveyor node, box detector, joint trajectory controller, controller manager and a ROS–Gazebo bridge |
| What was sent into it | LOLO `/robot_description`, `/joint_states` (zeros), `/tf` and `/tf_static`. No motion command topics were published. |
| Possible effect | TF listeners may have cached LOLO static transforms. LOLO uses the common name `base_link`, so a listener with its own `base_link` could have had its tree re-parented until restarted. A node that read `/robot_description` or `/joint_states` during that time could have received LOLO data. No actual effect was observed or checked. |
| Cleanup | The first stop command failed; the next one stopped the launch and both nodes. A ROS command-line daemon started by the test was also stopped. Only processes carrying the test's own log-folder setting were targeted. |
| Fix | Later runtime tests used domain 41 and aborted unless the domain showed no nodes. |

**Recommended:** if that system behaved oddly around that time, restart it. A headless Gazebo server from the `rb3-manipulation-ws` workspace was seen later; whether it is the same system was not checked.

A later screenshot script also stalled because its time limit did not reach nodes started through `ros2 run`. It was stopped and its processes ended. A final check found no test processes running.

### 7. RViz visualization results

RViz reported **Global Status: Ok**. Its logs in the screenshot runs showed no mesh errors. OpenGL 4.6.

![Default display](images/step05/rviz_default.png)

![Side view](images/step05/rviz_side.png)

Lifted pose with the **test input** `lift_preview_travel` and `mast_lift_joint` = 0.30 m:

![Lifted, test input](images/step05/rviz_lifted_test_input.png)

![Collision geometry](images/step05/rviz_collision.png)

The next image uses a **temporary test copy of the URDF with the chassis visual removed**, to show the drive unit, drive wheel and castors:

![Drive module, chassis hidden](images/step05/rviz_drive_module_chassis_hidden.png)

Screenshots are cropped to remove window title bars. The side, lifted, collision and drive views use temporary RViz settings.

| Observation | Detail |
|---|---|
| Performance | RViz showed about 20–31 fps in screenshots, used about one CPU core and about 2 GB of memory in one sample. Frame rate while moving the camera or sliders was not assessed. |
| Shutdown | In the timed runs, RViz did not exit after SIGINT and had to be force-stopped. The cause is unknown. Closing it by window or Ctrl+C was not tested. |
| Shutdown | `joint_state_publisher` printed a `KeyboardInterrupt` traceback, and the GUI exited with code −2, on SIGINT. |
| Slider window | Could not be captured with the available X11 tools. |

### 8. Known limitations

1. Visualization only: no inertial data, so it is not ready for physics.
2. Steering and lift are locked by default.
3. Original meshes are heavy. Simplified copies are needed before Gazebo; no mesh tool was found.
4. Chain runs are part of the inner-mast mesh and move rigidly with it.
5. Castors are fixed, and wheel and bracket are one mesh body.
6. Colours are only for telling links apart.
7. No sensor frames. Collision boxes at the mast top do not identify sensors.
8. Collision gaps listed in §4.1; collision was not reviewed across joint motion.
9. DAE files remain inconsistent and unused.
10. The workspace is not a git repository.

### 9. Unresolved engineering parameters

#### 9.1 Provisional values in the model [D]

| Value | CAD support | Strength |
|---|---|---|
| Ground offset 0.10635 m | Castor mesh bottom and Body load-axle features agree | Good |
| Load wheel positions | Body axle features on both sides; mesh position; wheel mesh moved 6.35 mm down | Good |
| Castor positions | Castor mesh, drawing spacing, Body holes | Good for position; kinematics TBD |
| Wheelbase 0.804 m | Concentric circles in Body | Position good; role as steering axis interpreted |
| **Drive unit height** | **Only from putting the drive wheel on the ground.** No matching mount in the Body mesh | **Weakest** |
| Drive wheel under the steering axis | Fit of the two drive meshes | Interpreted |
| **Drive module yaw = 0** | **None. Meshes shown as exported; bracket side unknown** | **Unconfirmed** |
| 2:1 lift (mimic ×1) | Chain, sheave and anchor geometry | Good, confirm mechanically |
| Lowered pose = exported pose | Rods appear retracted | Assumption |

#### 9.2 TBD

Steering range and rate · lift travel, speed and effort · which drive functions are powered, motors, transmission, encoders, brake · lift actuation and sensing · castor swivel or suspension · missing support legs, if any · tine adjustment · third mast loop and centre bracket · sensors and electronics · mass, centre of mass, inertia · payload and stability.

**Payload stability remains open:** a load 500 mm along the forks would be about 0.69 m beyond the load axle. A correct-looking RViz model says nothing about this.

#### 9.3 Earlier document updates

The updates proposed in design §16.4 are still **not applied**. The design document's status line still says "awaiting review"; the approval is recorded in §0 here. Design §8.4 and §10.1 differ from the implementation as described in §2 and §4.

### 10. Recommended next step

1. Review the model in RViz yourself, using a ROS domain not used by other systems. Try the preview sliders.
2. Check the weakest items in §9.1 against the source CAD or the physical machine: drive height, bracket side, mast travel and support legs.
3. Decide whether to apply the §9.3 document updates, update `CLAUDE.md` about who implements, and start version control (excluding large meshes or using Git LFS).
4. Before any Gazebo stage, plan simplified meshes and approved inertial data.

**Gazebo integration and Step 06 have not been started and need separate approval.**

### Colour correction (approved 2026-12-01)

| Problem | Cause | Fix |
|---|---|---|
| Top LiDAR had no red band | **Error in the earlier colouring:** the paint was on an inner body hidden by the CAD's outer tube | The 58 triangles of the tube's 40 mm section (z 1740.3–1780.2 mm) are red; the inner paint was removed. Only `chassis.dae` changed in the RViz set |
| Colours washed out in Gazebo | Gazebo renders the COLLADA colour values as linear light (inferred from comparison renders and a conversion test) | New set `meshes/visual_gazebo/` with converted values, used with `use_sim:=true`; orange tuned by eye. About 270 MB more disk |

**Checked:** 15 CAD files unchanged (hash); both sets have identical geometry; display and simulation URDF differ from before only in the mesh folder (simulation); `check_urdf` passes; headless Gazebo render and an RViz close-up of the LiDAR; headless simulation starts with all three controllers active. Physics tests were not rerun. The Gazebo window and the full RViz robot view were not rechecked.

**Remaining difference:** the references use other lighting, so colours are a visual match only. The orange and the red LiDAR band look darker in Gazebo. Small details of the reference (indicator lights, lens reflections) are not modelled. These are not paint specifications.

![Gazebo before and after](images/gazebo/colour_check.png)

![LiDAR in Gazebo](images/gazebo/colour_check_lidar.png)

![LiDAR in RViz](images/gazebo/colour_check_lidar_rviz.png)


## Update 2026-12-03: `robot_id` argument (multi-robot namespaces)

| Item | Value |
|---|---|
| Status | **Implemented and validated by xacro rendering only.** Not run in Gazebo, not run with `lolo_gazebo` |
| Files | `src/lolo_description/urdf/lolo.urdf.xacro` (new argument and two properties), `urdf/gazebo_sensors.xacro` (sensor topics and frame ids). Backup `~/lolo_backups/robot_id_ns/` |
| Design | [Multi-robot namespace architecture](MULTI_ROBOT_NAMESPACE_ARCHITECTURE.md) |

New xacro argument `robot_id` (default empty). Empty keeps every name exactly as before. With `robot_id:=lolo_01`:

| Item | Empty | `robot_id:=lolo_01` |
|---|---|---|
| Gazebo sensor topics | `lolo/lidar_nav`, `lolo/imu`, ... | `lolo_01/lidar_nav`, `lolo_01/imu`, ... |
| Frame id written into Gazebo sensor messages | `lidar_nav_frame`, `imu_link`, ... | `lolo_01/lidar_nav_frame`, `lolo_01/imu_link`, ... |
| Link and joint names | unchanged | **unchanged**. The TF prefix comes from `robot_state_publisher` `frame_prefix: lolo_01/` (tested on mock hardware in Phase 1a) |
| `ros2_control` system names, controller files | unchanged | unchanged. Controller manager namespacing is Phase 1b |

Properties added: `gz_ns` (`lolo` or the id) and `fpre` (`""` or `"<id>/"`). Edited lines: 8 in `gazebo_sensors.xacro` plus the header comment.

Validation [T, `xacro` renders, 2026-12-03]: with `robot_id` empty, the outputs for `use_sim:=false`, `hardware:=mock` and `hardware:=gz` with sensor profiles `off`, `light` and `full` are **byte-identical** to the outputs before the edit. With `robot_id:=lolo_01`, the `full` and `light` outputs differ only in the 12 sensor topic and frame lines, no `lolo/` topic remains, no sensor frame id is unprefixed, and the link and joint names are identical to the empty case. Not tested: Gazebo behaviour, the bridge, `sensor_profile:=off` with an id (no sensors), RViz display with an id.

Update 2026-12-03, second edit: `urdf/gazebo.xacro` adds `<ros><namespace>/<robot_id></namespace><remapping>/tf:=tf</remapping></ros>` to the `gz_ros2_control` plugin only when `robot_id` is set (backup `~/lolo_backups/robot_id_ns/gazebo.xacro`). With `robot_id` empty all five renders (`use_sim:=false`, `mock`, `gz` with `off`, `light`, `full`) were again byte-identical to the original. The plugin behaviour is tested in [Step 06 simulation, update 2026-12-03](03_GAZEBO.md#update-2026-12-03-multi-robot-launch-spawn_robotlaunchpy-multi_robot_simlaunchpy).

## Side logo (2026-12-16, requested by the user)

AI Farm logo on both side walls of `base_link`: `meshes/visual/logo_plate.dae` with `ai_farm_logo.png` (a copy of `docs/images/AI_FARM_Logo.png`, enlarged), two `<visual>` entries in `urdf/chassis.xacro`. Plate 0.32 × 0.30 m, centre x 0.50, z 0.625, y ±0.410 (chosen values; wall face at |y| = 0.408 measured on the visual mesh). Appearance only: no collision or inertia change. Checked in a headless Gazebo camera picture from both sides; not checked in RViz.
