# Step 12: Navigation (Nav2) for the LOLO tricycle

| Item | Value |
|---|---|
| Date | 2026-12-04 |
| Status | **Stages N1 and N2 (manual override, section 6) implemented and tested in headless Gazebo only** (dev world, simulated clean scan). Not tested on hardware or in the full world. All numeric values are provisional [R] |
| Package | `lolo_navigation` (ament_cmake): `config/{nav2_params,rpp_controller,mppi_controller,dwb_controller}.yaml`, `launch/navigation.launch.py`, `behavior_trees/navigate_no_spin.xml`, `rviz/navigation.rviz` |
| Tool | Nav2 1.3.13 (Jazzy) [V `dpkg`]. Planner `nav2_smac_planner::SmacPlannerHybrid`; controllers selectable with `controller:=rpp\|mppi\|dwb` |
| Reference | `trailobot_amr/src/trailobot_navigation` at commit `12aeafd`, Apache-2.0 `LICENSE` file in that package [V]. Structure adapted; every value reviewed for the tricycle |
| Related | [Localization (AMCL)](06_LOCALIZATION.md), [SLAM and maps](07_SLAM.md), [Teleop and gate](05_TELEOPERATION.md), [Robot description](01_ROBOT_DESCRIPTION.md) |

## 1. Design [R, approved by the user on 2026-12-04]

```mermaid
flowchart LR
  AMCL["AMCL: map to odom"] --> NAV
  EKF["EKF: odom to base_footprint"] --> NAV
  SCAN["/scan"] --> COST["costmaps"] --> NAV["planner (Smac Hybrid) + controller + BT"]
  NAV -->|cmd_vel_nav| SM[velocity_smoother] -->|cmd_vel_smoothed| CM[collision_monitor] -->|lolo_teleop/nav/cmd_vel| MUX[teleop_mux] -->|lolo_safety/cmd_vel_in| GATE[motion_gate] --> CTRL[tricycle_controller]
```

- **Command chain.** All Nav2 velocity topics are `TwistStamped` (`enable_stamped_cmd_vel: true`, supported by this Nav2 build), so no relay node is needed [V, tested]. Since N2 the collision monitor publishes into `teleop_mux`, which feeds the motion gate (section 6).
- **Planner.** Smac Hybrid-A*, forward-only (`DUBIN`), `minimum_turning_radius` 1.0 m. That radius is a **chosen conservative value, not the real minimum**: real steering range and radius are TBD (the simulated steering limit is +-90 deg).
- **Footprint [D].** Rectangle x -1.31..1.16, y +-0.51 m in `base_footprint`: the CAD mesh bounds (x -1.264..1.109, y +-0.459, [01_ROBOT_DESCRIPTION.md](01_ROBOT_DESCRIPTION.md)) plus 0.05 m margin. Loaded footprint: TBD.
- **Speeds.** 0.30 m/s desired, smoother limit 0.35 m/s, acceleration 0.3 m/s2, deceleration 0.5 m/s2 (the controller's provisional limits, [04_ROS2_CONTROL.md](04_ROS2_CONTROL.md)).
- **Behavior tree.** `navigate_no_spin.xml`: replanning at 1 Hz; recovery is clear costmaps and wait. **No Spin, no BackUp** (in-place rotation is TBD; no rear sensing). The behavior server therefore loads only `wait`.
- **Namespaces.** `robot_id:=lolo_01` gives namespace `/lolo_01`, frames `lolo_01/...` and absolute scan, map and footprint topics prefixed with the id. The launch file rewrites a temporary copy of the YAML files; the files in the package keep plain names.
- **Not a safety function.** The collision monitor and costmaps are software only and do not replace the hardware emergency stop.

## 2. Run

```bash
ros2 launch lolo_gazebo robot_sim.launch.py sensors:=light ekf:=true safety_gate:=true lift_supervisor:=true
ros2 launch lolo_localization localization.launch.py          # AMCL + map_server (needed: map -> odom)
ros2 launch lolo_teleop teleop.launch.py                       # REQUIRED since N2 (ps4:=false without a controller)
ros2 launch lolo_navigation navigation.launch.py controller:=rpp rviz:=true     # or mppi | dwb
# RViz: "2D Pose Estimate" only if the start pose is not (0, 0, 0), then "Nav2 Goal"
```
Start navigation after the robot and AMCL are up (the local costmap waits about 10 s for `odom`). Without `teleop_mux` the robot does not move. Manual override: section 6.

## 3. Test results [T, 2026-12-04, headless, `lolo_warehouse_dev`, `sensors:=light`, `ekf:=true`, domain 91]

Evaluator `~/lolo_tests/nav/nav_eval.py` (outside the workspace): sends `NavigateToPose` goals in the map frame and measures the final pose against Gazebo ground truth. Goals: 5 in the aisles (start (0,0), east along the lower aisle, turn through 180 deg to the upper aisle, back to the start). Tolerance in the goal checker: 0.20 m and 0.35 rad, so final errors of 15 to 23 cm are the tolerance, **not an accuracy result**.

| Controller | Goals reached | Final position error (successes) | Notes |
|---|---|---|---|
| **RPP** | **5 of 5** (also 3 of 3 on a short set) | 17 to 23 cm | Closest scan 1.24 m. Real-time factor about 0.56 |
| **MPPI** (`Ackermann`) | **2 of 5** | 15 to 19 cm | See below |
| **DWB** (restricted) | **2 of 5** | 13 to 19 cm | Goal 3 was cancelled after a 58 m wander; closest scan 0.58 m (nearest approach of any run) |
| Two robots (`lolo_01`, `lolo_02`), RPP | 1 of 1 each | 22 cm | One goal each; **not** a quality test |

- **MPPI** needed two changes before it reached any goal. With `consider_footprint: true` it moved at 0.09 m/s (first run: 1 of 5), because the footprint's circumscribed radius (1.42 m) exceeds the 0.6 m inflation radius. With `consider_footprint: false` and `vx_std` 0.2 it reaches 0.15 m/s, but **ignores the long rear overhang when costing paths**. It then overshot goal 2 by 4.5 m into a dead end, where the forward-only planner found no path. One tuning pass only; not a verdict on MPPI.
- **DWB** is the weakest fit as expected [A]; one tuning pass only.
- **Back-tracking.** A goal behind the robot needs a loop (forward-only): 29 m of path to return 5 m in the short set.
- **Logged errors.** The planner and controller log `inflation radius (0.6) is smaller than the circumscribed radius (1.42)`: Smac cannot use its fast cost shortcut and checks the footprint cell by cell. Planning still worked. A larger inflation radius would close the 3.5 m aisles.

**Test limits.** One run per controller; the simulated scan is clean; the simulator ran at 0.5 to 0.6 real-time; no goal was blocked, so the blocked-path recovery has **not** been exercised; the "10 consecutive goals" target of the plan is not reached.

## 4. Namespaced start

`controller:=rpp robot_id:=lolo_01` and `lolo_02` (with `multi_robot_sim.launch.py ekf:=true sensors:=light safety_gate:=true` and `localization.launch.py robot_id:=...`): all seven lifecycle nodes per robot `active`, each robot reached its own goal, no un-namespaced Nav2 topic.

**Finding.** With two robots plus localization plus navigation, the stack exceeds Cyclone DDS's default participant limit: the second robot's `motion_gate`, `sim_estop` and IMU relay crashed with `Failed to find a free participant index for domain 91`, and the robot then did not move. The test passed after raising the limit with `CYCLONEDDS_URI` (`MaxAutoParticipantIndex` 400, loopback only). Nav2 starts one process per node (about 8 per robot), so larger fleets need Nav2 composition or this setting. No project file changed.

## 5. Open items

| # | Item | Status |
|---|---|---|
| N2 | Manual override | Done in simulation (section 6); manual test by the user passed (2026-12-07) |
| N3 | 10 consecutive goals; full world (real-time factor 0.17) | **10-goal test run and FAILED (4 of 10), section 7.** Full world not done |
| - | Further recovery behaviors and the blocked-path recovery test | **Skipped by the user's decision (2026-12-07).** The tree keeps only clear costmaps and wait, untested against a blocked path |
| N4 | MPPI and DWB tuning; CPU use of each controller | Partly (one pass) |
| - | Real steering range and turning radius; in-place rotation; reverse driving and rear sensing | TBD (hardware) |
| - | Loaded footprint; acceptance targets (accuracy, speed, aisle width) | TBD |
| - | Navigation of low obstacles (pallets, cartons below the LiDAR plane) | Not covered by the 2D scan |

## 6. Manual override (N2) [approved by the user on 2026-12-07]

Nav2 and manual control are arbitrated in `teleop_mux`. **Not a safety function**: it does not replace the hardware emergency stop.

| Rule | Behaviour |
|---|---|
| Navigation input | `lolo_teleop/nav/cmd_vel` (`TwistStamped`), forwarded only with no manual owner, not blocked, command younger than `nav_timeout` (0.3 s) |
| Takeover | A keyboard or PS4 claim blocks navigation and the output goes to zero |
| Stop request | A manual stop request blocks navigation even without a claim |
| After release | Navigation **stays blocked**, so the robot cannot drive off by itself |
| Resume | `ros2 service call /lolo_teleop/resume_nav std_srvs/srv/Trigger` (namespaced: `/<robot_id>/lolo_teleop/resume_nav`). Refused while a source owns control or a stop request is active |
| State | `lolo_teleop/state` ends with `nav=allowed` or `nav=blocked` |

- **The Nav2 goal is not cancelled** by a takeover. `resume_nav` continues it if it is still active; after about 20 s without progress Nav2 may already have started recovery or aborted. Cancel the goal if you do not want it to continue.
- The block also applies when Nav2 was idle at the time of the claim: after any manual driving, call `resume_nav` before the next goal.
- There is no PS4 button or keyboard key for resume yet.

**Results [T, 2026-12-07, headless, dev world, RPP; a script played the keyboard source; motion from Gazebo ground truth]**

| Check | Result |
|---|---|
| Takeover in the middle of a goal | 3 of 3 passed: zero at the gate input within 0.02 s of the claim, no Nav2 command passed, robot moved 0.0 cm over 2 s while owned |
| Manual driving after the claim | Robot moved 16 to 19 cm in 3 s (slow speed) |
| Release without resume | 0.0 cm over 4 s although Nav2 kept sending commands |
| Resume | Nav2 drove again; all 3 goals succeeded |
| Stop request without a claim | 0.0 cm; resume refused while active, accepted afterwards |
| Goal cancelled | No further non-zero command |
| Two robots (`teleop.launch.py robot_ids:=lolo_01,lolo_02`) | Each reached its goal through its own mux; override itself not repeated per robot |

The 0.02 s is the command path only; the physical stop distance depends on the 0.5 m/s2 deceleration limit and was not measured separately. **User test (2026-12-07):** the user followed the manual test steps (RViz goal, takeover, release, resume, stop button) in simulation and reported that all passed. User-reported, no logs or recording kept; which input device was used (PS4 or keyboard) was not stated. Not tested: override during MPPI or DWB. Backups of the edited files: `~/lolo_backups/n2_mux/`.

## 7. N3: ten consecutive goals with RPP [T, 2026-12-07]: **FAILED, 4 of 10**

Headless dev world, unchanged configuration, one run. All 10 goal poses were checked free on the saved map first (at least 0.75 m around the footprint).

| Goal | Result | Note |
|---|---|---|
| 0 to 3 | Succeeded | Final error 19 to 23 cm. Goal 2 took a 26.5 m path (12.0 m in the earlier 5-goal run) |
| 4, back to (0, 0, 0 deg) | **Aborted** | Stopped at about (-0.98, 1.73), near the west end. Padded footprint 0.04 m from a mapped obstacle |
| 5 to 9 | Aborted | Consequence of goal 4: the planner found no path from that spot (goals 5 to 8 never moved) |

- **Evidence.** `RegulatedPurePursuitController detected collision ahead!` (307 log lines), then `Controller patience exceeded`, then `no valid path found`. The controller's collision check stopped the robot; no contact was measured, but the contact sensors were not recorded.
- **Not localization.** The start pose the planner used matches the Gazebo ground truth distance to the goal (about 1.98 m).
- **No way out.** Forward-only driving and no BackUp behavior mean a robot stopped nose-in cannot recover by itself.
- **Not repeatable behaviour.** The same goal 4 succeeded in the earlier 5-goal run (section 3), so section 3's "5 of 5" overstates RPP's reliability.
- **Cause:** established afterwards, section 8. The first guess (pure pursuit cutting inside the turn) was wrong.

Footprint distance is measured from the Gazebo true pose to the saved map; objects below the LiDAR plane are not in that map. Logs: `~/lolo_tests/nav/results/rpp_all_*`.

## 8. Diagnosis of the west-end failure [T, 2026-12-07]

Recorded every `/plan`, the true driven path and the commands. RPP, unchanged configuration, headless dev world.

| Test | Result |
|---|---|
| The failing leg alone, fresh simulator, 6 trials | 6 of 6 succeeded |
| The 5-goal sequence, fresh simulator, 4 runs | Runs 1 to 3 complete; **run 4 aborted on the same leg with the same signature** (10.6 m driven instead of 5.5 m) |

![Successful and failed return leg, and the plans of the failed leg](images/nav_west_end_diagnosis.png)

**Cause: replanning once per second with a forward-only planner that has no turning margin.**

1. The last part of the planned path is an arc at about the planner's minimum radius (1.0 m).
2. A few centimetres from that arc, no forward path with radius of at least 1.0 m can still reach the goal pose, so Smac returns a **full loop**: the plan jumps from about 2.7 m to 9.2 m.
3. This jump also happens in successful runs (every one of the four recorded return legs), but there the next plan is short again before the robot has moved off.
4. In run 4 the robot followed the loop. The loop passes close to the west wall (18 of 74 plans below 0.02 m footprint clearance), RPP reported `collision ahead` (232 times) and gave up (`Controller patience exceeded`).

| Ruled out | Evidence (failed leg) |
|---|---|
| Localization | AMCL error at most 6 cm |
| Controller tracking | Median 3 cm from the current plan, worst 14 cm (successful legs: worst 6 to 7 cm) |

Point 2 is an interpretation of the recorded plan lengths and the Dubins constraint [D]; no fix has been tried yet, so the cause is not yet confirmed by removing it. The long path of goal 2 in the 10-goal run (26.5 m) may be the same effect [A].

**Proposed fix [R, not approved]:** replan only when the path becomes invalid or the goal changes (Nav2 ships `navigate_w_replanning_only_if_path_becomes_invalid.xml`; adapt it without Spin and BackUp), then repeat the sequence runs and the 10-goal test. Second option: give the planner turning margin with a smaller `minimum_turning_radius` (the real minimum is TBD). Data: `~/lolo_tests/nav/diag/`.

## 9. Controller tuning pass 1 (2026-12-07): **changed, NOT tested**

User decision: leave the behavior tree as it is for now (the section 8 fix is deferred), tune the three controllers, and the user runs the tests. No simulation was run for these values; only the YAML was checked to parse and the parameter and critic names to exist. Previous files: `~/lolo_backups/ctrl_tune1/`.

| Controller | Parameter: old to new | Aim (hypothesis [A]) |
|---|---|---|
| RPP | `min_lookahead_dist` 0.6 to 0.5, `max_lookahead_dist` 1.5 to 1.0, `lookahead_time` 2.0 to 1.8 | Follow the planned arc more closely |
| RPP | `regulated_linear_scaling_min_radius` 1.0 to 1.6, `..._min_speed` 0.10 to 0.15 | Slow down in turns |
| MPPI | `ax_max` 0.3 to 1.0 (internal model only; real limit unchanged) | The likely reason for the 0.15 m/s top speed |
| MPPI | `time_steps` 56 to 80, `prune_distance` 3.0 to 1.7, `wz_std` 0.3 to 0.4 | Longer look-ahead, less overshoot |
| DWB | `max_vel_theta` 1.0 to 0.45, `min_vel_x` and `min_speed_xy` 0.05 to 0.10 | No very tight turns, less wandering |
| DWB | critic `BaseObstacle` to `ObstacleFootprint` | Check the whole footprint for obstacles |

**Not addressed by this pass:** the loop-and-stuck failure of section 8 comes from replanning in the behavior tree and planner, so it can happen with any controller. MPPI still ignores the footprint when costing (`consider_footprint: false`).

## 10. Launch layout following the reference (2026-12-07, NOT yet run)

Layout adapted from [trailobot_amr](https://github.com/ROS2-AMR-Manipulation-Course/trailobot_amr) `trailobot_navigation/launch/{navigation,bringup}.launch.py` (package.xml: Apache-2.0; read from `main`, commit not pinned).

| File | Starts |
|---|---|
| `launch/navigation.launch.py` | Nav2 only; now also `smoother_server` and `waypoint_follower` |
| `launch/navigation_bringup.launch.py` (renamed from `bringup.launch.py` on 2026-12-08) | `lolo_localization` (map_server + AMCL), `navigation.launch.py`, RViz |

- New arguments: `controller_type` (`controller` still works), `params_file`, `controller_params_file`, `autostart`, `use_respawn`, `log_level`.
- `navigation.launch.py` was then rewritten on the template's own code (NamespacedParams, RewrittenYaml, `use_composition`, `namespace`; `robot_id` still works).
- Not taken from the reference: route server (needs a route graph and a route behavior tree), its `namespace/` YAML placeholder, its command topic (LOLO keeps the teleop mux and motion gate chain).
- Checked: arguments, parameter files and remaps resolve without starting processes. Not checked: node bringup, navigation, composition, waypoint mode, two robots.
- Previous files: `~/lolo_backups/launch_ref/`.

## Reversing, opt-in (2026-12-14, approved by the user)

`allow_reversing:=true` on `navigation.launch.py`, `navigation_bringup.launch.py` or `bringup.launch.py`. Default `false`: the settings are then identical to the YAML files. `true` (RPP only, MPPI and DWB are refused) changes a temporary copy of the YAML at launch: planner `REEDS_SHEPP`, RPP `allow_reversing: true` and `use_rotate_to_heading: false`, velocity smoother `min_velocity` x -0.35.

```bash
ros2 launch lolo_bringup bringup.launch.py allow_reversing:=true
```

**SIMULATION ONLY.** There is no rear obstacle sensing and the collision monitor uses the front LiDARs, so the robot reverses blind. It applies to every navigation goal of that launch.

Measured with the same settings (scratch copies), 12 trials to the pallet staging point, empty robot, one map: see [10_DOCKING.md](10_DOCKING.md) 10.16. Not tested: with a carried pallet, or general navigation goals away from the pallet.


## 11. Live tuning with rqt_reconfigure and saving the values (2026-12-17)

Change a parameter while the robot runs, then write the values that worked into the YAML files. **Simulation only.** Live changes are lost when the node restarts.

![rqt_reconfigure with controller_manager and controller_server selected](images/controller_configuration.png)

The screenshot is from the user's session: `/controller_server` is selected and lists the `FollowPath.*` parameters. Those names (`ConstraintCritic`, `CostCritic`, `AckermannConstraints`) belong to **MPPI**, so MPPI was the active controller in that session. With RPP or DWB, the list shows their own parameters.

### 11.1 Change a value live

```bash
ros2 run rqt_reconfigure rqt_reconfigure        # needs ros-jazzy-rqt-reconfigure
```

1. Click **Refresh** if the node you want is missing (the list does not update by itself).
2. Select the node: `controller_server` for the Nav2 controller, `controller_manager` for ros2_control. Use the filter boxes to find a key. With a namespaced robot the nodes are under `/lolo_01`.
3. Type the new value and press Enter. It applies at once; no restart.

Without the GUI: `ros2 param set /controller_server FollowPath.rotate_to_heading_angular_vel 0.4` (RPP example). Some parameters cannot be changed live; the GUI and the command both refuse them.

| Node | Where its values are saved | Name in that file |
|---|---|---|
| `/controller_server` | `lolo_navigation/config/{rpp,dwb,mppi}_controller.yaml` | `controller_server` |
| `/controller_manager` | `lolo_controller/config/controllers.yaml` | `controller_manager` |

The drive and fork settings are in their own nodes, `/tricycle_controller` and `/fork_controller`, in the same `controllers.yaml`. The Gazebo overlay files (`controllers_sim*.yaml`) load after it and can override the same value.

### 11.2 Save the values

```bash
ros2 param dump /controller_server > /tmp/controller_server.yaml     # this ROS 2 build has no --output-dir
```

Then copy the changed values into the file for the active controller, by hand, keeping the file's comments and its `/**/controller_server` header. Do not replace the file with the dump: the dump names the node `/controller_server` and adds every default.

Check the result by comparing the dump with the file (`diff` or a side-by-side view) and copy only the keys you changed. Rebuild if the workspace was not built with `--symlink-install` (`colcon build --packages-select lolo_navigation lolo_controller`) before relaunching.

Write the date and the old value as a comment next to each value you save, as the files do (`# tune 2, was 0.8`).

### 11.3 Status

| Item | State |
|---|---|
| Live change in rqt_reconfigure | Used by the user (screenshot above) |
| `ros2 param dump` to a file | Worked for `/controller_server` [V, user's terminal] |
| Values changed in the files by this method | None recorded yet |

Section 9 (tuning pass 1) no longer matches the files: the YAML values have been changed since. Treat the files, not that table, as the current values until section 9 is revised.
