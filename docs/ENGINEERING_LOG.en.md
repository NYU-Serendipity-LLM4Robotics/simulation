# Engineering log

[中文](ENGINEERING_LOG.md) · **English** · [All logs](logs/README.en.md)

This log records changes across modules, failure diagnoses and test evidence. For each entry, record the date and owner, reproduction steps, code location, artifacts and remaining questions. Individual runs have their own runtime logs. See the [troubleshooting manual (Chinese)](TROUBLESHOOTING.md). Line numbers and paths below refer to the version used for each experiment. Run artifacts are on the lab server.

## 2026-11-23 · Fixed-rig penetration checks

Replaying the earlier setup one physics step at a time measured 2.79 mm of ball–thumb overlap and 7.47 mm of ball–receiving-table overlap. At the worst corresponding frame the thumb visual mesh's convex hull and its collision hull gave the same distance. The simulation included mass, gravity, friction and actuators, but inherited a 20 ms contact time constant. Acceptance had omitted penetration.

`sim_workspace/robots/g1/pick_place.py:19–29` specifies material friction, a 0.50 ms timestep, a 2.50 ms contact time constant and a finger torque cap of 0.85 N·m. Lines 101–122 enable right-finger self-collision and tray–robot collision. The target tray's world Y moved from −0.244 m to −0.310 m for hand clearance. The base and torso stayed fixed with other whole-body self-collisions omitted. Friction was chosen in simulation and awaits hardware calibration.

Two repeats in `sim_workspace/runs/episodes/g1-contact-v2` agreed. The maximum overlaps were 0.143 mm for ball–hand, 0.454 mm for ball–receiving-table and 0.102 mm for hand–tray. Peaks above 0.50 mm go into `penetration_check` and reject an otherwise successful placement as `excess_penetration`. The old parameters failed the new check in `sim_workspace/runs/archive/g1-tuning/legacy-penetration-recheck/diagnostic.json`. The revised ball settled on the target for 2.25 s without finger contact force. Browser port 8767 served the revised trajectory at the time.

## 2026-11-23 · Three entry points and the G1 dynamics test

`workspace.py go2` loads the scout alone. `team` loads both robots and uses the v1 handoff through G1 pregrasp. `g1-fixed` runs a full fixed-rig pick-and-place from a known ball center. `run` aliases `team`. Fields, world frame and failure states are in the [handoff specification (Chinese)](HANDOFF.md).

Dex3-1 grip posture was tuned using the original Unitree collision meshes. The ball initially lifted and traveled but rested on a finger after release or rolled off the plate. The revised sequence rotates the wrist after lifting, releases and retreats. Tray slopes collide only with the ball to avoid interfering with closure. The bottom uses rolling friction. This version fixed the base and torso and disabled robot self-collision. The ball has a free joint and evolves under gravity and contact, with no attachment constraint or further pose assignments.

Reports in `sim_workspace/runs/episodes/g1-fixed-acceptance` and `g1-fixed-repeat` agreed. Peak lift was 9.43 cm, minimum lift during transfer and wrist rotation was 9.37 cm, and the ball settled clear of the fingers for 2.25 s with 2.13 cm final XY error. `physics_trace.jsonl` contains force and actuator targets. `g1-fixed-unreachable` returned `ik_failed`. Standalone and team Go2 handoffs agreed for the same seed. All six team trials reached pregrasp. Shared-scene grasp dynamics and base balance remained open at that point.

## 2026-11-23 · Separate Go2 and G1 modules

`sim_workspace/robots/go2/scout.py` owns the Go2 model, camera, leg chains, scan and localization. `sim_workspace/robots/g1/manipulation.py` owns the G1 model, standing pose, leg/arm chains and pregrasp. The inspector and Dex3-1 viewer moved alongside it. The empty top-level `src/` was removed. Shared scenes and handoff live in `workspace.py`, generic IK and foot trajectories in `kinematics.py`.

All six trials in `sim_workspace/runs/suites/robot-split/` localized and reached pregrasp. Reports, joint states and RGB-D arrays matched the baseline episode by episode. See the [troubleshooting manual](TROUBLESHOOTING.md) for the source references used at the time.

## 2026-11-23 · Organize files and persist run logs

Added root navigation. The existing G1 and Dex3-1 documents moved into `docs/` with identical SHA-256 hashes. Data, benchmark console output and replay logs were grouped under `sim_workspace/runs/` with early trials in `archive/`.

`sim_workspace/workspace.py:110–135` writes UTC timestamps, input, interpreter, stages, status and exception traces to each output directory's `run.log`. `sim_workspace/bench.py:73–92` saves the actual benchmark command, stdout, stderr and exit code. `report.json` holds events and metrics. `qpos.npy` holds replay poses.

`sim_workspace/runs/episodes/maintenance-check/` contains normal, injected localization-failure and missing-Go2-XML examples. All six repeats in `sim_workspace/runs/suites/maintenance-check/summary.json` localized and reached pregrasp. The troubleshooting manual describes the repair workflow.

## 2026-11-23 · Joint-level IK on the robot models

The first demo set root poses directly, so it could not test joint limits, foot paths or pregrasp reachability. `sim_workspace/kinematics.py:37–89` implements damped least squares over the MuJoCo Jacobian with limits, convergence tests and failure fallback. Lines 92–123 generate shared foot trajectories. Each robot module defines its chains. G1 initially stalled with straight legs. The bent-knee initialization in `sim_workspace/robots/g1/manipulation.py:41–47`, foot-orientation preservation and a higher pregrasp target let the solver proceed.

All six trials across three seeds reached pregrasp in `sim_workspace/runs/suites/ik-pose/summary.json`. Maximum foot residual was 1.98 mm. Maximum pregrasp residuals were 0.88 mm and 0.23°. Replay checks covered joint limits, FK, unreachable-goal fallback and rejection of arm paths through the table. Base routes were predefined at this stage. Dynamic balance, Dex3-1 grasp/lift/place, hardware tool-frame calibration, VLA and LLM coordination were outstanding.

## 2026-11-23 · Two-robot scene and external benchmark smoke tests

Initial RGB-D data and reports moved to `sim_workspace/runs/archive/suite-smoke/`. The test used simulator segmentation masks and scripted poses. All six trials produced localization reports. See the [baseline results](baseline-results.md). In a separate environment, two official ManiSkill G1 tasks reset and each took five random-action steps. The LIBERO Spatial launch command was checked. Reading its task directory requires the LIBERO environment.

## New-entry template

- Date and owner
- Symptom, last working stage and reproduction command
- Root cause and changed file, function and line in the tested revision
- Retest command, outcome and log or report path
- Open questions and next step

### Fixed-rig gravity regression

The older ball used MuJoCo's default gravity while moving G1 parts used `gravcomp=1`. `dex3-contact-v3` explicitly applies −9.81 m/s² along world Z and removes model-level compensation. Torque-limited position servos track IK. Both static tables gained collidable supports. The viewer identifies recorded replay.

With gravity, the ball fell 196.69 mm in 0.20 s, ending at −1.962 m/s. With all actuators disabled the wrist fell 27.85 mm in 0.10 s. Both zero-gravity controls had zero displacement. Six tests passed. `sim_workspace/runs/episodes/g1-gravity-v3/report.json` recorded 94.1 mm lift, 13.2 mm horizontal placement error, 2.25 s of stable placement and 0.472 mm maximum penetration against a 0.50 mm limit. This tested fixed-base grasping. Whole-body balance, Go2 walking dynamics, sequential team dynamics and hardware contact parameters still needed verification.

### Dynamics in a shared room

Three four-legged tables, two rimmed trays and task objects have free joints and move under gravity, contact and friction. Both robots have floating bases, foot contacts and limited joint torque. G1 lost balance at 0.294 s in the first powered test. Initialization later used the actual foot geometry for clearance and limited ankle/attitude feedback. Finger torque limits and furniture materials were simulation assumptions.

Three different object seeds each stood under power for 10 s. Final tilts were 0.61° for Go2 and 1.27° for G1. Unpowered, each met the instability criterion at 0.158 s and 0.244 s respectively. An 8 N horizontal force for 160 ms knocked the blue block from the table. Its center settled near 0.045 m. Results are in the three seed directories starting with `sim_workspace/runs/episodes/room-physics-seed-0` and in `room-physics-unpowered`. Six existing tests passed.

Port 8767 switched to live MuJoCo. This baseline covered torque-controlled standing and repeatable contact perturbation. The kinematics entry and fixed-grasp regression remained available. Walking stability, moving pick-and-place, team handoff under dynamics and real-room calibration were open.

### End-to-end task in the shared room

`team` now runs one continuous physics scene. Go2 generates swing-leg IK targets from velocity, attitude and foot contact, searches from the south and fits the ball center from RGB and depth. G1 stands at the table using limited joint torques, solves the wrist IK online in world coordinates, grips with thumb and index, then lifts, transfers, opens and retreats vertically first.

Run g exposed knee collision and instability during closure. In k the stance held but the middle finger caught the shallow support, limiting lift to about 7 mm. Run l lifted about 74 mm but dragged the ball out on retreat. Widening the stance, matching the sole collision geometry to the original foot, keeping the middle finger open, raising the release and first retreating vertically let seeds 0 and 1 place into the green tray. See `sim_workspace/runs/episodes/team-physics-reference/report.json`. Seed 0 had 1.31° maximum pelvis tilt, both feet in contact at 100% of samples, 0.491 m of Go2 travel, 1.73 mm localization error and 2.703 s stable placement. Maximum ball penetration occurred on landing at 0.554 mm, below 0.75 mm.

The yellow-tray run stopped at unreachable transfer IK. The blue block returned `unsupported_grasp_object`. G1 started at the table. Hardware calibration and free walking remained open.

## 2026-11-24 · Ordinary tabletop team trials

Added `workspace.py lab-trial` and `bench.py lab-suite`. The scene has a four-legged wooden table, two movable trays and a free-joint ball, block and cylinder placed directly on the tabletop. Ball contact includes rolling resistance. All three workpieces use assumed simulation contact parameters.

- [lab_layout](../sim_workspace/task_room.py#L130) leaves clearance at the table edges and between trays. In one trial the trays initially overlapped and the solver pushed the green tray onto the floor. Inspect the run's `tray_xyz_m`.
- [observe](../sim_workspace/lab_trial.py#L19) fits color and shape from RGB-D. All three misses were at the same far-side position. Examine the Go2 trajectory, saved RGB-D, table edge, tray occlusion, field of view and color mask. Occlusion and framing effects still needed separating.
- The [G1 locomotion adapter](../sim_workspace/robots/g1/locomotion.py#L50) runs the Unitree ONNX policy. After arrival it requests zero velocity and initializes standing torque feedback from measured joint positions. Inspect `g1_walk` for approach failures and `g1_stabilize` plus subsequent foot contacts for instability after raising the arm.
- [follow](../sim_workspace/robots/g1/room_grasp.py#L125) generates grasp and retreat IK poses. The ball originally overlapped the tray by 1.001 mm on landing. Lowering release height brought this to 0.471 mm on repeat under the same 0.75 mm threshold.

Nine combinations across seeds 0, 1 and 2 ran on macOS with MuJoCo 3.17.0. Three green-tray trials passed. Three failed in search, two failed IK during yellow-tray transfer and one lost its grasp during lift. See `sim_workspace/runs/flat-tabletop-evaluation/summary.json` and each run's `report.json`, `run.log` and `physics_trace.jsonl`. Checks covered lift, airborne contact, retention in transfer, stable release inside the tray and peak penetration. Two successful workpieces appear in `episode_000/replay.mp4` and `episode_005/replay.mp4`.

Six existing tests passed. On the same Mac, the legacy support fixture produced byte-identical trajectories with the old commit and current code. Both local runs exceeded the old penetration limit on landing. The earlier Linux reference had passed.

### 2026-11-24 · Go2 changes viewpoint and G1 adjusts its stance

- After a miss Go2 followed a known passage along the table to another view. The [viewpoint retry](../sim_workspace/lab_trial.py#L185) records observation points and the accepted view. [Connected components, tabletop bounds and shape fitting](../sim_workspace/lab_trial.py#L19) reject edge fragments. The northeast view recovered all three prior misses, with center errors of 0.103, 0.201 and 1.014 mm.
- The [stance loop](../sim_workspace/lab_trial.py#L248) tries table-edge stances and transfer wrist angles from the object and tray coordinates. The gait policy moves the robot, then the loop evaluates measured stance after both feet settle. [TabletopReach](../sim_workspace/robots/g1/room_grasp.py#L49) checks joint-limited IK in a separate MuJoCo state. The [shared execution pose](../sim_workspace/robots/g1/room_grasp.py#L13) changes the approach angle for close targets in front of the torso. Both earlier transfer failures and a previously undetected blue block reached the yellow tray.
- The nine reruns used MuJoCo 3.17.0 with matching seeds, objects, trays and initial positions. Placement improved from 3/9 to 6/9, RGB-D handoff from 6/9 to 9/9 and yellow-tray placement from 0/3 to 3/3. The largest overlap in successful runs was 0.635 mm against the same 0.75 mm limit.
- Remaining failures: the seed 0 cylinder contacted the yellow rim during release, reaching 1.320 mm overlap. After repositioning twice, the seed 1 red ball run retained 49 mm stance error against a 40 mm tolerance. The seed 2 red ball lost its grasp after a 13.8 mm lift. Logs, replay, RGB-D and `summary.json` are in `sim_workspace/runs/flat-tabletop-adaptive-evaluation/`.

## 2026-11-25 · Editor preview, colors and diagnostic logging

- In the robosuite two-bin layout, the [lightweight editor preview](../sim_workspace/scene_preview.py#L10) reduced mesh objects from 107 to 18. One server-side pose update fell from 3.16 ms to 0.065 ms. Browser FPS and end-to-end SSH latency were unmeasured.
- Added and imported objects persist RGB in scene JSON. The object list shows material color codes. In a controlled setup the simulated Go2 camera distinguished red, green and blue, with red passing the existing threshold. Full search and grasp with arbitrary custom colors remained untested.
- The editor used port 8797 and `sim_workspace/runs/viewer/scene-editor-8797.log`. Saving an invalid name returned ID `2c2b05783ea6`. The server logged `save_scene` and a traceback at line 420 of `scene_editor.py`. Adding a shape logged `action_ok`. Six server unit tests passed.
- Server run `server-sync-check-1795582263` (seed 0, red ball to green) recorded `placed`, handoff, RGB-D and physics traces. The historical nine-run result was 6/9. The server development directory had no Git metadata to identify its sync source at that time.

## 2026-11-27 · Dual LiDAR demonstration

The server ran seed 0, red ball to green tray, on the ordinary tabletop. Go2's RGB-D handoff returned `localized`. G1 walked, grasped, lifted, transferred and released, ending `placed` at 19.508 s of simulation time. Each LiDAR recorded 196 frames, with ranges shaped `[196, 2, 360]`. This first run recorded LiDAR for observation.

`sim_workspace/runs/episodes/dual-lidar-rooftop-20261127-131835` contains `report.json`, `run.log`, `lidar.npz`, physics traces and `video/go2-g1-lidar-demo.mp4`. Six existing unit tests passed.

## 2026-11-27 · LiDAR velocity feedback and G1 jitter

Server, seed 0, red ball to green. `runs/episodes/nav-20261127-132815-baseline` recorded every physics step. The `smooth` variant enabled joint-target smoothing, `nav1` also enabled LiDAR navigation, and `barrier` added an obstacle. All four placed successfully. With the obstacle, Go2 adjusted requested translations on 16 of 31 scans and G1 on 11 of 16. MuJoCo recorded zero obstacle-contact steps.

Actual joint angles in `g1_control.npz` were sampled at `dt_s` = 1 ms. The analysis removed the first and last 30 samples of each stage, applied a 12 Hz third-order forward–backward Butterworth high-pass filter, and computed overall non-finger joint RMS. Baseline to smoothing alone: walking 0.075° → 0.074°, arm raise 0.028° → 0.011°, final rest 0.033° → 0.009°. With unchanged PD gains, the 50 Hz gait-policy targets and 25 Hz Cartesian IK targets were smoothed at the physics step with 8 ms and 12 ms time constants respectively. Two extra trials that reduced G1 speed and limited acceleration failed at closure and lift. The retained configuration passed grasp and placement.

## 2026-11-28 — Controller action chunks

Seed 0, red apple to green tray with scout barrier. The lab trial now logs pre-step joint targets, measured states and torque for the Go2 search and G1 manipulation stages. The rerun at sim_workspace/runs/episodes/chunks-20261128-173145-barrier/episode placed the object. All 977 stored world configurations exactly matched nav-20261127-132815-barrier. G1 produced 26 windows and Go2 produced 5. The G1 arm targets and measurements were cross-checked against the 1 kHz recording. See `docs/TRAJECTORY_CHUNKS.md` in the server workspace for field definitions.

## 2026-11-28 — Synchronized whole-episode training data

Added opt-in full-rate tabletop recording, a torso RGB-D camera, a batch collector, a training reader and a whole-episode verifier. Two obstacle trials at sim_workspace/runs/datasets/team-20261128-203730 were verified frame by frame. Red apple to green tray (seed 0) placed successfully: 19,530 steps, 492 paired frames, 485,294,509 bytes. Its replay matched all 977 stored configurations of the previous reference. Blue block to yellow tray (seed 1) reached the reposition stage and timed out: 18,386 steps, 462 paired frames, 462,181,294 bytes. Repeating the batch command reused the failed-but-complete episode. Both are controller demonstrations; the second trial remains an open manipulation-approach case. A new trial with a changed policy should use a new dataset root. See `docs/TRAINING_DATA.md` in the server workspace.

## 2026-12-01 — Seed 1 tabletop stance and six-task evaluation

The previous blue block to yellow tray trial timed out after 13 s at a 5.90 cm stance error. Table-edge LiDAR slowed a 0.14 m/s forward request to roughly 0.05 m/s. The precise approach in sim_workspace/lab_trial.py now commands enough speed outside a 2.2 cm per-axis deadband, and orders existing candidate stances by a forward working distance of 30 cm from the grasp/release midpoint. The existing LiDAR corrections, IK feasibility checks, stable-arrival criteria, timeout and physical placement checks remain in use.

On the corrected controller, the same seed and obstacle setting reached the new stance in 0.886 s at a 2.22 cm error. Physical lift was 7.24 cm and the block settled in the yellow tray for 3.024 s. Both blue-block trials placed successfully. Red apple to green tray timed out during repositioning, red apple to yellow tray failed to establish opposing finger contacts, and both purple-cylinder trials timed out on the initial G1 approach. These six single-seed trials share the same initial world state, controller source hashes and locomotion weight hash. All six training episodes passed full frame and transition verification (3,369 RGB-D pairs in total), and the seven existing tests passed.

Server CSV with per-task paths and outcomes: `sim_workspace/runs/datasets/seed1-reposition-20261201T052609Z/results.csv`.

## Go2 LiDAR map handoff and tabletop manipulation · scout-map-20261201T132241Z

The comparison used the same physical room, scout obstacle, three objects, two trays and 320 × 240 cameras on both robots. Seed 1 was used for development. Seeds 1, 2 and 3 ran with identical code and gait weights. Each cell below is one official episode.

| Object | Tray | Seed 1 | Seed 2 | Seed 3 | Placed |
|---|---|---|---|---|---:|
| Blue block | Green | Placed | close / ik_failed | transfer / dropped_in_transfer | 1/3 |
| Blue block | Yellow | Placed | close / ik_failed | Placed | 2/3 |
| Purple cylinder | Green | Placed | Placed | Placed | 3/3 |
| Purple cylinder | Yellow | Placed | Placed | Placed | 3/3 |
| Red apple | Green | Placed | Placed | Placed | 3/3 |
| Red apple | Yellow | Placed | g1_stabilize / g1_lost_balance | Placed | 2/3 |

Seed 1 originally placed 2/6. Both cylinder runs timed out about 12.1 cm short. G1 now follows waypoints through space observed by Go2. At a blocked table edge it selects forward or lateral motion according to local LiDAR clearance. For stance failures, inspect `walk_to`, `follow_route` and `g1_reach_check` in `lab_trial.py`, then compare `requested_velocity` with `applied_velocity` in `lidar.npz`.

The apple previously rolled after fingers or wrist struck a table leg or tabletop during arm raise. `entry_waypoint` in `room_grasp.py` checks the approach, `grasp_source` in `lab_trial.py` adjusts grip height on the sphere, and transfer for deep targets rotates the wrist for elbow–torso clearance. Inspect finger force and object height during `raise_arm`, `close` and `lift`. The trays can move. `observe_tray` in `tray_localization.py` measures them again after lift. For rim landings, inspect `tray_rgbd.npz` and `tray_rgbd_update.applied_shift_m`.

Map registration and robot localization use simulator world poses. `scout_map.npz` contains Go2 LiDAR mapping data, `handoff.json` gives the object center and route from G1's start, and `report.json` records G1's executed `map_route`. Physical acceptance requires contact grasp, lift clear of support, stable released placement on the tray bottom and a maximum penetration of 0.75 mm. Obstacle contacts are counted separately in `obstacle_contact_steps`.

Training root: `/data/bj2410/serendipity/scout-map-20261201T132241Z`. Each episode's `training/` contains physics-step states, targets, actuator controls, contacts and synchronized dual-camera RGB-D. `episode-audit.csv` lists paths, statuses and physical evidence. `verification.json` holds episode verification. `source_sha256.json` and `controller-sources.tar.gz` preserve the evaluated code and hashes. See the [per-episode results and videos](experiments/2026-12-01-scout-map.en.md).

14/18 episodes placed. Seed 1 achieved 6/6, and held-out seeds 2 and 3 achieved 8/12 together. Six runs recorded a Go2 body or right-front-leg contact with the search obstacle. Requiring placement without that contact gives 10/18. All 18 training recordings passed verification, totaling 12,216 synchronized frame pairs. See `failure-details.json` for failures and `obstacle-contacts.txt` for contact stages and body parts.

Troubleshooting anchors in this run's source archive: `scout_map.py:51` (route feasibility), `lab_trial.py:247` (handoff route tracking) and `:350` (grasp compensation), `robots/g1/room_grasp.py:114` (approach clearance), and `tray_localization.py:6` (tray remeasurement).

## 2026-12-01 · Team experiment video archive

The archive contains all 18 full episodes, including 14 placements and four failures, with an overview and both robot cameras. The run table identifies the failure stage for each seed. [Experiment report, route maps and videos](experiments/2026-12-01-scout-map.en.md)
