# Humanoid manipulation with Dex3-1: controller development and troubleshooting

[中文](dex3-1_control_development_log.md) · **English** · [All logs](logs/README.en.md)

[Jump to the parameter guide](#parameter-guide)

This record starts after the team had MuJoCo, G1, the SSH tunnel and the mjviser web viewer working. It covers the change of hand model, the controller, symptoms, diagnostic evidence, fixes and their verification.

**Version 2, 2026-11-10.** Parameter definitions, adjustment examples, search terms and diagnostic tables were added to the observations recorded on 2026-11-06. The measurements apply to the model and configuration tested then.

The maintained viewer entry point is `sim_workspace/robots/g1/view_g1.py`. Merge verified experiments there. Extract a module when a feature becomes independent. Parallel copies named `view_g1_dex3.py` or `preview_dex3.py` previously made it hard to tell which version was running.

## 0. Finding a fault

For tuning, start with [the parameter guide](#parameter-guide), particularly §§2.5.1 and 2.5.10.

| Symptom or task | Search in `sim_workspace/robots/g1/view_g1.py` | Section |
|---|---|---|
| G1 appears without dexterous hands | Model path at `XML = ROOT / (...)` | 2, 5.1 |
| Viewer loads but fingers stay still | `Viewer(..., step_fn=step)` and `def step(...)` | 3, 5.3 |
| The whole body moves | In-memory XML removal of joints and actuators outside the right hand | 3.2, 5.2 |
| Fingers twitch or oscillate | `model.opt`, `model.dof_damping`, gains, `mujoco.mj_step` and contacts | 3.3, 3.7, 5.4–5.7 |
| Only one joint moves | Selection in `goal` or `moving_joints` | 3.4, 5.3 |
| Index 1 target changes while its measured angle stays still | Gains, `data.ctrl`, number of calls to `mj_step`, velocity log | 3.5–3.6, 5.4–5.5 |
| `IndentationError` or `SyntaxError` | Scope of `global next_log_time`, indentation and end of `step` | 3.6, 5.4 |
| The same timestamp prints repeatedly | Timer condition using `next_log_time` | 3.6, 5.5 |
| Index 0 shakes at high speed with contacts enabled | Contact Diagnostics, `geom_bodyid`, `contact/exclude` | 3.7–3.9, 5.6–5.7 |
| 10–12 contacts, about 20 mm penetration | The three body pairs in the XML exclusions | 3.8–3.9, 5.2 |
| Web page does not open | `ViserServer(host="127.0.0.1", port=8765)`, SSH tunnel, old processes | 6 |
| Moving from finger motion to a grasp | Revisit the locked-body, zero-gravity assumptions | 7 |
| Change amplitude, speed, PD, damping, collision or logging | Parameter search terms and examples | 2.5 |

Use Cmd+F in the remote VS Code file. Names such as `def step`, `model.opt` and `contact = root.find("contact")` remain searchable when line numbers move.

## 1. Starting configuration and project layout

The server had Miniconda and a Python 3.10 environment named `simulator`. The project lived in `~/projects/humanoid_manipulation/`. Python and MuJoCo could load the base Unitree G1. After XQuartz and X11 forwarding produced GLX context errors, the team switched to mjviser on the server, a local SSH port forward and a Mac browser. The viewer ran at <http://localhost:8765>.

Files used in the Dex3-1 work:

```text
/home/bj2410/projects/humanoid_manipulation/
├── README.md                  # Main README (environment and basic viewer)
├── src/
│   └── view_g1.py            # Maintained run, control and visualization entry point
└── third_party/
    ├── unitree_mujoco/       # Original G1 simulation repository; the hand test loads its model from unitree_ros
    └── unitree_ros/          # Official G1 robot description with Dex3-1
        └── robots/
            └── g1_description/
                ├── g1_29dof_with_hand_rev_1_0.xml
                └── meshes/
```

The Python script edits a parsed copy of the MJCF in memory. Keep the upstream XML under `third_party/unitree_ros/` available as the original reference.

**Server process**

```bash
conda activate simulator
cd ~/projects/humanoid_manipulation
python sim_workspace/robots/g1/view_g1.py
```

**Mac terminal** (requires a route to the server's internal network)

```bash
ssh -N -L 127.0.0.1:8765:127.0.0.1:8765 bj2410@10.228.8.244
```

Open <http://localhost:8765> on the Mac. After saving a Python change, stop the old viewer, restart `python sim_workspace/robots/g1/view_g1.py`, then refresh the browser. A connected SSH tunnel can stay open. Keep the service bound to loopback.

## 2. Choosing the Dex3-1 model from unitree_ros

### 2.1 What the two repositories supply

| Repository | Role |
|---|---|
| `third_party/unitree_mujoco/` | Base G1 MJCF used in the initial model check, `unitree_robots/g1/scene.xml` |
| `third_party/unitree_ros/` | `robots/g1_description/g1_29dof_with_hand_rev_1_0.xml`, a G1 with two seven-DoF hands |

MuJoCo loads the second MJCF directly from Python. This experiment ran without installing or starting ROS and used one complete model.

### 2.2 Verified model information

The inspection used this command:

```python
m = mujoco.MjModel.from_xml_path(
    "third_party/unitree_ros/robots/g1_description/"
    "g1_29dof_with_hand_rev_1_0.xml"
)
print(m.nu)
```

It printed `Total actuators: 43`: 29 body actuators and 14 hand actuators. Each hand had seven finger joints. The right-hand controller selected these seven:

```text
right_hand_thumb_0_joint
right_hand_thumb_1_joint
right_hand_thumb_2_joint
right_hand_index_0_joint
right_hand_index_1_joint
right_hand_middle_0_joint
right_hand_middle_1_joint
```

The full MJCF had `model.nu=43`. Removing the other actuators for the in-memory hand diagnostic yielded `model.nu=7`. Actuator and joint IDs refer to the particular compiled model.

### 2.3 Interpreting ctrlrange=[0,0]

The right-hand motor inspection returned:

```text
ctrlrange = [0. 0.]
limited = False
```

With `actuator_ctrllimited=False`, the two zeros do not clamp the input. Inspect the gear, the actuator force limits on the joint, the controller's own clamp and the measured response to `data.ctrl`.

<a id="parameter-guide"></a>

<a id="parameter-guide"></a>

## 2.5 Parameter guide

For an adjustment, start with §§2.5.1 and 2.5.10. The tested values below describe the fixed G1 body with seven moving right-hand joints and no external object. Hardware requires separate calibration. All search terms refer to the same `view_g1.py` entry point.

### 2.5.1 Where to change each parameter

| Desired change | Search term | Tested value | Example adjustment | What to monitor |
|---|---|---|---|---|
| Larger finger excursion | `goal = start +` | `0.12 * (hi - lo)` | Try `0.15 * (hi - lo)` on its own | Limits, measured angle, `data.ncon` |
| Smaller excursion | `goal = start +` | 0.12 | Try 0.08 | Zoom in on the hand to see small movements |
| Slower motion | `data.time / 8.0` | 8 s | Try 12 s | Peak target speed should decrease with the same physics step |
| Faster motion | `data.time / 8.0` | 8 s | Try 6 s | Tracking error, oscillation, contact impacts |
| Move only the index finger | `goal = start +` | All seven move | Select `moving_joints`. Set other goals equal to their starts | PD still holds the other joints |
| Reduce lag | `kp = 0.3` | 0.3 | Check velocity, contacts and saturation, then change gain in small steps | Excessive gain can cause oscillation |
| Diagnose fast shaking | `kd = 0.002`, damping, step count, contacts | 0.002 / 0.05 | Rule out duplicate integration and contacts first | Both `kd=0.12` and assembly contacts caused problems during development |
| Motor frequently clips | `low, high = -0.15, 0.15` | ±0.15 | Identify the target, contact, velocity or transmission issue | This is an added diagnostic input bound |
| Fewer log messages | `next_log_time += 0.5` | Every 0.5 s | Try 1.0 s | Only the output frequency changes |
| Finer physics steps | `model.opt.timestep` | 0.001 s | Try 0.0005 s if needed for diagnosis | More compute. Recheck the collision and controller separately |
| Change gravity | `model.opt.gravity` | Zero | Design the support and initial pose before restoring it for object tasks | Gravity acts on the whole model |
| Contacts suddenly increase to 10–12 | `contact = root.find("contact")` | Three assembly-pair exclusions | Insert the exclusions before compiling the XML | Grasping requires contact elsewhere |
| Change web port | `port=8765` | 8765 | Change the server and corresponding `ssh -L` mapping | Check that the forwarded ports match |

The successful diagnostic combined a 0.001 s step, IMPLICITFAST, damping 0.05, gains 0.3 and 0.002, input clamp ±0.15, excursion fraction 0.12 and an 8 s cycle. Gravity was off. Contacts were on with the three identified assembly pairs excluded.

### 2.5.2 Variables and MuJoCo arrays

| Field | Meaning and units | How it is used |
|---|---|---|
| `XML` | MJCF file path, a Python `Path` | Change when switching model revisions |
| `root`, `tree` | Parsed XML objects | Edit elements such as joints and contacts in memory |
| `model` | Compiled `MjModel` with masses, inertia, joints, actuators and collision geometry | Read or adjust model parameters |
| `data` | `MjData` with state, controls, time and contacts | Read and update during control |
| `name` | A joint name, e.g. `right_hand_index_0_joint` | Select joints or change models |
| `j`, `jid` | Joint ID in this model (integer) | Look up by name |
| `aid` | Actuator ID (integer) | Look up by name and index `data.ctrl` |
| `qadr` | Start index in `data.qpos` | Read from `model.jnt_qposadr[j]` |
| `vadr` | Start index in `data.qvel` | Read from `model.jnt_dofadr[j]` |
| `q`, `data.qpos[qadr]` | Measured hinge angle in radians | Read for feedback in a dynamics run |
| `dq`, `data.qvel[vadr]` | Angular speed in rad/s | Read for damping feedback |
| `data.ctrl[aid]` | Actuator input, units depend on actuator and gear | Update each control step |
| `model.actuator_gear[aid, 0]` | Transmission gain mapping input to generalized force | Approximately one here. Recheck for a different model |
| `lo, hi` | Joint range in radians | Read from `model.jnt_range[j]` |
| `start`, `goal` | Endpoint targets in radians | Tune inside the joint limits |
| `phase` | Dimensionless interpolation from 0 to 1 and back | Depends on period and trajectory formula |
| `target` | Desired angle at the current time, radians | Computed each step |
| `torque` | PD output, approximately N·m for this motor with gear near one | Controller computes and clamps it |
| `data.time` | Elapsed simulation seconds | Advances with simulation steps, independently of wall-clock time |
| `data.ncon` | Number of detected contacts | Observe as a diagnostic |
| `c.dist` | Signed surface distance in meters | A negative value usually indicates penetration |
| `c.efc_address` | Address in the constraint array | A negative value usually indicates an inactive constraint. Read forces separately |
| `next_log_time` | Next output threshold in simulation seconds | Set the log cadence independently of the physics timestep |

For example, joint ID 37 in the original 43-actuator model cannot be carried over to the seven-actuator model. Look up the name after compiling.

### 2.5.3 Range, start, goal and excursion fraction

```python
lo, hi = model.jnt_range[j]
start = lo + 0.25 * (hi - lo)
goal = start + 0.12 * (hi - lo)
```

`hi - lo` is the joint's entire travel. The start is 25% into that interval. The goal advances a further 12% of the travel in the direction of increasing joint angle. The thumb and index axes can give different visible motion for the same numerical direction. The actual angle also depends on actuation, constraints and contacts.

For an index joint spanning 0 to 1.5708 rad, these choices give a start of about 0.3927 rad and a goal of 0.5812 rad (roughly 0.393 → 0.581 in the trace). Changing the fraction from 0.12 to 0.20 changes the excursion from about 0.1885 to 0.3142 rad. Check limits and contacts on the joint being tested.

To change excursion, search for `goal = start +`. Try 0.15 to increase it or 0.08 to reduce it, then restart the viewer. Compare target, measured angle, velocity and contact count before increasing further. Jumping straight to 1.0 requests the whole range.

To move both index joints, set the goals inside the loop that builds `hand`, before `hand.append(...)`:

```python
moving_joints = {
    "right_hand_index_0_joint",
    "right_hand_index_1_joint",
}
if name in moving_joints:
    goal = start + 0.12 * (hi - lo)
else:
    goal = start
```

The other five joints still receive holding torque at `goal=start`. To give each digit its own excursion, insert a small dictionary at the same location. The example values are diagnostic targets:

```python
fraction_by_joint = {
    "right_hand_thumb_0_joint": 0.08,
    "right_hand_thumb_1_joint": 0.10,
    "right_hand_thumb_2_joint": 0.10,
    "right_hand_index_0_joint": 0.12,
    "right_hand_index_1_joint": 0.12,
    "right_hand_middle_0_joint": 0.12,
    "right_hand_middle_1_joint": 0.12,
}
goal = start + fraction_by_joint[name] * (hi - lo)
```

A negative excursion moves toward decreasing joint angle. Keep the goal in `[lo, hi]`. Derive OPEN, PINCH and HOLD targets from fingertip geometry and contact.

### 2.5.4 Speed, phase and the eight-second cycle

```python
phase = 0.5 - 0.5 * np.cos(2.0 * np.pi * data.time / 8.0)
target = start + phase * (goal - start)
```

The smooth trajectory starts at `start` at 0 s, reaches the midpoint at 2 s, `goal` at 4 s, the midpoint again at 6 s and `start` at 8 s. Eight seconds covers the round trip. Change the denominator to 12.0 for slower motion or try 6.0 for faster motion. Faster targets can demand more torque and increase tracking error. Set movement speed through the period while keeping the physics timestep fixed.

`np.pi` and `np.cos` implement the cosine. The angle is `2π × time / T`. The blend `0.5 − 0.5 cos(...)` gives zero target velocity at both endpoints. A grasp sequence needs separate stages for opening and closing.

### 2.5.5 PD control and tuning

```python
q = data.qpos[qadr]
dq = data.qvel[vadr]
kp = 0.3
kd = 0.002
torque = kp * (target - q) - kd * dq
```

The input is `Kp × (target angle − measured angle) − Kd × measured angular velocity`.

| Term | Value | Interpretation |
|---|---|---|
| `kp` | 0.3 | With gear near one, approximately N·m/rad. Increasing it can reduce lag and increase overshoot, impact or oscillation. Lower gains can struggle against loads |
| `kd` | 0.002 | Approximately N·m·s/rad here. Increasing it resists motion, but excessive velocity feedback on a low-inertia joint can generate large reverse torque or numerical oscillation. A low value can leave the system underdamped |
| `target - q` | Varies | Measured tracking error. Watch its evolution over time |
| `dq` | Measured | Speed spikes call for inspection of contacts, integration and constraints |

Index 1 barely moved despite changing targets and frequent ±0.15 inputs. The team reduced `kd` from 0.12 to 0.002 and subsequently corrected duplicate integration and assembly collisions. These observations validate the combined configuration. They do not isolate the effect of the gain change.

1. Start with gains 0.3 and 0.002. Check for one integration step per callback and for unexpected assembly contacts.
2. If measured motion consistently lags a changing target with normal contacts and unsaturated controls, try a small change to `kp` alone.
3. For reversing velocity spikes, inspect contact pairs and the timestep before changing damping.
4. Check `goal-start` and viewer zoom if the movement is hard to see.
5. Hold the target trajectory fixed and change one parameter per run. Compare peak speed, maximum and mean absolute error, saturation count and number of contacts.

Gear, inertia, friction and control interfaces can differ on the physical hand. These gains were tested in the simplified simulation.

### 2.5.6 Input clamps and actuator force limits

```python
low, high = -0.15, 0.15
if model.jnt_actfrclimited[jid]:
    joint_low, joint_high = model.jnt_actfrcrange[jid]
    low = max(low, joint_low)
    high = min(high, joint_high)
data.ctrl[aid] = np.clip(torque, low, high)
```

The experiment added a ±0.15 diagnostic input clamp. For example, `np.clip` turns a computed input of 0.30 into 0.15. When `model.jnt_actfrclimited[jid]` is set, intersect the test interval with `jnt_actfrcrange`, the bound on the sum of actuator forces at that joint. Other constraints include `actuator_ctrllimited`, `actuator_forcelimited` and `actuator_forcerange`. For a simple motor with gear near one, the command approximates joint torque in N·m. Recheck the mapping for another actuator or gear. Section 2.3 explains the inactive `ctrlrange=[0,0]`.

Repeated `torque=+0.150` or `-0.150` flags saturation. Inspect joint blockage, collisions, goals and large opposing derivative terms before increasing the limit.

### 2.5.7 Timestep, integrator, gravity and damping

```python
model.opt.timestep = 0.001
model.opt.integrator = mujoco.mjtIntegrator.mjINT_IMPLICITFAST
model.opt.gravity[:] = 0
for j in range(model.njnt):
    if model.joint(j).name.startswith("right_hand_"):
        model.dof_damping[model.jnt_dofadr[j]] = 0.05
```

| Setting | Tested value | Meaning and trade-off |
|---|---|---|
| `model.opt.timestep` | 0.001 s | One millisecond per integration step, about 1,000 steps per simulated second. Smaller steps cost more and may improve numerical stability. The viewer has its own refresh rate |
| `model.opt.integrator` | `mjINT_IMPLICITFAST` | Integrator used in the damped contact test. A change can affect results and runtime |
| `model.opt.gravity[:]` | `[0,0,0]` | Isolates hand control. Restoring approximately `[0,0,-9.81]` affects every moving mass |
| `model.dof_damping[...]` | 0.05 | Passive joint viscosity, N·m·s/rad for a hinge. Increasing it can resist motion and increase lag. It acts separately from the controller's derivative gain |
| `mjDSBL_CONTACT` in `disableflags` | Bit cleared | Contact processing is enabled. Setting the bit disables contacts globally |

The 0.001 s timestep advances the physics clock. The 8.0 s period in `phase` determines how long the fingers take to move out and return. Gravity was disabled to isolate fixed-body motor control. With a grasped cylinder, specify its mass, friction and free degrees of freedom, enable gravity and repeat the tracking and contact tests.

### 2.5.8 Collision filters and the 20 mm penetration

1. `model.opt.disableflags &= ~int(mujoco.mjtDisableBit.mjDSBL_CONTACT)` enables contact processing. Setting the disable bit with `|=` suppresses all contacts.
2. An in-memory XML `<contact><exclude body1="..." body2="..."/></contact>` suppresses just the specified body pair.
3. Inspect `data.ncon`, `c.dist`, `c.efc_address` and the body IDs from `geom_bodyid` to identify the contacting parts and signed distance.

The persistent 16–20 mm overlaps involved `right_wrist_yaw_link` and three finger roots. Excluding those three adjacent assembly pairs before compiling the in-memory XML produced `Contacts detected: 0` with no external object. The upstream file stayed intact.

With a cylinder, finger–object contacts are expected. For a large penetration, inspect the body names before editing filters. Finger–object and finger–table contacts carry physical information in the grasp task.

### 2.5.9 Viewer, port forwarding and logging

```python
server = viser.ViserServer(host="127.0.0.1", port=8765)
Viewer(model, data, server=server, step_fn=step).run()
```

The server binds to `127.0.0.1`. Forward to that loopback address with the matching remote port, e.g. `ssh -N -L 127.0.0.1:8765:127.0.0.1:8765 ...`. If the viewer moves to port 8766, update the tunnel. `step_fn=step` supplies the custom motor controller to the viewer. Without the callback, the scene can display while the controller stays idle.

`next_log_time = 0.0` and an increment of 0.5 print at half-second intervals of simulation time. An increment of 1.0 reduces printed output. `flush=True` flushes the stream. Neither changes the control rate.

`mujoco.mj_forward(model, data)` computes the derived values of the current configuration without advancing time. The earlier kinematic preview wrote angles to `qpos` and called forward. The motor controller writes `data.ctrl` before a single `mj_step` per callback.

### 2.5.10 Troubleshooting by symptom

| Observation | Check first | Diagnostic sequence |
|---|---|---|
| Finger motion is hard to see | `goal = start + 0.12 * (...)` | Zoom in, verify target motion, then make a small excursion change before touching gains |
| Only Index 0 moves | `moving_joints`, `goal` | Compare both targets with both measured angles before judging the motor |
| Target changes, angle hardly moves | Controls, gains, contacts, stepping | Check saturation, velocity spikes, contact pairs and callback step count. Preserve joint limits |
| Velocity suddenly reaches ±5 rad/s | Contacts, number of steps, `kd`, timestep | Inspect the body pair, verify one integration step, then test gains under the existing clamp |
| 10–12 contacts with 16–20 mm penetration | `contact/exclude` | Identify wrist–root assembly pairs and exclude only the confirmed pairs |
| Smooth velocity but persistent lag | Period, excursion, `kp` | Slow the trajectory, check saturation and contacts, then vary one gain |
| Bring the right arm into the test | XML joint-removal loop | Keep the seven arm DoFs, redesign the initial pose and controller, check collision filters. Selecting finger targets alone cannot restore removed arm joints |
| New object has no contact | `mjDSBL_CONTACT`, object geom/free joint, collision settings | Check that contacts are on, collision geometry exists, fingers reach the object and filters allow interaction |
| Model loading fails | `XML`, `compiler.set("meshdir",...)`, XML processing | Check MJCF path, mesh paths and joint names before reinstalling |
| Viewer does not update | `step_fn=step`, old server process | Stop the old viewer, restart it, refresh the browser and check the SSH tunnel |

### 2.5.11 Optional single-file parameter block

To collect the main tuning values at the top of the existing script, place this block after the `XML` assignment:

```python
# === Experiment tuning: only for fixed-body Dex3 diagnostic ===
SIM_DT = 0.001           # s, physics step duration
JOINT_DAMPING = 0.05    # passive joint damping
START_FRACTION = 0.25   # initial joint position in [lo, hi]
MOTION_FRACTION = 0.12  # motion amplitude as fraction of joint range
CYCLE_SECONDS = 8.0     # s, full there-and-back motion period
KP = 0.3                # PD position gain
KD = 0.002              # PD velocity gain
CTRL_LIMIT = 0.15       # extra symmetric motor-input cap for this test
LOG_INTERVAL = 0.5      # s of simulation time, between diagnostic prints
VIEWER_PORT = 8765      # server web viewer port
```

Replace the old literals at their use sites, one at a time:

```python
model.opt.timestep = SIM_DT
model.dof_damping[model.jnt_dofadr[j]] = JOINT_DAMPING

start = lo + START_FRACTION * (hi - lo)
goal = start + MOTION_FRACTION * (hi - lo)

phase = 0.5 - 0.5 * np.cos(2.0 * np.pi * data.time / CYCLE_SECONDS)

kp = KP
kd = KD
low, high = -CTRL_LIMIT, CTRL_LIMIT
next_log_time += LOG_INTERVAL

server = viser.ViserServer(host="127.0.0.1", port=VIEWER_PORT)
```

Search for remaining 0.12, 8.0 and 0.15 literals, check `KP/KD` names and run `python -m py_compile sim_workspace/robots/g1/view_g1.py`. Restart the viewer. The ten constants can then be adjusted together in one location.

### 2.5.12 Template for a parameter experiment

Record each actual change at the end of the log:

```text
Date / experiment:
Baseline model: G1 + Dex3-1 / fixed-body / 7 joints
Single change: for example, MOTION_FRACTION 0.12 → 0.15
Other parameters: keep the baseline from section 4
Expected behavior: a visibly larger right-hand curl
Evidence: viewer observation..., target/actual error..., maximum velocity..., ncon...
Outcome: passed / failed / needs review
Rollback: 0.15 → 0.12
```

A record of the previous value, changed location and result lets the next developer reproduce or revert the last adjustment.

## 3. Debugging chronology

### 3.1 Duplicate viewer scripts

Development produced `view_g1.py`, `view_g1_dex3.py`, `test_dex3_control.py` and `preview_dex3.py`. Several differed only in the model or control mode. The team consolidated the verified previews into `sim_workspace/robots/g1/view_g1.py` when organizing the original `src/` files. More complex IK and grasping could move to separate modules as needed. Starting that entry point still showed G1 with Dex3-1 in the Mac browser.

### 3.2 Whole-body movement in a hand-only test

G1 shook, rotated or drifted. Setting zero gravity left the floating base, legs, waist and arms free to evolve under `mj_step`.

1. Parse the official MJCF with `ET.parse(XML)`.
2. Keep the seven `right_hand_` joints and remove other joint and free-joint elements.
3. Keep the corresponding seven motors in the actuator block.
4. Delete keyframes with incompatible dimensions, set the absolute mesh directory and compile using `mujoco.MjModel.from_xml_string(...)`.

The edits go between the model path and compilation (§5.2). Only the right hand then has active mechanical degrees of freedom. The body is fixed in its default configuration. Restoring arm IK and grasping requires a different model and support strategy. This test provides no evidence of full-body balancing.

### 3.3 Rapid finger oscillation

The initial tests used a 0.001 s timestep, `mjINT_IMPLICITFAST` and passive damping of 0.05 per right-hand DoF. Early isolation tests disabled gravity and contacts, actuated a single index joint and reduced the excursion and input clamp. Look between model creation and data initialization for the physics settings, and in `def step` for gains (§§5.3–5.4). Several settings changed together. Later investigations identified contact geometry and a control-loop bug as well.

### 3.4 Only one index joint appeared to move

Initially only `right_hand_index_0_joint` received a changing goal. The others held `start`. Change the selection in the loop that builds `hand`:

```python
moving_joints = {
    "right_hand_index_0_joint",
    "right_hand_index_1_joint",
}

if name in moving_joints:
    goal = start + 0.30 * (hi - lo)
else:
    goal = start
```

Print both target and actual values. Index 0 moved. For Index 1 the target advanced from 0.436 to 0.698 rad while the measured angle stayed near 0.436 rad, confirming tracking failure.

### 3.5 Index 1 stalled and the motor saturated

Representative logs:

```text
Time 2.00 s
Index 0: target=0.629, actual=0.540
Index 1: target=0.698, actual=0.436, torque=-0.150
```

At other times torque switched between +0.150 and −0.150. The controller's own limit was active and tracking was poor. Keeping `kp=0.3`, reducing `kd` from 0.12 to 0.002 and fixing duplicate integration restored tracking for both index joints with the same ±0.15 clamp. The relevant part of `step` is:

```python
kp = 0.3
kd = 0.002
torque = kp * (target - q) - kd * dq
low, high = -0.15, 0.15
```

These settings were verified without an external load. Physical Dex3-1 gains require separate validation.

### 3.6 Indentation, duplicate integration and repeated timestamps

The following was the faulty implementation:

```python
for ... in hand:
    data.ctrl[aid] = ...
    mujoco.mj_step(model, data)  # Incorrect: integration after each motor update

mujoco.mj_step(model, data)      # Incorrect: another integration after the loop
```

With seven joints it advanced eight physics steps in one callback. Some versions also placed `global next_log_time` at the wrong indentation or pasted the log outside the function. The declaration belongs inside `step` and before the loop. Write all seven inputs first, then integrate once:

```python
def step(model, data):
    global next_log_time
    # ... compute phase ...
    for ... in hand:
        # ... set data.ctrl[aid] for all seven motors ...
        pass
    mujoco.mj_step(model, data)   # once per callback
    if data.time >= next_log_time:
        # ... print diagnostics ...
        next_log_time += 0.5
```

The `pass` above illustrates the control flow. The executable reference is in §8.

The early logger tested `int(data.time / dt) % 1000 == 0`. Numerical rounding could trigger several prints at the same boundary, repeating `Time: 1.00s`. Initialize `next_log_time = 0.0` outside `step`. After each half-second threshold, print once and increase `next_log_time` by 0.5.

Check syntax and indentation before running the simulation:

```bash
python -m py_compile sim_workspace/robots/g1/view_g1.py
```

For acceptance, both index joints tracked steadily. At `t=52.0s`, Index 0 had `target=0.8639/actual=0.8598` and Index 1 had `target=0.9599/actual=0.9552`. Both errors were below `0.005 rad`.

### 3.7 Seven joints tracked in free space but oscillated with contact

After testing the two index joints, all seven joints followed periodic targets with small errors. Torques stayed well within the test limit of `±0.15`. To restore contact, remove the disable setting during `model.opt` initialization or ensure the following:

```python
model.opt.disableflags &= ~int(mujoco.mjtDisableBit.mjDSBL_CONTACT)
```

Positions sometimes remained near their targets while index-joint velocities swung through `-4.66`, `-5.59` and `+4.83 rad/s`. A small position error can conceal rapid oscillation. Inspect `target/actual`, `velocity`, `torque` and `data.ncon` together.

### 3.8 Persistent contact penetration of approximately 16–20 mm

Initial output:

```text
Contacts detected: 10–12
geom_87 <-> geom_89 | distance ≈ -0.01995 m
geom_87 <-> geom_95 | distance ≈ -0.01594 m
```

The same geom pairs showed nearly constant `dist` from `t=0`. Changing the finger targets barely changed the deepest penetration. This suggested an assembly overlap. The original log only printed geom numbers. To identify the bodies, Contact Diagnostics used:

```python
b1 = int(model.geom_bodyid[g1])
b2 = int(model.geom_bodyid[g2])
body1 = model.body(b1).name or f"body_{b1}"
body2 = model.body(b2).name or f"body_{b2}"
```

| Geoms in this build | Bodies | Typical deepest penetration |
| --- | --- | --- |
| `87 ↔ 89` | `right_wrist_yaw_link` ↔ `right_hand_thumb_0_link` | `-0.019952 m` (19.95 mm) |
| `87 ↔ 99` | `right_wrist_yaw_link` ↔ `right_hand_index_0_link` | `-0.015944 m` (15.94 mm) |
| `87 ↔ 95` | `right_wrist_yaw_link` ↔ `right_hand_middle_0_link` | `-0.015908 m` (15.91 mm) |

Geom IDs depend on the compiled model and can change after adding an object or editing the XML. Resolve body names at runtime. All three pairs join the wrist to a finger root. The fixed-joint experiment changed collision filtering or contact behavior and let adjacent assembly geometries collide. This is a likely cause of the oscillation. These logs alone cannot establish that fixing the joints created new geometric overlaps.

### 3.9 Exclude the three adjacent assembly body pairs

Before compiling the in-memory XML, add three MuJoCo `<contact><exclude .../></contact>` body-pair exclusions. Insert them after `# Remove incompatible saved poses` and before `# Make mesh paths absolute` / `MjModel.from_xml_string` (§5.2).

```python
contact = root.find("contact")
if contact is None:
    contact = ET.SubElement(root, "contact")

for finger_body in [
    "right_hand_thumb_0_link",
    "right_hand_index_0_link",
    "right_hand_middle_0_link",
]:
    ET.SubElement(
        contact, "exclude",
        body1="right_wrist_yaw_link",
        body2=finger_body,
    )
```

Keep finger–object contact enabled for grasp tests. Retain the upstream meshes and XML. Increasing motor torque to push through a 20 mm overlap would leave the underlying collision in place.

The web viewer showed:

```text
Time: 11.00s
Contacts detected: 0
No contacts

right_hand_index_0_joint: target=0.5536, actual=0.5436, velocity=0.0584
right_hand_index_1_joint: target=0.6151, actual=0.6039, velocity=0.0649
```

At `t=10.50–11.50s` the seven joints had smooth velocities, small position errors and unsaturated torques. Removing the three abnormal contact pairs restored smooth tracking in this fixed-body test without an external object. Other self-collisions, grasp contact force, friction and holding ability still need separate validation.

## 4. Verified experimental configuration

This snapshot describes the simulation test. See §2.5 for parameter definitions and how to change them. Physical hardware parameters require separate validation.

| Setting | Value | Purpose or limitation |
| --- | --- | --- |
| Source model | `unitree_ros/.../g1_29dof_with_hand_rev_1_0.xml` | Official hand-equipped model |
| Degrees of freedom | Seven right-hand joints | Other joints locked in memory for this test |
| Compilation | `ET.parse` → remove other joints and actuators → `MjModel.from_xml_string` | Preserves upstream files |
| Timestep | `model.opt.timestep = 0.001` | 1 ms |
| Integrator | `mjINT_IMPLICITFAST` | Debug configuration |
| Gravity | `model.opt.gravity[:] = 0` | Disabled here. Revisit for object grasping |
| Contact | Enabled | Available throughout the model subject to filtering |
| Exclusions | Wrist ↔ thumb, index and middle roots | Validated for this fixed-body setup |
| Finger joint damping | `model.dof_damping[dof_id] = 0.05` | Debug value, uncalibrated against hardware |
| Control law | `kp=0.3`, `kd=0.002` | PD without contact-load calibration |
| Command limits | `[-0.15, +0.15]` | Test clamp per motor |
| Targets | `start = lo + 0.25*(hi-lo)`, `goal = start + 0.12*(hi-lo)` | Small periodic joint motion |
| Period | 8 s | `0.5 - 0.5*cos(2*pi*time/8)` |
| Dynamics | One `mujoco.mj_step` per `step_fn` callback | Avoid stepping twice |
| Logging | Every 0.5 s | Target, actual, velocity, torque, `data.ncon` and unique contact pairs |
| Viewer | `viser.ViserServer(host="127.0.0.1", port=8765)`, `Viewer(..., step_fn=step)` | Server process, Mac browser via SSH tunnel |

The fixed-body 7-DoF hand reproduced small periodic motions with motor PD after filtering the three wrist–finger-root contacts. At this milestone, open/fist/pinch postures, external-object grasping, gravity tests, right-arm IK, collision-aware planning and full pick-and-place were still outstanding.

## 5. Where to change the code

The anchors below follow the order of `sim_workspace/robots/g1/view_g1.py`. Search for the quoted identifiers in VS Code.

### 5.1 Model path — `XML = ROOT / (...)`

```python
ROOT = Path(__file__).resolve().parents[1]
XML = ROOT / (
    "third_party/unitree_ros/robots/g1_description/"
    "g1_29dof_with_hand_rev_1_0.xml"
)
```

Start here when changing robot models. The basic G1 `unitree_mujoco/.../scene.xml` is a different model. Recheck joint names, gear, meshdir, exclusions and limits for the new model.

### 5.2 Fix the body and exclude assembly contacts — `ET.parse` to `MjModel.from_xml_string`

```python
tree = ET.parse(XML)
root = tree.getroot()

hand_names = {
    j.get("name")
    for j in root.iter("joint")
    if (j.get("name") or "").startswith("right_hand_")
}
assert len(hand_names) == 7

for parent in root.iter():
    for child in list(parent):
        if child.tag in ("joint", "freejoint"):
            if child.get("name") not in hand_names:
                parent.remove(child)

actuators = root.find("actuator")
if actuators is None:
    raise RuntimeError("Missing actuator section")
for motor in list(actuators):
    if motor.get("joint") not in hand_names:
        actuators.remove(motor)

keyframes = root.find("keyframe")
if keyframes is not None:
    root.remove(keyframes)

contact = root.find("contact")
if contact is None:
    contact = ET.SubElement(root, "contact")
for finger_body in [
    "right_hand_thumb_0_link",
    "right_hand_index_0_link",
    "right_hand_middle_0_link",
]:
    ET.SubElement(
        contact,
        "exclude",
        body1="right_wrist_yaw_link",
        body2=finger_body,
    )

compiler = root.find("compiler")
if compiler is None:
    compiler = ET.SubElement(root, "compiler")
compiler.set("meshdir", str(XML.parent / "meshes"))

model = mujoco.MjModel.from_xml_string(
    ET.tostring(root, encoding="unicode")
)
```

This configuration isolates the fingers. When restoring the arm or planning arm trajectories, choose which joints to retain, check locked joint angles and reevaluate each exclusion. The script parses the original XML on every launch, so exclusions do not accumulate. Check for duplicates before adding exclusions to a separately saved custom model.

### 5.3 Physics options and finger targets — `model.opt` / `hand.append`

```python
model.opt.timestep = 0.001
model.opt.integrator = mujoco.mjtIntegrator.mjINT_IMPLICITFAST
model.opt.gravity[:] = 0
model.opt.disableflags &= ~int(mujoco.mjtDisableBit.mjDSBL_CONTACT)

for j in range(model.njnt):
    if model.joint(j).name.startswith("right_hand_"):
        model.dof_damping[model.jnt_dofadr[j]] = 0.05
```

To change motion amplitude or extend the test to seven joints, search for `start =` and `goal =` where the script builds `hand`. The seven-joint version uses:

```python
start = lo + 0.25 * (hi - lo)
goal = start + 0.12 * (hi - lo)
```

For an index-only test, set `goal = start` for the remaining joints. Joint-range endpoints describe positions. Motor inputs have different units.

### 5.4 PD and integration — `def step(model, data)`

```python
def step(model, data):
    global next_log_time
    phase = 0.5 - 0.5 * np.cos(2.0 * np.pi * data.time / 8.0)

    for name, jid, aid, qadr, vadr, start, goal in hand:
        target = start + phase * (goal - start)
        q = data.qpos[qadr]
        dq = data.qvel[vadr]

        kp = 0.3
        kd = 0.002
        torque = kp * (target - q) - kd * dq

        low, high = -0.15, 0.15
        if model.jnt_actfrclimited[jid]:
            joint_low, joint_high = model.jnt_actfrcrange[jid]
            low = max(low, joint_low)
            high = min(high, joint_high)

        data.ctrl[aid] = np.clip(torque, low, high)

    mujoco.mj_step(model, data)  # exactly once, outside the for loop
    # ...logging: see sections 5.5 / 5.6...
```

- For `NameError: next_log_time`, initialize `next_log_time = 0.0` before the function.
- For syntax or indentation errors, put `global next_log_time` inside `step` before reading it. Align `mj_step` with the `for` statement so it runs once per callback.
- If torque frequently reaches `±0.15`, inspect integration, contacts, velocity and joint targets before changing the clamp.
- Resolve joint IDs with `mj_name2id()` and addresses with `jnt_qposadr / jnt_dofadr`. Original model indices such as 37 or 42 can change.

### 5.5 Log timing — `next_log_time`

```python
next_log_time = 0.0
# inside step, after mj_step:
if data.time >= next_log_time:
    print(f"Time: {data.time:.2f}s")
    # ...print target/actual/velocity/torque...
    next_log_time += 0.5
```

Indent the example's `if` inside `step()`. For detailed contact logging, use §5.6.

### 5.6 Contact diagnostics

```python
print("Contacts detected:", data.ncon)
pairs = {}
for i in range(data.ncon):
    c = data.contact[i]
    g1, g2 = int(c.geom1), int(c.geom2)
    key = tuple(sorted((g1, g2)))
    if key not in pairs:
        pairs[key] = {"count": 0, "active": 0, "min_dist": float("inf")}
    pairs[key]["count"] += 1
    pairs[key]["active"] += int(c.efc_address >= 0)
    pairs[key]["min_dist"] = min(pairs[key]["min_dist"], float(c.dist))

for (g1, g2), info in sorted(pairs.items(), key=lambda x: x[1]["min_dist"]):
    b1, b2 = int(model.geom_bodyid[g1]), int(model.geom_bodyid[g2])
    print(
        f"Bodies: {model.body(b1).name or b1} <-> {model.body(b2).name or b2}; "
        f"points={info['count']}; active={info['active']}; "
        f"deepest={info['min_dist']:.6f} m"
    )
```

- `data.ncon` counts detected contact points. One geom pair can generate multiple points.
- `c.efc_address >= 0` identifies contacts with an active constraint. Detected contacts can exist without generating force.

- A negative `c.dist` usually indicates penetration. A persistent depth near `-0.02m` from startup warrants checking assembly geometry and collision filters.
- Print the body names behind IDs such as `geom_87` when diagnosing a pair.
- With no external object and only the three assembly pairs excluded, the expected baseline is `Contacts detected: 0`. Grasp contacts require their own test.

### 5.7 Viewer — `ViserServer` / `Viewer(...).run()`

```python
server = viser.ViserServer(host="127.0.0.1", port=8765)
Viewer(model, data, server=server, step_fn=step).run()
```

If G1 appears stationary, check `step_fn=step`, the simulation's play state and whether `start` differs from `goal`. Zoom in on the right hand.

## 6. Reproduction, verification and troubleshooting

### 6.1 After each code change

On the server:

```bash
conda activate simulator
cd ~/projects/humanoid_manipulation
python -m py_compile sim_workspace/robots/g1/view_g1.py
# Close your old viewer (Ctrl+C in its terminal; attach first if using tmux)
python sim_workspace/robots/g1/view_g1.py
```

On the Mac, leave the SSH forward running and refresh <http://localhost:8765>. Restart the Python process after saving changes in VS Code. Only one viewer can listen on port 8765.

### 6.2 Port or process problems

```bash
# Inspect server port 8765
ss -ltnp | grep 8765

# Inspect possible Python viewer processes
pgrep -af 'python.*view_g1'
```

Stop your own previous viewer first. Check ownership before terminating a process.

### 6.3 Remote viewer troubleshooting

| Symptom | Check |
| --- | --- |
| Cannot reach `localhost:8765` | Check the server's `python sim_workspace/robots/g1/view_g1.py` process and the Mac's `ssh -N -L ...` tunnel. |
| `Address already in use` | Stop your previous viewer, then restart. |
| Old motion still showing | Stop the server process with Ctrl+C and restart the script. |
| Body moves unexpectedly | Check for a floating base or other unlocked joints. |
| Hand visible but stationary | Check the Dex3 XML, changing targets, `step_fn=step` and simulation advancement. |
| Only Index 0 moves | Inspect `moving_joints` / `goal`, then compare `target` and `actual`. |
| Large velocities despite small position errors | Check for duplicate calls to `mj_step`, inspect `kd`, `data.ncon` and the contact pairs. |
| Initial `ncon=10–12` at the wrist and finger roots | Check that the three body-pair exclusions were added before compilation. |
| Excluded contacts still appear | Recompile using `MjModel.from_xml_string(...)`, restart and print `body1/body2`. |

### 6.4 Minimum acceptance log

Observed output:

```text
Fixed-body Dex3-1 physics test ready
Active joints: 7
Active actuators: 7

Time: 11.00s
right_hand_index_0_joint: target=0.5536, actual=0.5436, velocity=0.0584
right_hand_index_1_joint: target=0.6151, actual=0.6039, velocity=0.0649
Contacts detected: 0
No contacts
```

With different gravity, model or targets the numbers will change. Check that all seven joints track, velocity stays free of large high-frequency oscillations, no unexpected assembly contacts appear in the empty scene, and the viewer refreshes.

## 7. Milestone status and next steps at the time of this test

### Verified

- [x] Official G1 + Dex3-1 MJCF loaded in MuJoCo. The full model has 43 actuators and seven joints in each hand.
- [x] The single `sim_workspace/robots/g1/view_g1.py` entry point exposed the remote simulation state to a Mac browser.
- [x] A kinematic preview moved the seven right-hand joints by writing `qpos`.
- [x] The fixed-body test model retained only the seven right-hand joints and their actuators.
- [x] `data.ctrl` and `mujoco.mj_step` provided physical PD control for all seven joints.
- [x] Callback indentation and duplicate integration were fixed.
- [x] Logs isolated the Index 1 tracking issue. Tracking recovered after reducing `kd`.
- [x] Three persistent wrist–finger-root assembly contacts were identified and excluded in memory.
- [x] The empty scene reported zero contacts and smooth seven-joint tracking.

### Outstanding at this milestone

- [ ] Open, pregrasp, close and hold hand shapes with coordinated contact control.
- [ ] A table and a cylinder with appropriate mass, collision geometry and friction.
- [ ] Grasp stability and object retention with gravity restored.
- [ ] A fixed-base manipulation model retaining seven right-arm degrees of freedom, with an initial pose.
- [ ] FK, IK, end-effector targets, frame transforms and obstacle avoidance.
- [ ] Lift, transfer, place and release, with success and failure tests.

**Proposed milestone M2 — Dex3-1 contact-based grasping.** Start with a right-hand cylinder grasp. Use a collidable object, gravity, validated hand postures and a criterion for stable retention after contact. Then restore the right arm to implement IK and placement. The viewer entry point can serve both experiments.

## 8. Appendix — single-file reference for `view_g1.py`

This recovery reference reconstructs the last validated settings from the original development session. The appendix itself was not run on the server in that session. The server's tested file is authoritative. Keep a single maintained implementation at `sim_workspace/robots/g1/view_g1.py`.

```python
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np
import mujoco
import viser
from mjviser import Viewer

ROOT = Path(__file__).resolve().parents[1]
XML = ROOT / (
    "third_party/unitree_ros/robots/g1_description/"
    "g1_29dof_with_hand_rev_1_0.xml"
)

# 1) Load the official XML into memory; leave the upstream file unchanged.
tree = ET.parse(XML)
root = tree.getroot()
hand_names = {
    j.get("name")
    for j in root.iter("joint")
    if (j.get("name") or "").startswith("right_hand_")
}
assert len(hand_names) == 7, f"Expected 7 right-hand joints, got {len(hand_names)}"

# 2) Fixed-body, hand-only diagnostic model.
for parent in root.iter():
    for child in list(parent):
        if child.tag in ("joint", "freejoint"):
            if child.get("name") not in hand_names:
                parent.remove(child)

actuators = root.find("actuator")
if actuators is None:
    raise RuntimeError("No actuator section in XML")
for motor in list(actuators):
    if motor.get("joint") not in hand_names:
        actuators.remove(motor)

keyframes = root.find("keyframe")
if keyframes is not None:
    root.remove(keyframes)

# 3) Exclude three attachment overlaps exposed in this fixed-body model.
contact = root.find("contact")
if contact is None:
    contact = ET.SubElement(root, "contact")
for finger_body in (
    "right_hand_thumb_0_link",
    "right_hand_index_0_link",
    "right_hand_middle_0_link",
):
    ET.SubElement(
        contact,
        "exclude",
        body1="right_wrist_yaw_link",
        body2=finger_body,
    )

compiler = root.find("compiler")
if compiler is None:
    compiler = ET.SubElement(root, "compiler")
compiler.set("meshdir", str(XML.parent / "meshes"))

model = mujoco.MjModel.from_xml_string(
    ET.tostring(root, encoding="unicode")
)
model.opt.timestep = 0.001
model.opt.integrator = mujoco.mjtIntegrator.mjINT_IMPLICITFAST
model.opt.gravity[:] = 0  # ONLY for this diagnostic, NOT real grasping
model.opt.disableflags &= ~int(mujoco.mjtDisableBit.mjDSBL_CONTACT)

for j in range(model.njnt):
    if model.joint(j).name.startswith("right_hand_"):
        model.dof_damping[model.jnt_dofadr[j]] = 0.05

data = mujoco.MjData(model)
hand = []

for j in range(model.njnt):
    name = model.joint(j).name
    if name not in hand_names:
        continue

    aid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_ACTUATOR, name)
    if aid < 0:
        raise RuntimeError(f"Missing hand actuator: {name}")
    gear = float(model.actuator_gear[aid, 0])
    if not np.isclose(gear, 1.0):
        raise RuntimeError(f"Unexpected actuator gear for {name}: {gear}")
    if not model.jnt_limited[j]:
        raise RuntimeError(f"Missing joint limits: {name}")

    qadr = model.jnt_qposadr[j]
    vadr = model.jnt_dofadr[j]
    lo, hi = model.jnt_range[j]
    start = lo + 0.25 * (hi - lo)
    goal = start + 0.12 * (hi - lo)
    data.qpos[qadr] = start
    hand.append((name, j, aid, qadr, vadr, start, goal))

assert len(hand) == 7
mujoco.mj_forward(model, data)

next_log_time = 0.0


def step(model, data):
    global next_log_time

    # Smooth 8-second period: start -> goal -> start.
    phase = 0.5 - 0.5 * np.cos(2.0 * np.pi * data.time / 8.0)

    # Set all motor commands before doing a single physics step.
    for name, jid, aid, qadr, vadr, start, goal in hand:
        target = start + phase * (goal - start)
        q = data.qpos[qadr]
        dq = data.qvel[vadr]
        kp, kd = 0.3, 0.002
        torque = kp * (target - q) - kd * dq
        low, high = -0.15, 0.15
        if model.jnt_actfrclimited[jid]:
            joint_low, joint_high = model.jnt_actfrcrange[jid]
            low = max(low, float(joint_low))
            high = min(high, float(joint_high))
        if low > high:
            raise RuntimeError(f"Invalid actuator force interval for {name}")
        data.ctrl[aid] = np.clip(torque, low, high)

    mujoco.mj_step(model, data)

    if data.time >= next_log_time:
        print(f"\n{'=' * 55}")
        print(f"Time: {data.time:.2f}s")
        print("\n=== Dex3-1 Joint States ===")
        for name, jid, aid, qadr, vadr, start, goal in hand:
            target = start + phase * (goal - start)
            print(
                f"{name}: "
                f"target={target:.4f}, "
                f"actual={data.qpos[qadr]:.4f}, "
                f"velocity={data.qvel[vadr]:.4f}, "
                f"torque={data.ctrl[aid]:.4f}"
            )

        print("\n=== Contact Diagnostics ===")
        print(f"Contacts detected: {data.ncon}")
        pairs = {}
        for i in range(data.ncon):
            c = data.contact[i]
            g1, g2 = int(c.geom1), int(c.geom2)
            key = tuple(sorted((g1, g2)))
            if key not in pairs:
                pairs[key] = {
                    "count": 0,
                    "active": 0,
                    "min_dist": float("inf"),
                }
            pairs[key]["count"] += 1
            pairs[key]["active"] += int(c.efc_address >= 0)
            pairs[key]["min_dist"] = min(
                pairs[key]["min_dist"], float(c.dist)
            )

        if not pairs:
            print("No contacts")
        else:
            for (g1, g2), info in sorted(
                pairs.items(), key=lambda item: item[1]["min_dist"]
            ):
                geom1 = model.geom(g1).name or f"geom_{g1}"
                geom2 = model.geom(g2).name or f"geom_{g2}"
                b1, b2 = int(model.geom_bodyid[g1]), int(model.geom_bodyid[g2])
                body1 = model.body(b1).name or f"body_{b1}"
                body2 = model.body(b2).name or f"body_{b2}"
                print(f"Geom {g1} ({geom1}) <-> Geom {g2} ({geom2})")
                print(f"  Bodies: {body1} <-> {body2}")
                print(f"  Contact points: {info['count']}")
                print(f"  Active points: {info['active']}")
                print(f"  Deepest penetration: {info['min_dist']:.6f} m")

        print("=" * 55, flush=True)
        next_log_time += 0.5


print("Fixed-body Dex3-1 physics test ready")
print("Active joints:", model.njnt)
print("Active actuators:", model.nu)

server = viser.ViserServer(host="127.0.0.1", port=8765)
Viewer(model, data, server=server, step_fn=step).run()
```

## 9. References and maintenance

- G1 model versions and hand degrees of freedom. [Unitree G1 description](https://github.com/unitreerobotics/unitree_ros/tree/master/robots/g1_description)
- Body-pair collision exclusions. [MuJoCo XML reference](https://mujoco.readthedocs.io/en/stable/XMLreference.html#contact-exclude)
- Dynamics stepping, forward kinematics, contacts and actuators. [MuJoCo documentation](https://mujoco.readthedocs.io/)
- Browser visualization. [mjviser](https://github.com/mujocolab/mjviser)

1. Record new findings here. Keep stable code in the single viewer implementation.
2. Record the symptom, reproduction conditions, code anchor, evidence, outcome and any debug-only settings.
3. Distinguish unloaded zero-gravity tracking at startup from an object-grasp test.
4. Keep passwords, tokens and SSH private keys out of Markdown. Review private addresses and server details before public release.
5. When adding arm IK or object contact, revisit joint locking, body posture, gravity, exclusions and actuator parameters.
