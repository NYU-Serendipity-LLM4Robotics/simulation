# G1 environment setup and first browser visualization

[中文](environment_setup_and_visualization.md) · **English** · [All logs](logs/README.en.md)

This record documents the initial Unitree G1, MuJoCo and Python setup on the NYUAD server. A Mac browser displays the remote simulation through SSH port forwarding. At this milestone the official model loaded and the viewer worked. IK, a controllable gripper, planning and pick-and-place were planned work. See the engineering and experiment logs for subsequent runs.

## 1. Project objective

Starting from a supplied object pose, configure the G1 model, joint limits and end effector. Transform frames, select a grasp pose and solve IK. Plan an approach subject to joint limits and collisions. Execute approach, grasp, lift, transfer, place and release. Verify the outcome and test unreachable targets, collisions, missed grasps and drops. Deliver a runnable pipeline, G1-specific configuration and pick-and-place tests.

## 2. Server and environment

| Item | Recorded configuration |
| --- | --- |
| SSH user | `bj2410` |
| Server at setup | `10.228.8.244` on the authorized network/VPN |
| OS | Ubuntu 20.04.6 LTS |
| GPU | 4 × NVIDIA RTX A6000, about 48 GB each |
| Driver | `550.163.01`, CUDA 12.4 as reported by `nvidia-smi` |
| Conda | `/home/bj2410/miniconda3` |
| Environment | `simulator`, Python 3.10 |
| Project | `/home/bj2410/projects/humanoid_manipulation` |

The environment and project are separate:

```text
/home/bj2410/
├── miniconda3/
│   └── envs/
│       └── simulator/        # project Python environment
└── projects/
    ├── humanoid_manipulation/  # current project
    └── <future_project>/      # sibling projects
```

At the initial check, the 3.6 TB root disk had about 133 GB free (97% used), and the 3.5 TB shared `/data` disk had about 39 GB free (99% used). These were server-wide measurements. Recheck with `df -h` before large downloads and coordinate use of shared storage.

## 3. Initial directory layout

```text
humanoid_manipulation/
├── README.md
├── sim_workspace/robots/g1/
│   └── view_g1.py               # project web viewer entry point
└── third_party/
    └── unitree_mujoco/           # official Unitree repository (sparse checkout)
        └── unitree_robots/
            └── g1/
                ├── scene.xml
                └── ...
```

`sim_workspace/robots/g1/` holds project control, simulation and planning code. Keep upstream models in `third_party/`. Create `models/` when a custom MJCF is needed and preserve its relative mesh/include paths.

## 4. Logging in

In a local Mac terminal:

```bash
ssh bj2410@10.228.8.244
```

Then on the server:

```bash
conda activate simulator
cd ~/projects/humanoid_manipulation
python --version
```

Expect Python 3.10. Verify with:

```bash
python -m pip show mujoco mjviser viser
```

The browser viewer does not require X11 forwarding. If Conda is unavailable, check `source ~/.bashrc` and `conda env list`.

## 5. Official G1 model

The scene came from the [Unitree MuJoCo repository](https://github.com/unitreerobotics/unitree_mujoco).

```text
third_party/unitree_mujoco/unitree_robots/g1/scene.xml
```

The first `git clone --sparse` attempt failed. Cloning without a checkout and then configuring sparse checkout worked. Reuse an existing clone.

Verify the files:

```bash
cd ~/projects/humanoid_manipulation
ls -lah third_party/unitree_mujoco/unitree_robots/g1
```

Test MuJoCo loading:

```bash
python - <<'PY'
from pathlib import Path
import mujoco

path = Path('third_party/unitree_mujoco/unitree_robots/g1/scene.xml')
model = mujoco.MjModel.from_xml_path(str(path))
data = mujoco.MjData(model)
mujoco.mj_forward(model, data)
print('G1 loaded:', model.nbody, 'bodies,', model.njnt, 'joints,', model.nu, 'actuators')
PY
```

Before contact grasping, check that the selected G1 includes suitable hand joints, actuators and collision geometry.

## 6. Remote browser visualization with mjviser

### 6.1 Choosing a viewer

XQuartz and `ssh -Y` set `DISPLAY=localhost:10.0`, but the native viewer failed with:

```text
libGL error: No matching fbConfigs or visuals found
libGL error: failed to load driver: swrast
GLX: Failed to create context
ERROR: could not create window
```

Remote X11/GLX could not create the required OpenGL context. The model loaded successfully. With mjviser, the server runs MuJoCo and the Mac browser shows the 3D view. This setup used Python 3.10 with `mjviser==0.0.14`. Inspect or reinstall with:

```bash
conda activate simulator
python -m pip install 'mjviser==0.0.14' 'mujoco>=3.6,<4'
```

### 6.2 Viewer script

`sim_workspace/robots/g1/view_g1.py` was the entry point. The initial minimal viewer follows. Preserve any controller added to the project since then.

```python
from pathlib import Path

import mujoco
import viser
from mjviser import Viewer

ROOT = Path(__file__).resolve().parents[1]
MODEL_PATH = (
    ROOT / 'third_party' / 'unitree_mujoco'
    / 'unitree_robots' / 'g1' / 'scene.xml'
)

model = mujoco.MjModel.from_xml_path(str(MODEL_PATH))
data = mujoco.MjData(model)

if model.nkey > 0:
    mujoco.mj_resetDataKeyframe(model, data, 0)
mujoco.mj_forward(model, data)

print(f'G1 loaded: {model.njnt} joints, {model.nu} actuators')

# Listen on server loopback; use the SSH port forward for access.
server = viser.ViserServer(host='127.0.0.1', port=8765)
Viewer(model, data, server=server).run()
```

A model without standing control can fall during playback. Use pause, reset or an available keyframe to inspect it.

### 6.3 Starting the viewer with two terminals

Terminal A on the server:

```bash
ssh bj2410@10.228.8.244
conda activate simulator
cd ~/projects/humanoid_manipulation
python sim_workspace/robots/g1/view_g1.py
```

Keep it running. It listens on the server's loopback port 8765. Terminal B on the Mac:

```bash
ssh -N -L 127.0.0.1:8765:127.0.0.1:8765 bj2410@10.228.8.244
```

Leave the SSH command running after authentication. Open [localhost:8765](http://localhost:8765) in the Mac browser.

```text
NYUAD server                                     Mac
MuJoCo + G1 + Python
    |
    | 127.0.0.1:8765  <-- encrypted SSH forwarding -->  localhost:8765
    |                                              |
    +------------------------------------------- browser 3D viewer
```

Each host has its own loopback address. SSH connects the two endpoints. Public binding requires administrator approval and access controls.

### 6.4 Viewer controls

Orbit or zoom to inspect bodies and joints. Pause, step, reset or select a model keyframe. Available joint sliders, actuator sliders and contact overlays depend on the model and viewer version. Later control code can run in the same process. This first milestone validated visualization.

### 6.5 Applying code changes

1. In VS Code Remote SSH, open `/home/bj2410/projects/humanoid_manipulation`.
2. Edit and save the relevant file under `sim_workspace/robots/g1/`.
3. In terminal A, stop the process with Ctrl+C and run `python sim_workspace/robots/g1/view_g1.py` again.
4. Keep terminal B connected and refresh [localhost:8765](http://localhost:8765). Changes to the model or Python controller generally require a process restart.

### 6.6 Keeping the server process alive with tmux

On the server:

```bash
tmux new -s g1viewer
conda activate simulator
cd ~/projects/humanoid_manipulation
python sim_workspace/robots/g1/view_g1.py
```

Detach with Ctrl+B followed by D. After reconnecting:

```bash
tmux attach -t g1viewer
```

Reestablish the Mac SSH tunnel if it disconnected. Check that tmux is installed if the command is unavailable.

### 6.7 Troubleshooting

| Symptom | Action |
| --- | --- |
| Browser cannot reach port 8765 | Verify the server viewer and the Mac's `ssh -N -L ...` tunnel. |
| `Address already in use` | Check with `ss -ltnp \| grep 8765` before starting another viewer. |
| Mac port is occupied | Use e.g. 18765 on the left of `ssh -L`, retain server port 8765 and browse to local port 18765. |
| `ModuleNotFoundError` | Activate `simulator` and check `python -m pip show mujoco mjviser viser`. |
| Missing scene or mesh | Check `third_party/unitree_mujoco/unitree_robots/g1/` and start from the project root. |
| G1 falls | Pause or load a valid keyframe. Standing requires a stabilizing controller. |
| XQuartz/GLX error | Use the web viewer described above. |
| Refresh still shows old code | Restart the Python process on the server. |

## 7. GPU and compute resources

MJCF loading, ordinary rigid-body simulation and the browser viewer did not require reserving an A6000. Follow lab reservations for GPU training, CUDA computation or GPU rendering. Inspect GPUs with:

```bash
nvidia-smi
```

After confirming a reservation, a CUDA program may select a device:

```bash
export CUDA_VISIBLE_DEVICES=2
python train.py
```

GPU 2 is an example. A previous idle reading does not establish availability. End your process and update the reservation when finished.

## 8. Development checklist at setup time

- [x] Install personal Miniconda3 and create a Python 3.10 `simulator` environment.
- [x] Create a separate project directory.
- [x] Obtain the official G1 MJCF with sparse checkout.
- [x] Load the G1 scene in MuJoCo.
- [x] Configure the web viewer and SSH tunnel after the GLX failure.
- [ ] Verify joint names, limits, frames and actuator types.
- [ ] Select a gripper or hand with actuation and contact.
- [ ] Add a table, graspable object and placement area.
- [ ] Implement right-arm frame transforms, FK and IK.
- [ ] Add collision detection, pregrasp selection and collision-free planning.
- [ ] Implement grasp, lift, place and release with actuator control.
- [ ] Test success, unreachable poses, collisions, missed grasps and drops.
- [ ] Produce reproducible results, logs and videos.

The proposed first milestone was reaching a named 3D target with right-hand IK in the web viewer, followed by the movable hand and grasp workflow.

## 9. References

- [Unitree MuJoCo](https://github.com/unitreerobotics/unitree_mujoco)
- [MuJoCo documentation](https://mujoco.readthedocs.io/)
- [mjviser viewer](https://github.com/mujocolab/mjviser)
- [mjviser 0.0.14 for Python 3.10](https://pypi.org/project/mjviser/0.0.14/)

Keep passwords, tokens and SSH private keys out of the README. Keep the unauthenticated viewer on the SSH tunnel.
