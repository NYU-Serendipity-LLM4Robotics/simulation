# Serendipity LLM for Robotics

[中文](README.md) · **English**

In a MuJoCo lab, Go2 searches for a named object with RGB-D, builds a LiDAR map and hands the object location and a route to G1. Starting from its own pose, G1 walks to the table, grasps with arm IK and finger contact, and places the object in the requested tray.

## Start here

- **Watch a task.** The [tabletop experiment report](docs/experiments/2026-12-01-scout-map.en.md) includes a complete example, route maps and videos of all 18 successful and failed attempts.
- **Run a task or edit a scene.** The [simulation workspace guide](sim_workspace/README.md) covers standalone Go2 and G1 runs, team tasks and external benchmarks. The [browser scene editor section (Chinese)](sim_workspace/README.md#浏览器场景编辑器) covers dragging robots and importing objects.
- **Find a result or diagnose a failure.** The [project log index](docs/logs/README.en.md) collects experiment results, controller development and historical baselines. The [troubleshooting manual](docs/TROUBLESHOOTING.md) and [handoff specification](docs/HANDOFF.md) are available in Chinese.

## Open a replay on the lab server

In a VS Code Remote SSH terminal, launch the recorded blue-block-to-yellow-tray episode:

```bash
cd /home/bj2410/projects/humanoid_manipulation/sim_workspace
conda activate simulator
OPENBLAS_NUM_THREADS=1 MUJOCO_GL=egl python workspace.py replay \
  runs/flat-tabletop-adaptive-evaluation/episode_007 --port 8792
```

Forward port `8792` in VS Code's **Ports** panel and click its browser icon. If a replay server is already running, open its forwarded port directly. To run a new episode, use the [`lab-trial` example](sim_workspace/README.md#flat-tabletop-lab-trials).
