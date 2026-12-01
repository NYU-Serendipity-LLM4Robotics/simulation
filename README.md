# Serendipity LLM for Robotics

**中文** · [English](README.en.md)

Go2 在 MuJoCo 实验室里用 RGB-D 寻找物体，用 LiDAR 建图，并把物体坐标和路线交给 G1。G1 从自己的起点走到桌边，用手臂 IK 和手指接触把物体放进指定托盘。

## 第一次来这里

- **先看一次任务**　[普通桌面实验回放](docs/experiments/2026-12-01-scout-map.md)提供一段完整示例、两台机器人的路线图，以及 18 轮成功和失败的视频。
- **自己跑或改场景**　从[仿真工作区指南](sim_workspace/README.md)进入，可以单跑 Go2、测试 G1、跑双机任务、调用 benchmark，或打开[浏览器场景编辑器](sim_workspace/README.md#浏览器场景编辑器)拖动机器人和导入物体。
- **查实验或排故**　[项目日志目录](docs/logs/README.md)收录每轮结果、控制器开发记录和历史基线。运行报错时查[排错手册](docs/TROUBLESHOOTING.md)，开发两台机器人的接口时查[交接协议](docs/HANDOFF.md)。

## 在实验室服务器打开回放

在 VS Code Remote SSH 的远程终端运行以下命令，打开一次蓝方块放黄托盘的已保存回合：

```bash
cd /home/bj2410/projects/humanoid_manipulation/sim_workspace
conda activate simulator
OPENBLAS_NUM_THREADS=1 MUJOCO_GL=egl python workspace.py replay \
  runs/flat-tabletop-adaptive-evaluation/episode_007 --port 8792
```

在 VS Code 的 **Ports** 面板转发 `8792`，点击该行的浏览器图标。已有回放服务时直接打开转发端口。自己的新一轮任务从 [`lab-trial` 启动示例](sim_workspace/README.md#flat-tabletop-lab-trials)开始。
