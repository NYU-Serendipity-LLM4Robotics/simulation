# Serendipity LLM for Robotics

## Go2 搜索、G1 抓放：18 轮实验回放

[逐轮视频与失败阶段](docs/experiments/2026-12-01-scout-map.md) · [示例 MP4：红苹果放黄托盘](https://github.com/NYU-Serendipity-LLM4Robotics/simulation/releases/download/scout-map-20261201/seed-1_red-apple_yellow-tray.mp4) · [下载全部视频与离线播放器](https://github.com/NYU-Serendipity-LLM4Robotics/simulation/releases/download/scout-map-20261201/Go2-G1-scout-map-20261201.zip)

三个种子各跑六种物体与托盘组合，14/18 完成放置。每段回放都能同时看到房间全景、Go2 和 G1 的机载相机。

<details><summary>查看 Go2 的搜索轨迹与 G1 的进场路线</summary>

![同一回合的两个阶段，上图为 Go2 寻找苹果，下图为 G1 的规划和实际路线](docs/media/scout-map-20261201/seed-1-go2-g1-explained.png)

</details>

## 普通桌面回放（VS Code Remote SSH）

项目的开发目录是服务器上的 /home/bj2410/projects/humanoid_manipulation，后续代码和仿真实验直接在这个 VS Code Remote SSH 工作区完成。

在 VS Code 的远程终端运行以下命令。若回放已在运行，直接打开浏览器链接。

```bash
cd /home/bj2410/projects/humanoid_manipulation/sim_workspace
conda activate simulator
OPENBLAS_NUM_THREADS=1 MUJOCO_GL=egl python workspace.py replay   runs/flat-tabletop-adaptive-evaluation/episode_007 --port 8792
```

在 VS Code 的 Ports 面板把 8792 转发到本机，打开 [蓝方块放入黄托盘的回放](http://127.0.0.1:8792/)。这是已有的成功运行记录。重新运行普通桌面任务请使用仿真工作区文档中的 lab-trial，策略权重已放在 sim_workspace/.envs/g1-velocity.onnx。


NYU Abu Dhabi 服务器上的 Go2 与 G1 仿真项目。打开本目录作为 VS Code Remote SSH 工作区。

| 你要做什么 | 从这里开始 |
| --- | --- |
| 跑仿真、回放或启动 benchmark | [仿真工作区](sim_workspace/README.md) |
| 查看 Go2 到 G1 的交接字段和失败状态 | [交接协议](docs/HANDOFF.md) |
| 定位一次失败，找到对应源码并复测 | [排错手册](docs/TROUBLESHOOTING.md) |
| 查阅或补记改动、证据和未解决问题 | [工程笔记](docs/ENGINEERING_LOG.md) |
| 核对原 G1 环境、Dex3-1 控制实验 | [原环境说明](docs/environment_setup_and_visualization.md) · [Dex3-1 开发日志](docs/dex3-1_control_development_log.md) |

- `sim_workspace/robots/go2/` 包含 Go2 模型入口、四腿 IK、RGB-D 相机和搜索定位。
- `sim_workspace/robots/g1/` 包含 G1 模型入口、双腿和手臂 IK、预抓取、模型检查和 Dex3-1 独立查看器。
- `sim_workspace/` 提供共享场景、交接流程、通用 IK、benchmark 入口及 `runs/` 运行产物。
- `third_party/` 存放 Unitree 上游模型。项目级参数和集成逻辑在 `sim_workspace/`。

## 浏览器场景编辑器

使用 [场景编辑器指南](sim_workspace/README.md#浏览器场景编辑器) 在服务器上拖放机器人、添加物体和导入资产。
