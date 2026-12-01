# MuJoCo 传感器交接初测

**中文** · [English](baseline-results.md) · [日志目录](logs/README.md)

这批实验在 NYUAD 服务器上运行，使用 MuJoCo 3.17.0、Python 3.10.22 和 EGL。三个随机种子各测试了红苹果放绿托盘、蓝方块放黄托盘两种指令。六轮都利用仿真器提供的分割掩码从 RGB-D 定位，并向操作模块发出交接。估计的表面点到仿真物体中心的平均距离是 3.73 cm，最大距离是 4.24 cm。

从归档的 RGB-D 文件重新计算了六个位置，核对了记录的初始状态和回放数组维度，并在浏览器回放中看到了两台机器人。原始报告和记录位于服务器的 `sim_workspace/runs/archive/suite-smoke`。抓取和放置在这次初测时尚待验证。
