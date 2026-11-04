# 完整系统优先

2026-11-04 用户明确：当前优先完成可运行的整套系统，算法深度随后再补。

近期交付目标是“一键启动 → 仿真巡视 → 建立参考 → 第二轮观测变化 → 导航复核 → 界面结果与报告”。现有变化算法直接复用，暂不扩展训练或新增算法对比。

## 当前集成顺序

1. Gazebo 中运行机器人，验证实际传感器、TF、定位和 Nav2 到点运动。
2. 接入巡视路线与现有任务状态机；复核与巡视共用导航执行权，取消要等待实际停止。
3. 把仿真观测按采集时间变换到 map，接入参考记录、变化判断及可见性证据。
4. QML 提供完整系统启动、开始任务、取消、场景变化和报告入口，录制完整运行过程。

回放窗口可辅助解释结果，但不作为整套系统完成的验收证据。

## 仿真基础环境

Ubuntu 22.04 / ROS2 Humble，使用发行包中的 TurtleBot3/Gazebo 和 Nav2：

```bash
sudo apt install ros-humble-navigation2 ros-humble-nav2-bringup \
  ros-humble-turtlebot3-gazebo ros-humble-slam-toolbox
bash scripts/run_simulation.sh
```

默认关闭 Gazebo 客户端和 RViz，减少 2 核/4 GB 虚拟机负担；桌面可传 `headless:=False use_rviz:=True`（此 Humble 启动文件要求 Python 大小写布尔值）。
该入口只启动仿真、已知地图定位及导航基础；尚不代表巡视/变化/复核全系统已接通。

## 界面复用进度

已从用户本地 `Bot_Project/ui/botcockpit/qml/NavMapView.qml` 移植地图组件，保留路径、轨迹、机器人箭头、目标十字及点击选点，原工程未修改。
原地图是 fake_robot 的固定 A* 走廊，不是 SLAM 输出；移植版改为接收 ROS OccupancyGrid，支持地图原点旋转和等比例显示。

在 NavSense 控制台点击“机器人导航驾驶舱”，地图来自 `/map`，位姿来自 `map → base_link` TF，规划路径来自 `/plan`，目标由 NavigateToPose action 执行。
“定位到默认出生点”仅适用于本启动脚本的默认机器人位置 (-2.0, -0.5)，不是通用重定位按钮。

当前实测：地图 384×384 和机器人位姿可显示，Nav2 依赖已安装。首次到点检查失败：Nav2 多次漏收 4000 ms 心跳而关闭相关节点，之后 bt_navigator 为 inactive；不能视为完整导航已验收。下一步降低仿真/导航负载并恢复生命周期，再完成到点验证、巡视和变化任务。
界面静态地图改为仅地图消息到达时更新，避免随每次位姿更新重绘。主界面全部 QML 组件加载及原回放检查通过。

参考：[Nav2 Humble 仿真启动源码](https://github.com/ros-navigation/navigation2/blob/humble/nav2_bringup/launch/tb3_simulation_launch.py)、[TurtleBot3 仿真文档](https://emanual.robotis.com/docs/en/platform/turtlebot3/simulation/)。
