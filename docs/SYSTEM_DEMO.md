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
  ros-humble-turtlebot3-gazebo ros-humble-slam-toolbox \
  ros-humble-rmw-cyclonedds-cpp
bash scripts/run_simulation.sh
```

默认关闭 Gazebo 客户端和 RViz，减少 2 核/4 GB 虚拟机负担；桌面可传 `headless:=False use_rviz:=True`（此 Humble 启动文件要求 Python 大小写布尔值）。
该入口启动仿真、已知地图 AMCL 定位及导航基础；当前尚未运行 SLAM 建图。巡视可以在 QML 中操作，变化/复核全系统仍在接线。

两个启动脚本统一使用 `scripts/ros_environment.sh`，默认选择 Cyclone DDS；已显式设置的 `RMW_IMPLEMENTATION` 会保留。手动运行诊断或 ROS 命令前也应加载这个文件，避免 CLI 与仿真环境不一致。切换通信实现后按 ROS 官方说明先执行一次 `ros2 daemon stop`，再启动新的 CLI。

## 从 Ubuntu 桌面运行

终端一启动仿真，终端二启动控制台：

```bash
cd ~/projects/navsense
bash scripts/run_simulation.sh
```

```bash
cd ~/projects/navsense
bash scripts/run_gui.sh
```

1. 打开“机器人导航驾驶舱”，等待地图、定位和导航就绪。
2. 点击地图，选择“前往目标”执行单点导航；或者依次“添加选中点”，再“开始巡视”。
3. 顺序巡视每个点停留 1 秒仿真时间，界面显示已到达数量。默认安全检查路线为 (-1.0, -0.5) → (-2.0, -0.5)。
4. “取消当前执行”会等待真实导航终态；等待期间禁止启动下一任务。关闭主窗口也会先取消导航。
5. 主界面“停止任务”同时停止合成感知并取消导航。退出控制台后，在终端一用 Ctrl+C 停止仿真。

“定位到默认出生点”仅在本启动脚本的初始位置使用，机器人移动后不要用它重置位姿。

## 界面复用进度

已从用户本地 `Bot_Project/ui/botcockpit/qml/NavMapView.qml` 移植地图组件，保留路径、轨迹、机器人箭头、目标十字及点击选点，原工程未修改。
原地图是 fake_robot 的固定 A* 走廊，不是 SLAM 输出；移植版改为接收 ROS OccupancyGrid，支持地图原点旋转和等比例显示。
默认聚焦已知区域，右上可切换全图；同色栅格合并绘制，地图只在内容、尺寸或显示范围变化时重绘。

在 NavSense 控制台点击“机器人导航驾驶舱”，地图来自 `/map`，位姿来自 `map → base_link` TF，规划路径来自 `/plan`，目标由 NavigateToPose action 执行。
“定位到默认出生点”仅适用于本启动脚本的默认机器人位置 (-2.0, -0.5)，不是通用重定位按钮。

2026-11-04 实测：单点导航成功，实际位移 0.783 m；随后 QML 两点巡视到达 2/2、状态 completed，再启动新路线并取消，收到 cancelled 且停止确认。测试退出 0。此次 Cyclone DDS 运行期间未出现 CRITICAL FAILURE 心跳日志，但不等于长期稳定性已经验收。

此前 Fast DDS 运行中曾丢失 4 秒及 15 秒心跳，巡视超时；直接采样测得仿真时间仅约墙钟的 5%。更换通信实现后到点与取消检查通过。2 核/4 GB 虚拟机仍明显慢于实时，录屏前还需控制负载和完成整条观测链路。

`prepare_simulation.py` 从安装的 Humble 配置生成低负载参数：5 Hz 控制、减少轨迹采样、关闭体素调试发布，并将行为树服务响应等待设为 2 秒。`system_simulation.launch.py` 给生命周期管理器设置有限的 15 秒心跳容限，保持失联保护；界面仅在 Nav2 active 且位姿有效时允许启动。

## 集成检查

在仿真已启动且桌面图形会话可用的同一环境运行：

```bash
source scripts/ros_environment.sh
source install/setup.bash
QT_QUICK_BACKEND=software python3 src/obstacle_perception/test/check_patrol_gui.py \
  --screenshot /tmp/navsense-patrol.png
python3 src/obstacle_perception/test/inspect_simulation.py
```

第一条实际执行路线与取消，会移动仿真机器人；第二条只采样 10 秒，输出传感器、TF、心跳及生命周期诊断，不下发运动。GUI 检查每 10 秒打印进度，超时、关闭或信号中止后继续等待实际取消确认，不伪造停止结果。

下一步是接真实仿真点云/深度及其采集时刻 TF，再连接参考记录、变化判断与导航复核。当前传感器相机话题尚未验证，不能把巡视成功描述为整个变化检测系统已完成。

参考：[Nav2 Humble 仿真启动源码](https://github.com/ros-navigation/navigation2/blob/humble/nav2_bringup/launch/tb3_simulation_launch.py)、[TurtleBot3 仿真文档](https://emanual.robotis.com/docs/en/platform/turtlebot3/simulation/)、[ROS Humble 通信实现切换说明](https://github.com/ros2/ros2_documentation/blob/humble/source/How-To-Guides/Working-with-multiple-RMW-implementations.rst)。
