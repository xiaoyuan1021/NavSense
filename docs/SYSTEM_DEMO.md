# 仿真巡检系统运行说明

当前目标是“一键启动 → 仿真巡视 → 首次记录 → 对比巡检 → 导航复核 → 界面结果与报告”。Gazebo 传感器、几何感知、已知地图定位、Nav2 和 QML 已接入，当前为集成原型，完整任务验收尚未通过。算法深度和训练扩展暂缓，优先使整套系统可运行、可检查。

## 已验证范围

| 检查 | 结果与边界 |
| --- | --- |
| Nav2 执行 | 单点导航、两点巡视 2/2，以及再次启动后的取消和真实停止确认通过 |
| 真实仿真深度链 | 点云、深度、相机参数、障碍物记录到 11 帧同时间戳数据；5 次采集时刻 map TF 校验通过 |
| ROS 观测源 | 30 秒采样得到 15 帧有效且定位合格的观测 |
| 首次完整链路试运行 | 参考路线和变化路线各到达 2/2，随后进入复核；420 秒墙钟超时后主动取消，整轮未通过验收 |
| 目标变化正确性 | 上述试运行的 `moved` 事件涉及背景对象，不能作为目标物体检测正确的证据 |
| 最新感知与协调器调整 | PCL 仿真配置、0.5 m 关联阈值、候选收尾观察仅有代码与单元测试证据，尚未完整 VM 复验 |
| 界面布局 | 7 种状态、3 个设置抽屉页，在 1040×720 和 1280×780 下加载无 QML 警告；预览使用示例数据 |
| 一键入口 | Ubuntu 曾通过旧版 10 项进程策略检查；最新完整入口生命周期尚未实机验收 |

最新 Windows 测试共 281 项：279 项通过、2 项 Linux 专用检查跳过。完整状态见 [IMPLEMENTATION_STATUS.md](IMPLEMENTATION_STATUS.md)。

## Ubuntu 环境与编译

运行环境为 VMware Ubuntu 22.04 桌面、ROS2 Humble、PCL、Qt/QML。基础安装和编译记录见 [VMWARE_RUN.md](VMWARE_RUN.md)，Qt 依赖见 [GUI.md](GUI.md)。仿真相关发行包为：

```bash
sudo apt install ros-humble-navigation2 ros-humble-nav2-bringup \
  ros-humble-turtlebot3-gazebo ros-humble-slam-toolbox \
  ros-humble-rmw-cyclonedds-cpp
```

在 Ubuntu 桌面终端编译项目：

```bash
cd ~/projects/navsense
source scripts/ros_environment.sh
CMAKE_BUILD_PARALLEL_LEVEL=2 colcon build --executor sequential
source install/setup.bash
```

当前启动已知地图、AMCL 和 Nav2，尚未运行 SLAM 建图。深度相机是 Gazebo 实际生成的传感器，当前障碍物来自 C++ 点云几何聚类，未使用语义识别或训练模型，也没有物理机器人验收记录。

启动脚本统一加载 `scripts/ros_environment.sh`，默认使用 Cyclone DDS，保留用户显式设置的 `RMW_IMPLEMENTATION`。手动运行检查或 ROS 命令也应先加载该文件。切换通信实现后，先执行 `ros2 daemon stop`，再启动新的 CLI。

## 启动与关闭

在完成编译的 Ubuntu 桌面中运行：

```bash
cd ~/projects/navsense
bash scripts/run_system.sh
```

该入口检查图形环境和工作空间，启动仿真及巡检窗口，并用工程锁防止同一工程重复启动。默认关闭 Gazebo 客户端和 RViz，以降低虚拟机负载。

如需分别启动，在两个终端中运行：

```bash
# 终端一：只启动仿真
bash scripts/run_simulation.sh
# 需要 Gazebo 客户端和 RViz 时，改用：
# bash scripts/run_simulation.sh headless:=False use_rviz:=True
```

```bash
# 终端二：默认打开巡检窗口；--system 保留兼容
bash scripts/run_gui.sh
# 原合成感知、评估、RViz 和变化回放工具：
# bash scripts/run_gui.sh --tools
```

一键入口下，正常关闭巡检窗口后会停止其启动的仿真；Ctrl+C 会先请求界面取消导航并等待终态。若界面异常或停止确认超时，监管进程先停止自己启动的整个仿真进程组，再收掉界面，并报告异常。该策略已有单元检查，最新完整入口仍待实机验收。分别启动时，关闭界面后还需在仿真终端按 Ctrl+C。

每次一键启动的日志位于 `output/system/<唯一目录>/`，包含 `supervisor.log`、`simulation.log`、`gui.log`、`result.json` 和 ROS 日志。退出异常或停止未确认时，应保留该目录，不能把强制收尾计为任务正常完成。

## 新界面操作

1. 等待地图、定位和传感器状态就绪。主流程依次为“准备路线 → 记录现场 → 对比巡检 → 查看结果”；“设置”内有“路线”“演示场景”“运行详情”三个页面。
2. 打开“设置 → 演示场景”，选择“初始现场”，点击“应用到仿真场景”，等待操作完成。这会修改 Gazebo 中的实际场景。
3. 使用“使用示例路线”，或在地图上选择位置并添加巡视点。示例路线为短距离检查路线，不代表已经覆盖全部目标或适用于任意地图。
4. 点击“开始首次记录”。机器人按路线移动并持续收集实际观测；等待界面确认首次记录可用。仅显示路线到达 2/2，并不等于参考记录已成功建立。
5. 在“设置 → 演示场景”选择“移动目标物体”等场景并应用，然后点击“开始对比巡检”。系统再次巡视，根据实际观测判断变化；需要时会继续导航复核。
6. 等待任务终态，在结果区检查变化、未解决目标和证据，再点击“导出”。失败、取消或未完成的报告仍须按其实际状态解读；出现任意 `moved` 事件不等于指定目标检测正确。

“停止本次任务”会取消当前执行；“等待停止确认”期间不能启动下一轮。关闭窗口也会请求取消，不能直接把窗口消失当作机器人已停止。

高级操作提供“仅巡视路线”“前往选中位置”等分项检查。“设为默认出生点位姿”仅适用于机器人确实位于本仿真默认出生点 `(-2.0, -0.5)` 时；机器人移动后不能用它随意重置定位。

导出报告保存在 `~/.local/share/navsense/reports/`，界面会显示导出结果。界面示例截图与 `output/` 本地布局预览只用于展示排版，不能作为任务完成或检测正确性的证据。

## 分项与完整链路检查

以下检查需要仿真已运行。先加载同一 ROS 环境和工作空间：

```bash
source scripts/ros_environment.sh
source install/setup.bash
```

只读检查，不下发导航目标：

```bash
python3 src/obstacle_perception/test/check_simulation_perception.py
python3 src/obstacle_perception/test/check_ros_observations.py --duration 30
python3 src/obstacle_perception/test/inspect_simulation.py
```

它们分别检查深度/点云/障碍物同步与采集时刻 TF、实际观测有效性、传感器和导航运行诊断。观测检查的 `--refresh-localization` 可选项会请求 AMCL 原地更新，不会设置机器人位姿。

下面的图形检查会移动机器人。运行前先关闭其他巡检窗口，避免多个界面同时下发任务：

```bash
QT_QUICK_BACKEND=software python3 src/obstacle_perception/test/check_patrol_gui.py \
  --screenshot /tmp/navsense-patrol.png

QT_QUICK_BACKEND=software python3 src/obstacle_perception/test/check_live_system_gui.py \
  --duration 420 --output /tmp/navsense-live-system.json \
  --screenshot /tmp/navsense-live-system.png
```

巡视检查实际执行路线和取消；完整链路检查还会改变仿真场景、建立参考并对比巡检。检查每 10 秒打印状态，完整链路检查还保存阶段截图。`--duration` 是正有限墙钟秒数，默认 420；到期会请求取消并继续等待真实停止确认，不是直接强杀进程。截图或报告写入失败不会把任务失败改成成功。

完整任务仍需补齐“不变、新增、移动、遮挡、消失”的目标级正确性和复核成功证据。下一次实际验证应从最新 PCL 配置和观测源开始，再重跑首次记录、对比巡检、复核、报告与关闭全过程。

## 地图组件与运行限制

地图组件移植自用户本地 `Bot_Project/ui/botcockpit/qml/NavMapView.qml`，原工程未修改。NavSense 版接收 ROS `/map`、`map → base_link` TF 和 `/plan`，目标由 Nav2 `NavigateToPose` 执行，支持地图原点旋转、等比例显示、路径、轨迹和点选。原工程的固定 A* 演示地图不能作为 SLAM 证据。

既有导航实测曾完成单点位移 0.783 m、两点到达和取消。此前 Fast DDS 运行曾丢失心跳、仿真明显慢于实时；改用 Cyclone DDS 后分项导航和取消通过，但尚不构成长期稳定性验收。录制正式视频前还需完成真实整轮验证并控制虚拟机负载。

参考：[Nav2 Humble 仿真启动源码](https://github.com/ros-navigation/navigation2/blob/humble/nav2_bringup/launch/tb3_simulation_launch.py)、[TurtleBot3 仿真文档](https://emanual.robotis.com/docs/en/platform/turtlebot3/simulation/)、[ROS Humble 通信实现切换说明](https://github.com/ros2/ros2_documentation/blob/humble/source/How-To-Guides/Working-with-multiple-RMW-implementations.rst)。
