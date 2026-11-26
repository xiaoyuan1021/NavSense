# NavSense · 机器人建图与巡检

NavSense 默认打开机器人建图工作台。在 VMware Ubuntu 桌面上，可以手动驾驶 Gazebo 中的 TurtleBot3，用激光雷达生成房间地图，并把地图保存到本地。已知地图下的 Nav2 巡检另有入口，可用于首次记录、对比巡检和疑点复核。

## 快速开始

在 Ubuntu 桌面终端进入项目。首次运行或更新代码后，先编译工作区。仿真依赖见[系统运行说明](docs/SYSTEM_DEMO.md)，视频节点的 GStreamer 依赖见[深度视频说明](docs/DEPTH_VIDEO.md)。

```bash
cd ~/projects/navsense
source scripts/ros_environment.sh
CMAKE_BUILD_PARALLEL_LEVEL=2 colcon build --executor sequential
bash scripts/run_system.sh
```

1. 点击 **开始建图**，工作台将启动 Gazebo 和 SLAM。等地图出现、方向按钮亮起。
2. 按住方向按钮移动或转向，松开即停车。观察地图轮廓随扫描更新。
3. 点击 **保存地图**，界面会显示 `map.yaml` 的路径。同一目录中的 `map.pgm` 保存栅格图像。需要保留地图时，先保存再点 **结束建图**。
4. 点击 **展开日志** 查看近期事件。持久日志默认写在 `~/.local/state/navsense/logs/`，地图写在 `~/.local/share/navsense/maps/`。

遇到问题时选 **展开日志 → 复制诊断摘要**，可获取这次运行的编号、出错阶段和日志位置。下图是 Ubuntu 虚拟机中手动探索并保存地图后的实际窗口。

![虚拟机中实际建图、驾驶与保存后的机器人工作台](docs/images/mapping-workbench.png)

以后直接运行 `bash scripts/run_system.sh` 或 `bash scripts/run_gui.sh` 即可打开工作台。要从头运行已知地图巡检，使用 `bash scripts/run_system.sh --inspection`。已有巡检仿真运行时，只需 `bash scripts/run_gui.sh --inspection`。合成感知和回放工具使用 `bash scripts/run_gui.sh --tools`。详细操作见 [GUI 说明](docs/GUI.md)。

> C++17 · ROS2 Humble · PCL · tf2 · CMake/colcon ｜ 2027 届校招项目

---

## 它做什么

```
点云 → tf2 变换 → 体素降采样 + ROI 裁剪 → RANSAC 地面分割
     → KD-Tree 欧氏聚类 → 障碍物特征 → 发布 ObstacleArray + rviz 标记
```

**地面分割和聚类是自己实现的**（RANSAC 平面拟合、KD-Tree + BFS 聚类），同时接了 PCL 的实现做对比基准。

## 亮点

- **纯算法与 ROS 解耦**：`PerceptionPipeline` 不依赖 ROS，可离线单元测试
- **手写 vs PCL 双实现**：同一个模块两套实现，附带精度与耗时对比数据
- **分阶段性能统计**：每帧输出 tf / filter / ground / cluster / feature 各阶段耗时
- **无需硬件**：合成点云发布器按场景 JSON 生成可复现的测试数据，真值已知 → 可定量评估
- **参数外置**：阈值走 ROS2 参数；启动时检查范围与组合关系，运行中明确拒绝修改，调整后需重启节点

核心算法可通过 [独立 CMake 构建与回归测试](docs/CORE_VALIDATION.md) 在无 ROS 的 PCL 环境验证，另有输出逐帧 CSV/JSON 的[固定输入基线工具](docs/CORE_BENCHMARK.md)。[深度调试视频](docs/DEPTH_VIDEO.md)已实现 ROS 图像订阅、容量 1 缓存、独立工作线程、GStreamer JPEG 编码与 HTTP MJPEG 页面；合成 ROS/HTTP 集成检查已通过，真实 Gazebo 视频与浏览器显示仍在验证。

2026-11-19 在既有 VMware Ubuntu 22.04.5 实测：

- 独立感知核心构建成功，CTest **7/7** 入口通过（6 个 C++ 套件共 33 项 GTest，另 1 个 Python CLI 套件含 4 项检查）；独立深度核心 **18/18** 通过。
- 默认 ROS 两包 colcon 构建成功，感知包 CTest **33/33**；[真实节点参数检查](docs/NODE_PARAMETER_CHECKS.md) **18/18** 通过，含只读验证和 SIGINT 正常退出。
- Windows Python 全量回归 **324 项：317 项通过、7 项 Linux 专用检查跳过**，无失败。

2026-11-25 复测：ROS CTest **34/34**、含 JPEG 编码器的深度模块 **28/28**；Windows **327 项：317 项通过、10 项 Linux 专用检查跳过**。Gazebo 采到 **11 组同步深度/点云/相机参数/障碍物数据、5 次 map TF**，但 Nav2 退出仍有内部强制终止，完整生命周期尚未通过。

同日视频接入后，独立视频模块全新构建并通过 **48/48** 项（18 核心 + 10 编码器 + 10 工作线程 + 10 HTTP）；ROS 视频节点全新构建与安装成功。[合成 ROS/HTTP 报告](docs/evidence/2026-11-25-video/video-node-final-20261125/report.json)的 7 项检查全部通过，包含断流、时间回退、非法编码、HTTP 重连及实际 JPEG 解码，视频节点收到单次 SIGINT 后退出码为 0。这不代表 Gazebo/Nav2 整体正常退出或浏览器实测已通过。

上述口径存在覆盖重叠，不相加。远端 CI 未执行，完整导航/巡检任务仍待验收；原始证据见 [11 月 19 日记录](docs/VALIDATION_2026_11_19.md)、[11 月 25 日记录](docs/VALIDATION_2026_11_25.md)和[实现状态](docs/IMPLEMENTATION_STATUS.md)。

## Obs3D 扩展进度

建图工作台使用激光 SLAM。独立的巡检模式使用已知地图定位，已将 Gazebo 深度、点云、几何障碍物、采集时刻 TF、AMCL、Nav2 动作和巡检协调器接到同一界面。巡检的物体观测来自几何聚类，语义识别与模型训练待接入。

巡检模式的既有验证记录如下。

- Nav2 单点导航、两点巡视到达 2/2，以及再次启动后的取消和真实停止确认均已通过。
- 真实仿真深度链检查记录到 11 帧同时间戳数据，5 次 `map` TF 校验通过；ROS 观测源在 30 秒采样中输出 15 帧有效且定位合格的观测。
- 一次真实系统试运行中，参考路线和变化路线各到达 2/2，随后进入复核；在 420 秒墙钟期限到达后主动取消，完整任务未通过验收。该次 `moved` 事件涉及背景对象，不能计作目标物体移动的正确检测。
- 最新 PCL 仿真配置、0.5 m 关联阈值和候选收尾观察已完成代码与单元测试，尚未完成整条链路的 VM 复验。
- 该巡检版本当时在 Windows 共运行 281 项测试，279 项通过，2 项 Linux 专用检查跳过；本轮回归结果见上文。

巡检窗口按“准备路线 → 记录现场 → 对比巡检 → 查看结果”组织操作。7 种界面状态、3 个设置抽屉页，以及 1040×720、1280×780 两种窗口尺寸加载检查无 QML 警告。

![NavSense 巡检界面布局预览，使用示例数据](docs/images/inspection-layout-preview.png)

界面布局预览，使用示例数据，非端到端验收截图。

原合成感知、RViz、评估及“变化回放”保留在 `--tools` 工具面板。回放可展示遮挡、深度失效、确认消失、移动与新增，并导出带证据的报告；数据为合成观测。录屏说明见 [GUI 文档](docs/GUI.md#录屏建议)。

新增[离线变化判断示例](docs/OFFLINE_CHANGES.md)：仅需 Python 标准库，支持保守关联、
新增/移动/消失确认、遮挡保留不确定、定位失败门控及事件证据输出。
另有[深度可见性回放](docs/DEPTH_VISIBILITY.md)，通过相机投影与深度比较自动生成可见性证据。
使用[事件级评估](docs/EVENT_EVALUATION.md)核对独立标注；完整交付范围和缺口见[实现状态](docs/IMPLEMENTATION_STATUS.md)。
可运行[基线消融对比](docs/BASELINE_COMPARISON.md)，比较单帧、多帧及可见性规则在同一组场景中的结果。
已增加[复核任务控制器](docs/REVIEW_TASK.md)，支持观察点过滤、超时、取消确认和失败上限；已接入真实 Nav2 驱动，真实观测到复核完成的完整验收仍待补齐。
另有[总体任务调度](docs/MISSION_CONTROLLER.md)，串联参考建立、巡视观测和复核，并处理断流、过期帧及未解决目标。
通过[有界感知缓冲与执行接口](docs/MISSION_RUNTIME.md)串行处理任务及异步导航回调，巡视和复核共用导航执行权，并等待真实终态后交接。
新增[RGB-D 三维观测转换](docs/RGBD_OBSERVATIONS.md)：从对齐深度与二维检测框估计参考系表面位置，保留检测分数、模型版本和深度诊断。

[异步 RGB-D 同步](docs/RGBD_SYNCHRONIZATION.md)：对检测、深度、位姿进行有界时间配对，拒绝跨会话/相机/标定混用，记录过期与丢弃数量。
支持[跨轮次参考记录](docs/REFERENCE_STORE.md)，保存已确认物体并在明确地图身份与重定位状态后开启新巡视会话。

离线复现（Python + NumPy，无需 ROS）：

```bash
python src/obstacle_perception/tools/export_synthetic_replay.py --scene src/obstacle_perception/data/scenes/scene_basic.json --output output/basic_replay.npz --frames 30 --rate 10
python -m unittest discover -s src/obstacle_perception/test -p test_synthetic_replay.py -v
```

导出文件已存在时会拒绝覆盖，请换一个输出文件名。数据内容、读取方法、阶段核查和下一步见
[Obs3D 阶段 0 核查](docs/OBS3D_STAGE0.md)。

## 目录

| 路径 | 内容 |
|---|---|
| `src/obstacle_perception_interfaces/` | 消息定义（`Obstacle`、`ObstacleArray`） |
| `src/obstacle_perception/` | 感知节点与算法实现 |
| `src/depth_debug_core/` | 独立深度伪彩、缓存及可选编码、工作线程、HTTP 库；由视频 ROS 包复用 |
| `src/depth_debug_video/` | ROS 图像与障碍物订阅、视频状态及 MJPEG 节点 |
| `docs/SPEC.md` | **项目规格书（实现契约，先读这个）** |
| `docs/DESIGN.md` | 设计决策记录（每条决策 + 否掉的方案） |
| `docs/ACCEPTANCE.md` | 验收清单与实测数据 |
| `docs/SYSTEM_DEMO.md` | 当前 VMware Ubuntu 仿真、巡检界面与验证说明 |
| `docs/ENV_SETUP.md` | 历史 WSL2 / ROS2 / PCL 环境搭建说明 |

## 状态

当前发布为集成原型。导航、传感器接入和界面已有分项证据，整条巡检—变化确认—复核流程、目标级正确性、长期稳定性和演示视频仍待验收。
最新状态以 [IMPLEMENTATION_STATUS.md](docs/IMPLEMENTATION_STATUS.md) 为准；[ACCEPTANCE.md](docs/ACCEPTANCE.md)保留感知模块的既有验收记录。

## License

MIT
