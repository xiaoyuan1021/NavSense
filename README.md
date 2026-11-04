# NavSense · 环境变化巡检

基于 ROS2 的环境变化巡检原型：接收深度相机点云，分割地面、聚类障碍物，结合已知地图定位、Nav2 路线执行和 QML 界面，支持首次记录、对比巡检与疑点复核。

当前已接入真实仿真传感器与导航，完整任务验收尚未通过。各部分的验证结果和限制见下文及[实现状态](docs/IMPLEMENTATION_STATUS.md)。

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
- **参数外置**：阈值走 ROS2 参数；当前节点启动时加载，动态更新回调尚未实现

## Obs3D 扩展进度

在 VMware Ubuntu 22.04 / ROS2 Humble 上，已将 Gazebo 深度、点云、几何障碍物、采集时刻 TF、AMCL 定位、Nav2 动作接口和巡检任务协调器接到同一界面。当前使用已知地图定位，尚未运行 SLAM 建图；物体观测来自几何聚类，尚未接入语义识别或训练模型。

最新验证记录：

- Nav2 单点导航、两点巡视到达 2/2，以及再次启动后的取消和真实停止确认均已通过。
- 真实仿真深度链检查记录到 11 帧同时间戳数据，5 次 `map` TF 校验通过；ROS 观测源在 30 秒采样中输出 15 帧有效且定位合格的观测。
- 一次真实系统试运行中，参考路线和变化路线各到达 2/2，随后进入复核；在 420 秒墙钟期限到达后主动取消，完整任务未通过验收。该次 `moved` 事件涉及背景对象，不能计作目标物体移动的正确检测。
- 最新 PCL 仿真配置、0.5 m 关联阈值和候选收尾观察已完成代码与单元测试，尚未完成整条链路的 VM 复验。
- 最新 Windows 测试共运行 281 项：279 项通过，2 项 Linux 专用检查跳过。

默认 [QML 界面](docs/GUI.md)按“准备路线 → 记录现场 → 对比巡检 → 查看结果”组织操作。7 种界面状态、3 个设置抽屉页，以及 1040×720、1280×780 两种窗口尺寸加载检查无 QML 警告；这些界面检查不代表真实任务完成。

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

## 快速开始

```bash
# 依赖与仿真包见 docs/SYSTEM_DEMO.md；在 Ubuntu 桌面终端运行
cd ~/projects/navsense
source scripts/ros_environment.sh
CMAKE_BUILD_PARALLEL_LEVEL=2 colcon build --executor sequential
source install/setup.bash

# 同时启动仿真和巡检界面
bash scripts/run_system.sh
```

仿真已运行时，可单独打开界面或旧工具面板：

```bash
bash scripts/run_gui.sh          # 默认巡检窗口；--system 兼容保留
bash scripts/run_gui.sh --tools  # 原合成感知、评估与回放工具
```

操作依次使用“设置 → 演示场景”“使用示例路线”“开始首次记录”“开始对比巡检”“导出”，详见[系统运行说明](docs/SYSTEM_DEMO.md)。
一键入口的进程关闭策略已有单元测试；Ubuntu 此前版本的 10 项检查通过，最新完整入口生命周期尚未实机验收。运行日志保存到 `output/system/<唯一目录>/`。

## 目录

| 路径 | 内容 |
|---|---|
| `src/obstacle_perception_interfaces/` | 消息定义（`Obstacle`、`ObstacleArray`） |
| `src/obstacle_perception/` | 感知节点与算法实现 |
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
