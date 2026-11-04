# ros2_obstacle_perception

**ROS2 点云障碍物检测与可视化** —— 订阅深度相机点云，做地面分割与障碍物聚类，输出结构化障碍物列表和 rviz 标记。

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

按《Obs3D机器人项目规划》逐步增加环境变化感知。已在 VMware Ubuntu 22.04 完成
ROS2 Humble/PCL 编译、测试和合成点云联调。新增 [QML 感知控制台](docs/GUI.md)，
支持启动/停止、实时障碍物视图、评估及 RViz。跨轮次关联、多帧确认及深度可见性已有离线基线；SLAM 与导航尚未实现。

控制台的“变化回放”可逐帧演示遮挡、深度失效、确认消失、移动与新增，并导出带证据的报告。录屏步骤见 [GUI 文档](docs/GUI.md#录屏建议)。这些场景是合成观测，不是机器人导航实录。

新增[离线变化判断示例](docs/OFFLINE_CHANGES.md)：仅需 Python 标准库，支持保守关联、
新增/移动/消失确认、遮挡保留不确定、定位失败门控及事件证据输出。
另有[深度可见性回放](docs/DEPTH_VISIBILITY.md)，通过相机投影与深度比较自动生成可见性证据。
使用[事件级评估](docs/EVENT_EVALUATION.md)核对独立标注；完整交付范围和缺口见[实现状态](docs/IMPLEMENTATION_STATUS.md)。
可运行[基线消融对比](docs/BASELINE_COMPARISON.md)，比较单帧、多帧及可见性规则在同一组场景中的结果。
已增加[复核任务控制器](docs/REVIEW_TASK.md)，支持观察点过滤、超时、取消确认和失败上限；目前仅做脚本接口验证，尚未执行导航。
另有[总体任务调度](docs/MISSION_CONTROLLER.md)，串联参考建立、巡视观测和复核，并处理断流、过期帧及未解决目标。
通过[有界感知缓冲与执行接口](docs/MISSION_RUNTIME.md)串行处理任务及异步导航回调；真实 Nav2 驱动尚未接入。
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
# 依赖：Ubuntu 22.04 + ROS2 Humble + libpcl-dev（见 docs/ENV_SETUP.md）
cd ros2_obstacle_perception
source /opt/ros/humble/setup.bash
colcon build --symlink-install
source install/setup.bash

# 终端 1：合成点云（无需相机）
ros2 run obstacle_perception synth_cloud_pub.py

# 终端 2：启动感知节点 + rviz2
ros2 launch obstacle_perception perception.launch.py
```

## 目录

| 路径 | 内容 |
|---|---|
| `src/obstacle_perception_interfaces/` | 消息定义（`Obstacle`、`ObstacleArray`） |
| `src/obstacle_perception/` | 感知节点与算法实现 |
| `docs/SPEC.md` | **项目规格书（实现契约，先读这个）** |
| `docs/DESIGN.md` | 设计决策记录（每条决策 + 否掉的方案） |
| `docs/ACCEPTANCE.md` | 验收清单与实测数据 |
| `docs/ENV_SETUP.md` | WSL2 + ROS2 + PCL 环境搭建 |

## 状态

- [ ] W1 环境 + ROS2 入门
- [ ] W2 通路打通（订阅→发布空消息）
- [ ] W3 滤波 + tf 变换
- [ ] W4 手写 RANSAC 地面分割
- [ ] W5 手写 KD-Tree 聚类
- [ ] W6 特征 + 消息 + 可视化
- [ ] W7 多场景评估 + 性能
- [ ] W8 对比实验 + 文档收尾

> 当前进度见 `docs/ACCEPTANCE.md`。

## License

MIT
