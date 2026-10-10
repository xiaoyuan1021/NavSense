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
- **参数全外置**：所有阈值走 ROS2 参数，支持运行时调整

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
