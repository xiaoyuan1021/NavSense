# ros2_obstacle_perception — ROS2 点云障碍物检测与可视化 · 项目规格书

> 版本 v1.0 ｜ 2026-10-10 ｜ 目标：2027 届校招（机器人感知软件 / 嵌入式软件 / 视觉软件）
> 本文档是**实现契约**。所有函数签名、消息定义、参数名以本文档为准；实现随时可改，签名改动必须回写本文档。

### 2026-11-19 核心可靠性修订

本节优先于下文早期骨架中对应的说明；复现命令与验证限制见 [CORE_VALIDATION.md](CORE_VALIDATION.md)。

- 新增纯算法接口 `void validatePipelineConfig(const PipelineConfig&)`，非法配置抛出 `std::invalid_argument`。流水线构造及 `setConfig` 均校验；更新被拒绝时保留原配置。参数要求：所有浮点值有限，`voxel_leaf_size >= 0`（0 关闭降采样），ROI 逐轴最小值不大于最大值；地面阈值及迭代数大于 0，角度 `[0, 90)`，内点率 `[0, 1]`；聚类半径大于 0，`1 <= min_points <= max_points`；`max_obstacles > 0`，置信度 `[0, 1]`。方法名必须属于文中枚举。
- ROS 节点在 ROI 下标访问及数值窄化前校验，错误时给出字段说明并非零退出。当前仅支持 `input_mode=pointcloud`、`thread_count=1`；项目声明的参数标为启动期只读，`ros2 param set` 明确拒绝修改，ROS 自带的 `use_sim_time` 不受此限制。`tf_timeout_s` 非负且可表示为 ROS duration；日志周期有限且大于 0。
- `FeatureExtractor::Params` 在已有字段后新增 `std::optional<PlaneModel> ground_plane`。有可信地面时，在每个簇质心的 `(x,y)` 处求地面 z，再计算竖直高度；没有提供平面时仍支持已有的水平 `ground_z`。无可信或无效平面时高度为 0；参考原点仅影响水平距离。非法索引与非有限点不参与特征计算，无有效点的簇不发布。
- 空指针和空点云输入均清空中间点云，避免访问到前一帧缓存。`StageTiming::total_ms` 是 `process()` 实测墙钟耗时，包含调试点云拆分和编排开销；节点再加 TF 耗时，仍不包含 ROS 消息转换和发布。阶段之和不等于总耗时。EWMA 用首帧初始化，`compute_fps` 仅是处理耗时折算吞吐率，不是传感器帧率。
- RViz 包围盒使用 `(min_pt + max_pt) / 2` 为中心，障碍物消息中的 `centroid` 仍是有效点的质心。
- `obstacle_perception_core` 只链接 PCL，TF 封装移入 `obstacle_perception_ros`。独立构建选项 `NAVSENSE_CORE_ONLY=ON` 无需 ROS；默认 ROS 构建仍安装并导出两库。直接链接 TF 封装的外部 CMake 调用方需链接 `obstacle_perception_ros`。
- 聚类输入的 `indices` 按集合处理：越界、重复索引及非有限 XYZ 被忽略；手写、PCL 与 `regionQuery` 均采用此规则并返回原输入点云下标。手写 KD-Tree 仅对有效子集建树；非法查询点返回空邻居集合。在 VMware/PCL 1.12.1 上已先复现重复计数失败和 NaN 查询断言，再验证修复后全部聚类用例通过。
- 新增 `benchmark_core` 固定输入基线工具，其输入、目标匹配、计时和输出完成约定见 [CORE_BENCHMARK.md](CORE_BENCHMARK.md)。独立的 [depth_debug_core](DEPTH_DEBUG_CORE.md) 目前只提供深度解码、伪彩与最新帧缓存，不改变现有 ROS 入口，也不表示浏览器视频已接通。

---

## 0. 一页速览

**一句话**：一个 ROS2 C++ 节点，把深度相机/点云数据变成"障碍物列表 + 可视化标记"——降采样 → ROI 裁剪 → 地面分割 → 欧氏聚类 → 特征提取 → 坐标变换 → 发布。

**为什么是它**（不是"新"，是"对准岗位"）：

| 岗位 JD 高频词 | LightTrack（旧方案） | ros2_obstacle_perception（本方案） |
|---|---|---|
| ROS2（节点/话题/tf2/QoS/launch/参数） | ❌ 完全不涉及 | ✅ 全部是它的主干 |
| Linux + CMake + colcon 构建 | ⚠️ 仅本地 CMake | ✅ 标准 ROS2 工作流 |
| PCL / 点云工具链 | ❌ 不涉及 | ✅ 调用级使用（VoxelGrid / KD-Tree / SAC / 聚类） |
| 感知算法（分割 / 聚类 / 坐标变换） | ⚠️ 仅跟踪 | ✅ 就是它本身 |
| 多线程 / 实时性 / 耗时统计 | ⚠️ 弱 | ✅ 分阶段计时 + 多线程 Executor |
| 与实习经历闭环（ToF 点云 / 避障） | ❌ 无关 | ✅ 是智库那段经历的"干净版重写" |

**你能对外说的一句话**：

> ros2_obstacle_perception 是我写的 ROS2 点云障碍物检测节点：订阅深度点云，做体素降采样和 ROI 裁剪，用 RANSAC 分割地面，KD-Tree 欧氏聚类出障碍物，变换到 base_link 后发布障碍物数组和 rviz 标记。地面分割和聚类是我自己实现的，同时也接了一套 PCL 实现做对比基准。

**边界（明确不做，防止再次跑偏）**：

- ❌ 不做目标检测/分类（不训练任何模型）
- ❌ 不做语义分割、不做深度学习
- ❌ 不做 SLAM、不做建图、不做导航规划（A*/Pure Pursuit 都不做）
- ❌ 不接真实硬件（全部用合成点云 + rosbag 回放）
- ❌ 不做跨帧 ID 跟踪（作为可选强化模块 W9–W12，不进 MVP）
- ❌ 不追求算法创新（这是工程实现，不是论文）

---

## 1. 环境与依赖

### 1.1 为什么必须在 Linux 下做

你在 Windows。ROS2 + PCL 在 Windows 原生环境下编译极其痛苦（PCL 依赖链、DDS 发现、rviz2 全部是 Linux 优先）。**不要试图在 Windows 原生装 ROS2。**

### 1.2 推荐环境（唯一推荐路径）

| 组件 | 版本 | 说明 |
|---|---|---|
| 宿主 | Windows 11 / 10 + **WSL2** | 当前主流做法 |
| 发行版 | **Ubuntu 22.04 LTS** | 教程最全、企业存量最多 |
| ROS2 | **Humble** | LTS，教程/问答最丰富；Jazzy 也可，但先别折腾 |
| PCL | 1.12（apt 自带） | `libpcl-dev` |
| Eigen | 3.4（apt 自带） | PCL 会带进来 |
| 编译器 | GCC 11+，C++17 | |
| rviz2 | ROS2 自带 | Win11 走 WSLg 直接显示；Win10 需 VcXsrv/X410 |

安装骨架（`docs/ENV_SETUP.md` 有完整逐条命令与排错）：

```bash
# 1) 装 WSL2 + Ubuntu 22.04（管理员 PowerShell）
wsl --install -d Ubuntu-22.04

# 2) 进 Ubuntu 后，装 ROS2 Humble（官方 apt 源）
sudo apt update && sudo apt install -y software-properties-common curl
sudo add-apt-repository universe -y
# ...（见 ENV_SETUP.md，含 GPG key 与 sources.list）

# 3) 装 PCL 与构建工具
sudo apt install -y libpcl-dev libeigen3-dev build-essential cmake python3-colcon-common-extensions
```

### 1.3 关于"没有硬件"

**不需要硬件。** 本项目的演示数据由 `tools/synth_cloud_pub.py` 合成——它按场景 JSON 生成"地面 + 若干立方体障碍 + 高斯噪声"的 `sensor_msgs/PointCloud2`，以 10 Hz 发布。这样：

- 不需要相机、不需要雷达、不需要 RK3576
- 场景可复现（同一 JSON 每次生成一致，加了随机种子）
- 可以做定量评估（因为真值框是已知的）

---

## 2. 系统总览

### 2.1 数据流

```
 ┌──────────────────┐
 │ 合成点云发布器 /   │  sensor_msgs/PointCloud2
 │ rosbag / 真实相机  │  frame: camera_link
 └────────┬─────────┘
          │  ~/input/points
          ▼
 ┌──────────────────────────────────────────────────────────┐
 │  obstacle_perception_node                                │
 │                                                          │
 │  ① tf2 变换 sensor→base_link      （frame_transform）     │
 │  ② 体素降采样 + ROI 直通滤波       （point_filter, PCL）   │
 │  ③ 地面分割  RANSAC（手写）/ PCL   （ground_segmentation） │
 │  ④ 欧氏聚类  BFS+KDTree（手写）/PCL（kdtree_cluster）      │
 │  ⑤ 障碍物特征（质心/包围盒/距离/置信度）（obstacle_features）│
 │  ⑥ 组装消息 + 分阶段耗时统计        （stats）              │
 └────────┬────────────────────────────────────────┬────────┘
          │ ~/output/obstacles                      │ ~/output/markers
          │ obstacle_perception_interfaces/ObstacleArray       │ visualization_msgs/MarkerArray
          ▼                                         ▼
   （下游：决策 / 规划 / 避障）                      rviz2 显示

  调试话题（可关）：~/output/filtered_cloud、~/output/ground_cloud、~/output/nonground_cloud
```

### 2.2 关键设计决策（先看懂，再动手）

1. **纯算法与 ROS 解耦**：`PerceptionPipeline` 不依赖 ROS 头文件，输入是"已在目标坐标系下的点云"，输出是障碍物特征列表。ROS 相关的事（tf、话题、参数、时间戳）全部由节点负责。**好处：算法可以用 GTest 离线测，不需要起 ROS。**
2. **手写与 PCL 双实现**：地面分割和聚类各有 `hand` 和 `pcl` 两个策略，用参数切换。手写版是主线（证明你会写），PCL 版是基准（证明你会用）。
3. **一帧一次 tf 查询**：每帧只查一次 sensor→base_link 变换，把整片点云一次性变换。**不要在每个点/每个簇上查 tf。**
4. **分阶段计时**：每帧记录 filter / ground / cluster / features / tf 各阶段耗时，用 EWMA 平滑后以 1 Hz 打印。这是嵌入式/机器人岗最爱的"性能意识"证据。
5. **参数全外置**：所有阈值走 ROS2 参数 + YAML，节点内不写死任何数字。

---

## 3. 目录结构

```
D:\xiaoyuan\ros2_obstacle_perception\                        # 仓库根（= ROS2 workspace）
├── README.md                                # 门面：截图 + 一句话 + 3 步跑通
├── .gitignore
├── docs/
│   ├── SPEC.md                              # 本文件（契约）
│   ├── ENV_SETUP.md                         # WSL2 + ROS2 + PCL 环境搭建
│   ├── DESIGN.md                            # ★ 你手写：每条决策 + "我否掉了什么"
│   ├── ACCEPTANCE.md                        # ★ 你手写：验收清单逐项打勾
│   ├── INTERVIEW_QA.md                      # 面试问题 → 你的答案（滚动更新）
│   ├── JOB_PLAN.md                          # 投递节奏（沿用）
│   └── RESUME_POOL_A.md                     # 简历初稿（沿用）
└── src/
    ├── obstacle_perception_interfaces/                 # 接口包（消息定义）
    │   ├── package.xml
    │   ├── CMakeLists.txt
    │   └── msg/
    │       ├── Obstacle.msg
    │       └── ObstacleArray.msg
    └── obstacle_perception/                 # 感知包（主交付物）
        ├── package.xml
        ├── CMakeLists.txt
        ├── include/obstacle_perception/     # 接口（签名在此，不许随便改）
        │   ├── types.hpp
        │   ├── point_filter.hpp
        │   ├── ground_segmentation.hpp
        │   ├── kdtree_cluster.hpp
        │   ├── obstacle_features.hpp
        │   ├── frame_transform.hpp
        │   ├── stats.hpp
        │   └── pipeline.hpp
        ├── src/                             # ★ 实现：核心 4 个文件你手写
        │   ├── obstacle_perception_node.cpp # ★ 你手写（ROS2 节点）
        │   ├── pipeline.cpp                 # ★ 你手写（流水线编排）
        │   ├── ground_segmentation.cpp      # ★ 你手写（RANSAC）
        │   ├── kdtree_cluster.cpp           # ★ 你手写（BFS 聚类）
        │   ├── obstacle_features.cpp        # ★ 你手写（特征/置信度）
        │   ├── frame_transform.cpp          # ★ 你手写（tf2）
        │   ├── stats.cpp                    # ★ 你手写（计时）
        │   └── point_filter.cpp             # AI 辅助（PCL 调用层）
        ├── launch/
        │   └── perception.launch.py         # 一条命令起 节点+rviz（AI 辅助）
        ├── config/
        │   ├── params.yaml                  # 全部参数（你调）
        │   └── obstacle_perception.rviz                # rviz 布局（AI 辅助）
        ├── test/
        │   ├── test_ground_segmentation.cpp # ★ 你写用例
        │   ├── test_cluster.cpp             # ★ 你写用例
        │   └── test_pipeline.cpp            # ★ 你写用例（端到端）
        ├── tools/
        │   ├── synth_cloud_pub.py           # 合成点云发布器（AI 辅助）
        │   └── eval_accuracy.py             # 精度评估（AI 辅助）
        └── data/
            └── scenes/                      # 场景 JSON（真值来源）
                └── scene_basic.json
```

---

## 4. ROS2 接口契约

### 4.1 节点

| 项 | 值 |
|---|---|
| 可执行名 | `obstacle_perception_node` |
| 节点默认名 | `obstacle_perception` |
| 命名空间 | `/obstacle_perception`（可用 launch 改） |

### 4.2 话题

| 方向 | 话题（相对） | 类型 | QoS | 说明 |
|---|---|---|---|---|
| 订阅 | `~/input/points` | `sensor_msgs/PointCloud2` | `SensorDataQoS`（BestEffort, depth=5） | 输入点云 |
| 订阅（可选） | `~/input/depth` | `sensor_msgs/Image` + `CameraInfo` | `SensorDataQoS` | 深度图输入模式（`input_mode=depth`, stretch） |
| 发布 | `~/output/obstacles` | `obstacle_perception_interfaces/ObstacleArray` | `Reliable`, depth=10 | **主输出** |
| 发布 | `~/output/markers` | `visualization_msgs/MarkerArray` | `Reliable`, depth=10 | rviz 可视化 |
| 发布（调试） | `~/output/filtered_cloud` | `sensor_msgs/PointCloud2` | `SensorDataQoS` | 滤波后点云 |
| 发布（调试） | `~/output/ground_cloud` | `sensor_msgs/PointCloud2` | `SensorDataQoS` | 地面点（绿色） |
| 发布（调试） | `~/output/nonground_cloud` | `sensor_msgs/PointCloud2` | `SensorDataQoS` | 非地面点 |
| 发布（调试） | `~/diagnostics` | `std_msgs/String` | 默认 | 1 Hz 耗时/点数摘要（也可换成 `diagnostic_msgs`） |

> **为什么输入用 SensorDataQoS**：传感器数据是"最新值优先、丢帧可接受"，用 BestEffort 才不会因为一次卡顿积压。而输出给决策层用 Reliable，不能丢。**这两个 QoS 选择是面试常问点，写在 `DESIGN.md` 里。**

### 4.3 消息定义

`obstacle_perception_interfaces/msg/Obstacle.msg`

```
# 单个障碍物（在 output_frame 下表达）
std_msgs/Header header
uint32   id                 # 本帧内唯一序号（从 0 开始）；跨帧 ID 由可选跟踪模块维护
geometry_msgs/Point    centroid      # 质心
geometry_msgs/Vector3  dimensions    # 轴对齐包围盒尺寸 (dx, dy, dz)
geometry_msgs/Point    min_pt        # 包围盒最小角点
geometry_msgs/Point    max_pt        # 包围盒最大角点
float32  distance           # 质心到参考原点的水平距离 (m)
float32  height             # 相对地面高度 (m) —— 可区分地面杂物和真障碍
uint32   point_count        # 簇内点数
float32  confidence         # 0~1 启发式置信度，见 §5.4
```

`obstacle_perception_interfaces/msg/ObstacleArray.msg`

```
std_msgs/Header header
uint32   total_clusters     # 聚类总数（含被过滤掉的）
obstacle_perception_interfaces/Obstacle[] obstacles
```

### 4.4 参数（`config/params.yaml`）

```yaml
/obstacle_perception:
  ros__parameters:
    # ---- 输入 ----
    input_mode: "pointcloud"          # pointcloud | depth
    input_topic: "/camera/depth/points"
    depth_topic: "/camera/depth/image_rect_raw"
    camera_info_topic: "/camera/camera_info"
    output_frame: "base_link"         # 输出坐标系
    tf_timeout_s: 0.05                # 单帧 tf 查询超时

    # ---- 降采样 ----
    voxel_leaf_size: 0.05             # m，0 表示不降采样

    # ---- ROI 直通滤波（output_frame 下，单位 m）----
    roi_min: [-2.0, -1.5, -0.30]
    roi_max: [ 6.0,  1.5,  2.00]

    # ---- 地面分割 ----
    ground_method: "ransac"           # ransac | pcl_sac | none
    ground_distance_threshold: 0.03   # 点到平面距离阈值 (m)
    ground_max_iterations: 100
    ground_angle_tol_deg: 10.0        # 平面法向与 Z 轴夹角超过此值 → 判为非地面
    ground_min_inlier_ratio: 0.15     # 内点率低于此值 → 本帧地面不可信（不裁）
    random_seed: 42                   # 固定种子，保证可复现

    # ---- 聚类 ----
    cluster_method: "hand"            # hand | pcl
    cluster_tolerance: 0.15           # 邻域半径 (m)
    cluster_min_points: 15
    cluster_max_points: 5000

    # ---- 输出 ----
    max_obstacles: 64
    min_confidence: 0.3               # 低于此置信度不发布
    publish_debug_clouds: true
    publish_markers: true
    obstacles_topic: "~/output/obstacles"
    markers_topic: "~/output/markers"

    # ---- 性能 ----
    use_sim_time: false
    thread_count: 1                   # >1 时启用 MultiThreadedExecutor
    log_stats_period_s: 1.0
```

> 参数命名规则：`snake_case`；语义组用前缀（`ground_*`、`cluster_*`）。**面试会问"这个阈值你凭什么定成 0.03"，你的答案写在 `DESIGN.md`。**

---

## 5. 算法契约（§5.1–5.4 必须你能手写）

### 5.1 RANSAC 平面地面分割（`ground_segmentation.cpp`）

**要解决的问题**：地面占了点云的一大半，且它是斜的（相机有俯仰角、机器人有姿态）。不能简单地用 `z < 0.1` 一刀切，因为车体倾斜时地面不再是水平平面。

**算法**：

1. 重复 `max_iterations` 次：
   1. 随机取 3 个不共线的点，用叉积求平面法向 `n = (p2-p1) × (p3-p1)`，归一化；
   2. `d = -n · p1`，得到平面 `n·x + d = 0`；
   3. 统计所有点到平面的距离 `|n·p + d| < ground_distance_threshold` 的点数（内点）；
   4. 记录内点最多的平面。
2. 校验：最优平面法向 `n` 与 Z 轴 `(0,0,1)` 的夹角需 `< ground_angle_tol_deg`，且内点率 `> ground_min_inlier_ratio`，否则本帧**判为地面不可信，跳过地面剔除**（保守策略，宁可留下地面也不误删障碍物）。
3. 输出：`ground_indices`（地面）、`nonground_indices`（非地面）、`plane`。

**你必须能回答**：
- 为什么用 RANSAC 而不是最小二乘？（最小二乘会被障碍物点带偏；RANSAC 有鲁棒性）
- 为什么要校验法向与 Z 轴夹角？（防止把一面墙当成地面）
- 为什么固定随机种子？（可复现，测试才能断言）

### 5.2 KD-Tree 欧氏聚类（`kdtree_cluster.cpp`）

**要解决的问题**：非地面点是一盘散沙，要按"空间距离近"分组，每组= 一个障碍物。

**算法**（BFS/Flood-Fill）：

```
对每个未访问的点 i:
  若已访问 → skip
  开一个队列 Q，把 i 入队，标记访问
  while Q 非空:
    p = Q.pop()
    把 p 加入当前簇
    邻居 = KD-Tree 半径搜索(p, cluster_tolerance)      ← 关键：不能暴力 O(n²)
    for nb in 邻居:
      if 未访问 and 未在任何簇:
        标记访问; Q.push(nb)
  簇大小在 [min_points, max_points] → 保留，否则丢弃
```

**效率红线**：必须用 **KD-Tree 半径搜索**（`pcl::search::KdTree` 或自写 KD-Tree），**禁止两层 for 暴力比较**。在 `DESIGN.md` 里给出"暴力 vs KD-Tree"的实测耗时对比（见 §6.4 验收）。

**你必须能回答**：
- KD-Tree 是怎么加速最近邻的？（空间划分 + 剪枝）
- 半径 `0.15m` 意味着什么？调成 `0.05` / `0.5` 会怎样？（太碎 vs 粘连）
- 为什么用 BFS 而不是 K-Means？（障碍物形状未知、簇数未知，K-Means 需要预设 K）

### 5.3 障碍物特征（`obstacle_features.cpp`）

对每个簇计算：

| 特征 | 公式 |
|---|---|
| 质心 | `c = (1/N) Σ p_i` |
| 轴对齐包围盒 | `min_pt = min_i p_i`，`max_pt = max_i p_i`，`dimensions = max_pt - min_pt` |
| 到参考原点距离 | `distance = hypot(c.x, c.y)`（水平距离） |
| 高度 | `height = c.z - ground_z`（ground_z 来自地面平面在质心处的 z） |
| 置信度 | `confidence = clamp(点数量分 + 尺寸分, 0, 1)`，见下 |

**置信度定义（你自己定，但要能解释）**：一种合理做法是

```
size_score  = 1 - exp(-point_count / 200)                     # 点越多越可信，饱和
shape_score = 1 - max(0, (min(dx,dy) - 1.5) / 1.5)            # 尺寸过大像墙/地面残留 → 扣分
confidence  = clamp(0.7*size_score + 0.3*shape_score, 0, 1)
```

**重点是：这个公式是你定的，你要能说出"我为什么这么定"。**

### 5.4 坐标变换（`frame_transform.cpp`）

- 持有 `tf2_ros::Buffer` + `tf2_ros::TransformListener`
- 每帧：`buffer.lookupTransform(output_frame, cloud.header.frame_id, stamp, timeout)`
- 把 4×4 变换转成 `pcl::transformPointCloud` 需要的形式，整片点云一次性变换
- **失败处理**：查不到变换 → 打 warning（限流，别每秒刷屏）→ 本帧直接丢弃，不抛异常、不崩溃

**你必须能回答**：
- 为什么要变换到 `base_link` 而不是直接在相机系算？（下游导航/避障要在车体系里做决策）
- 外参标定误差会怎么影响结果？（坐标系会有平移/旋转偏差 → 障碍物位置偏移）
- 如果 tf 一直查不到，可能是什么原因？（frame 名写错 / 时间戳不同步 / buffer 还没填满 / `/tf` 没发布）

### 5.5 性能统计（`stats.cpp`）

- 每帧记录各阶段耗时（`std::chrono::steady_clock`）
- 用指数移动平均（EWMA, α=0.2）平滑，避免抖动
- 每 `log_stats_period_s` 打印一次：
  `[stats] pts_in=32140 pts_out=2899 ground=8120 clusters=7 | tf 1.2 | filter 8.4 | ground 12.7 | cluster 18.3 | feat 1.1 | total 41.7 ms (fps 23.9)`

**面试加分点**：能说出"这一帧 41.7ms 里 cluster 占 18.3ms（44%），所以我下一步会优化 KD-Tree 的搜索半径/复用"。**有瓶颈意识的人，比会调库的人值钱。**

---

## 6. PCL 允许用法（调用级即可，不需要你实现）

| 用途 | PCL 类 | 备注 |
|---|---|---|
| 体素降采样 | `pcl::VoxelGrid<pcl::PointXYZ>` | `setLeafSize` |
| ROI 直通滤波 | `pcl::PassThrough<pcl::PointXYZ>` | 分别对 x/y/z 三次调用 |
| KD-Tree 搜索 | `pcl::search::KdTree<pcl::PointXYZ>` 或 `pcl::KdTreeFLANN` | `radiusSearch` |
| 地面分割基准 | `pcl::SACSegmentation` + `SACMODEL_PLANE` | 只用于对比实验 |
| 聚类基准 | `pcl::EuclideanClusterExtraction` | 只用于对比实验 |
| 点云变换 | `pcl::transformPointCloud` | 传入 4×4 矩阵 |
| 深度图转点云 | `pcl::PointCloud` + 自己算，或 `depth_image_proc` 包 | 走 `input_mode=depth` 时 |

**红线**：PCL 只允许**调用 + 选参数**。不允许"手写的 RANSAC 其实是抄 PCL 的接口"——§7 会逐项检查。

---

## 7. AI 辅助边界（硬约束，违反 = 项目作废）

| 文件/内容 | 谁做 | 理由 |
|---|---|---|
| `ground_segmentation.cpp` 的 RANSAC | **你手写** | 面试必问，公式简单，你必须能白板推 |
| `kdtree_cluster.cpp` 的 BFS 聚类 | **你手写** | 同上 |
| `obstacle_features.cpp` | **你手写** | 置信度公式是你的判断 |
| `pipeline.cpp` 编排 + `stats.cpp` | **你手写** | 体现架构与性能意识 |
| `frame_transform.cpp`（tf2 用法） | **你手写** | ROS2 核心技能，AI 写完你学不到 |
| `obstacle_perception_node.cpp` | **参数/收发骨架已给，`cloudCallback` 你手写** | 骨架是样板；回调流程（转换→处理→发消息→发 Marker）是 ROS2 基本功 |
| `test/*.cpp` 用例设计 | **你写** | 边界用例是你的思考 |
| `docs/DESIGN.md`、`ACCEPTANCE.md` | **你手写** | 面试话术的唯一来源 |
| `point_filter.cpp`（PCL 胶水） | AI 辅助 | 纯调用，讲不清也不扣分 |
| `launch/*.py`、`obstacle_perception.rviz`、`tools/*.py` | AI 辅助 | 体力活 |
| `package.xml`、`CMakeLists.txt` | AI 辅助 | 样板；但你要能看懂每一行 |

**唯一的验收办法**：关掉 AI，你能在白板上写出 §5.1 和 §5.2 的伪码。写不出 = 未完成。

---

## 8. 实现顺序（不要跳步）

**正确顺序是"先通路，后算法"**：

1. **先让空管线跑起来**：节点订阅点云 → 什么都不做 → 发布一个空 `ObstacleArray` + 原样转发点云。在 rviz 里能看见点云、`ros2 topic echo` 能看见空消息。← **这一步验证环境、话题、QoS、tf 是否都通。**
2. **接上降采样 + ROI**（PCL），rviz 里点云变稀疏、只剩前方区域。
3. **实现地面分割**，rviz 里地面变绿、非地面变白。
4. **实现聚类**，标记框出现在障碍物上。
5. **特征 + 消息 + 置信度**，`ObstacleArray` 有内容。
6. **计时 + 参数调优 + 评估**。

现有骨架里 `.cpp` 的函数体是**故意留空的**（返回空结果），所以第 1 步只做"接话题/发布/打印"，不报错。**你的第一个任务是让第 1 步通，而不是让算法正确。**

---

## 9. 验收清单（`ACCEPTANCE.md` 逐项打勾）

### 9.1 功能

- [ ] `ros2 launch obstacle_perception perception.launch.py` 一条命令起节点 + rviz2
- [ ] rviz 中能同时看到：原始/滤波点云、地面（绿）、非地面、障碍物包围盒 + ID 文本
- [ ] `ros2 topic echo /obstacle_perception/output/obstacles` 有数据，`obstacles` 数量与场景真值一致（±1）
- [ ] 输入一帧都不发时，节点不崩溃、不刷屏（warning 限流）
- [ ] `ros2 param list` 能看到全部参数；改 `cluster_tolerance` 后 `ros2 param set` 立即生效

### 9.2 精度（合成场景，真值已知）

- [ ] `scene_basic.json`（3 个障碍物）：**召回率 ≥ 95%**，**质心误差 ≤ 5 cm**
- [ ] `scene_clutter.json`（8 个障碍物 + 地面杂物）：召回率 ≥ 85%，误检 ≤ 2 个
- [ ] 同场景重复跑 10 次结果完全一致（固定随机种子）

### 9.3 性能

- [ ] 3 万点点云，单帧 `total` ≤ 50 ms（CPU 单核，WSL2）
- [ ] 输出分阶段耗时，且能指出当前瓶颈阶段
- [ ] KD-Tree 聚类 vs 暴力聚类的耗时对比数据（≥ 10 倍加速即达标）

### 9.4 手写 vs PCL 对比（面试弹药）

- [ ] 手写 RANSAC 与 PCL SACSegmentation：地面点一致率 ≥ 95%
- [ ] 手写聚类与 PCL EuclideanCluster：聚类数量与质心一致率 ≥ 95%
- [ ] 两者耗时对比有数据，能解释差异原因

### 9.5 工程

- [ ] `colcon build` 零 warning（或 warning 已被逐条解释）
- [ ] `colcon test` 全绿（≥ 12 个用例）
- [ ] README 有：一句话、架构图、截图/GIF、3 步跑通、参数表
- [ ] 有独立 commit 历史（≥ 25 个提交，体现迭代）

### 9.6 认知（最重要）

- [ ] **关掉 AI，能在白板上写出 RANSAC 平面拟合 + BFS 聚类伪码**
- [ ] 能不看代码，讲 15 分钟：数据流 → 每个模块 → 每个参数为什么这么定 → 瓶颈在哪 → 下一步怎么优化
- [ ] `DESIGN.md` 里每条决策都写了"我否掉了什么方案、为什么"

---

## 10. 时间计划（8 周 MVP + 4 周强化）

> 现在 2026-10-10；2027 春招 3–5 月。12 周后 ≈ 2027-01，留足余量。

| 周 | 目标 | 交付 | 每天投入 |
|---|---|---|---|
| **W1** | 环境 + ROS2 入门 | WSL2+ROS2+PCL 装好；跑通官方 talker/listener、tf2 教程、`ros2 topic echo` 看一个 PointCloud2；建包、`colcon build` 通过、空节点能起 | 2–3 h |
| **W2** | 通路打通（§8 第 1 步） | 订阅点云→发布空 `ObstacleArray` + 转发点云；参数系统 + launch + rviz 能看 | 2–3 h |
| **W3** | 滤波 + tf | PCL 降采样/ROI 生效；tf2 变换到 base_link；rviz 看到裁剪后的点云 | 2–3 h |
| **W4** | **手写 RANSAC** | `ground_segmentation.cpp` 实现 + `test_ground_segmentation.cpp` 变绿；rviz 地面变绿 | 3 h |
| **W5** | **手写聚类** | `kdtree_cluster.cpp` + `test_cluster.cpp` 变绿；障碍物成簇 | 3 h |
| **W6** | 特征 + 消息 + 可视化 | `ObstacleArray` 有内容；rviz 显示包围盒与 ID；端到端通 | 3 h |
| **W7** | 多场景 + 评估 + 性能 | 第二个场景 JSON；`eval_accuracy.py` 出召回率/误差；分阶段耗时；参数调优 | 3 h |
| **W8** | 对比实验 + 收尾 | 手写 vs PCL 对比数据；README + GIF；`DESIGN.md`/`ACCEPTANCE.md` 定稿；`colcon test` 全绿 | 3 h |
| W9–W12（可选） | 强化 | ① MultiThreadedExecutor + 双缓冲；② 跨帧 ID 关联（贪心最近邻）；③ rosbag 回归测试 + GitHub Actions；④ `rqt_reconfigure` 动态调参 | 机动 |

**如果 W4 结束时 `test_ground_segmentation` 还没绿，停下来找我，不要往后写。** 这是整个项目的地基。

### 10.1 每周的"过关动作"

| 周 | 过关动作（做不到就重做这一周） |
|---|---|
| W1 | 能自己讲清：ROS2 里 node/topic/service 的区别，tf 是干什么的 |
| W2 | 能画出你这一个节点的数据流图 |
| W3 | 能解释 QoS 为什么一个 BestEffort 一个 Reliable |
| W4 | **白板写出 RANSAC 伪码** |
| W5 | **白板写出 BFS 聚类伪码**，并说清 KD-Tree 为什么快 |
| W6 | 能解释置信度公式每一项 |
| W7 | 能说出当前瓶颈阶段和原因 |
| W8 | **不看书，15 分钟完整讲完这个项目** |

---

## 11. 风险与对策

| 风险 | 概率 | 影响 | 对策 |
|---|---|---|---|
| WSL2 里 rviz2 打不开（Win10 无 WSLg） | 中 | 高 | 装 VcXsrv/X410 并在 Ubuntu 里 `export DISPLAY`；或先只验证话题、后补可视化 |
| PCL 编译报错/Eigen 版本冲突 | 中 | 中 | 用 apt 版本，不要自行编译 PCL；CMake 用 `find_package(PCL REQUIRED COMPONENTS ...)` |
| RANSAC 把手里的东西当地面 | 中 | 中 | 加法向夹角校验 + 内点率下限；本帧不可信就跳过剔除（保守） |
| 参数调不好，聚类过碎/粘连 | 高 | 低 | 做参数扫描表（写进 DESIGN.md），用小场景逐步调 |
| 项目范围再次膨胀（加 SLAM/规划） | **高** | **高** | 边界清单钉死；想加的功能一律记进 `docs/DESIGN.md` 的"Future Work"，不进 MVP |
| 又变成"AI 写、你不懂" | **高** | **致命** | §7 边界表 + 每周过关动作；**只有白板能写出伪码才算完成** |

---

## 12. 面试考点对照（提前准备）

| 面试官会问 | 你要能答的层次 | 查 §  |
|---|---|---|
| 你这包是干嘛的？ | 一句话 + 数据流（30 秒） | §0, §2.1 |
| 点云怎么降采样？为什么？ | 体素网格原理（一个体素取一个代表点）；降采样为了减少计算量 | §6 |
| 地面怎么分的？为什么不用 z 阈值？ | RANSAC；因为相机/车体有俯仰，地面不是水平面 | §5.1 |
| RANSAC 迭代次数怎么定？ | 与内点率、置信度相关；我这里 100 次够用，场景简单 | §5.1 |
| 聚类怎么做的？为什么不用 K-Means？ | BFS + KD-Tree；簇数未知、形状未知，K-Means 要预设 K | §5.2 |
| KD-Tree 为什么快？ | 空间划分 + 剪枝，平均 O(log n) vs 暴力 O(n²) | §5.2 |
| 两个话题为什么用不同 QoS？ | 传感器数据要低延迟宁可丢；决策数据不能丢 | §4.2 |
| tf 查不到怎么办？ | 限流 warning + 丢帧不崩；列出可能原因 | §5.4 |
| 单帧多少 ms？瓶颈在哪？ | 给数字 + 指出瓶颈阶段 + 优化方向 | §5.5 |
| 代码是你写的吗？ | **如实答**：算法（RANSAC/聚类/节点）是我写的，PCL 胶水和 launch/rviz 用了 AI 辅助。**这是 2026 年的正常协作方式** | §7 |

---

## 13. 你现在就可以开始

```bash
# 1) 【Windows PowerShell，管理员】装 WSL2
wsl --install -d Ubuntu-22.04

# 2) 【Ubuntu】按 docs/ENV_SETUP.md 装 ROS2 Humble + PCL

# 3) 【Ubuntu】构建
cd /mnt/d/xiaoyuan/ros2_obstacle_perception
source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-select obstacle_perception_interfaces obstacle_perception
source install/setup.bash

# 4) 起合成点云 + 节点（两个终端）
ros2 run obstacle_perception synth_cloud_pub.py   # 或 python3 tools/synth_cloud_pub.py
ros2 launch obstacle_perception perception.launch.py
```

**第一周的唯一目标**：`colcon build` 通过 + `ros2 launch` 能起节点 + rviz 里能看见点云。
**在此之前，不要写任何算法。**
