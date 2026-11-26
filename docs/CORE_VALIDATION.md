# C++ 感知核心独立验证

更新日期：2026-11-25。

`NAVSENSE_CORE_ONLY=ON` 提供无需 ROS 的 CMake 入口，依赖 C++17、PCL 和 GTest。它构建滤波、地面分割、聚类、特征、流水线和统计模块；不启动仿真，也不要求生成 ROS 消息。`frame_transform.cpp` 在默认 ROS 构建中单独进入 `obstacle_perception_ros` 库，算法库 `obstacle_perception_core` 不再链接 ROS。

## Ubuntu 22.04 独立构建

首次准备依赖：

```bash
sudo apt-get update
sudo apt-get install --no-install-recommends -y cmake g++ libpcl-dev libgtest-dev
```

在仓库根目录执行，不需要 `source /opt/ros/humble/setup.bash`：

```bash
cmake -S src/obstacle_perception -B build/core \
  -DNAVSENSE_CORE_ONLY=ON -DBUILD_TESTING=ON -DCMAKE_BUILD_TYPE=Release
cmake --build build/core --parallel 2
ctest --test-dir build/core --output-on-failure
```

六个 C++ 测试入口为 `test_ground_segmentation`、`test_cluster`、`test_pipeline`、`test_pipeline_config`、`test_features`、`test_stats`；找到 Python 3 时还会注册 `test_core_benchmark_cli`。CTest 的入口数与 GTest 内的用例数不同。`-DBUILD_TESTING=OFF` 只编译核心库与基线工具，不构建测试，此时不需要 GTest。

缺少 PCL 时配置会报告 `PCLConfig.cmake` 未找到。非系统安装可通过 `-DPCL_DIR=/path/to/pcl/cmake` 指定；编译器、PCL 和 GTest 必须使用兼容 ABI。构建时不会自动下载依赖。原生 Windows 尚未获得完整 PCL/GTest 编译验证记录。

默认 ROS 构建仍使用 ament/colcon，独立构建目录与其分开：

```bash
source scripts/ros_environment.sh
colcon build --executor sequential --cmake-args -DCMAKE_BUILD_TYPE=Release
colcon test --packages-select obstacle_perception --executor sequential
colcon test-result --verbose
```

若某个 colcon 构建目录曾配置过 core-only，应显式传入 `-DNAVSENSE_CORE_ONLY=OFF` 重新配置。

## 本轮验证证据与限制

2026-11-19 已在用户既有 **VMware Ubuntu 22.04.5** 环境完成实际构建和测试：GCC 11.4、CMake 3.22.1、PCL 1.12.1、GoogleTest 1.11。结果按各自统计口径记录如下，不相加为总测试数。

| 检查 | 本轮结果与口径 |
| --- | --- |
| 独立感知核心 | Release 构建成功，CTest **7/7** 入口通过；其中 6 个 C++ 测试套件包含 **33 项 GTest**，另 1 个 Python 基线 CLI 套件包含 **4 项检查** |
| 默认 ROS 构建 | 两个 ROS 包的 colcon 构建成功，感知 ROS 包的 CTest **33/33** 入口通过；与独立核心及 Python 测试存在覆盖重叠 |
| 真实 ROS 节点参数检查 | **18/18** 通过，包含启动参数拒绝、只读参数服务检查及合法节点 SIGINT 正常退出；方法见 [节点参数检查](NODE_PARAMETER_CHECKS.md) |
| 独立深度调试核心 | 构建成功，CTest **18/18** 通过；见 [深度调试核心](DEPTH_DEBUG_CORE.md) |
| Windows Python 回归 | 共 **324 项**，**317 项通过、7 项 Linux 专用检查跳过**，无失败 |

Windows Python 环境为 Python 3.13.13 / NumPy 2.5.5；NumPy 安装在忽略目录 `output/test-deps`，未修改全局环境。PowerShell 复现命令：

```powershell
python -m pip install --target output/test-deps numpy==2.5.5
$env:PYTHONPATH = (Resolve-Path output/test-deps).Path
python -m unittest discover -s src/obstacle_perception/test -p 'test_*.py'
```

本轮早期在 Windows 上因缺少 PCL 而停止过 CMake 配置；最终 C++ 与 ROS 构建结论以上述 VMware 实测为准。原生 Windows 尚无完整 PCL/GTest 构建验证记录。

核心回归已覆盖斜坡高度、无效点和索引、配置边界与拒绝更新、空输入清理、EWMA 首帧，以及总耗时包含阶段外开销的断言。[核心 CI](../.github/workflows/core-tests.yml) 已加入源码，尚未在远端执行，不能将本地通过写成 CI 已通过。

2026-11-25 补充验证：新增传感器探针测试入口后，ROS CTest **34/34** 通过；可选 GStreamer 编码器与深度核心共 **28/28** 通过。Windows 最新全量 **327 项：317 通过、10 项 Linux 用例跳过**。两次相机探针已确认真实深度元数据与同步数据，但 Nav2 退出仍出现内部升级信号，不能记为正常生命周期通过。原始数据见 [11 月 19 日记录](VALIDATION_2026_11_19.md)和[11 月 25 日记录](VALIDATION_2026_11_25.md)。

同日后续完成 [ROS/HTTP 深度视频接入](DEPTH_VIDEO.md)。全新构建的独立视频模块 **48/48** 项通过（18 核心、10 编码器、10 工作线程、10 HTTP），见 [CTest 日志](evidence/2026-11-25-video/test-video-clean-20261125.log)；ROS 视频节点全新构建与安装成功。[合成 ROS/HTTP 检查](evidence/2026-11-25-video/video-node-final-20261125/report.json)全部 7 项通过，且节点收到单次 SIGINT 后退出码为 0。该结果已覆盖合成输入的在线订阅、状态及 MJPEG 传输，真实 Gazebo 视频与浏览器显示仍在验证，分项测试不替代完整导航或视频运行开销验收。

## 固定输入基线的记录约定

固定输入基线工具的参数、输出和复现方法见 [CORE_BENCHMARK.md](CORE_BENCHMARK.md)。性能结果需另行保留原始逐帧证据与实验记录；本页不预填性能数字。每次测量至少记录提交与未提交改动、OS/编译器/PCL 版本、CPU/内存、构建类型、输入场景与随机种子、完整参数、预热帧数和样本数。不要将 Debug 与 Release、不同输入点数或不同参数的耗时直接比较。

分别记录算法各阶段耗时、完整 `process()` 耗时和 ROS 回调端的耗时；调试点云复制、消息转换与发布不应被无声遗漏。统计摘要中的处理速率由处理耗时计算，不是传感器接收帧率，也不是包含网络传输的端到端帧率。性能验收应保存原始逐帧测量后计算中位数、P95 和最大值；EWMA 摘要不能替代该数据。

现有合成数据导出只生成固定几何输入与时间戳，不运行 C++ 感知算法，不能把导出成功当作算法精度或性能验证：

```bash
python3 src/obstacle_perception/tools/export_synthetic_replay.py \
  --scene src/obstacle_perception/data/scenes/scene_basic.json \
  --output output/basic_replay.npz --frames 30 --rate 10
```

该命令需要 NumPy，且会拒绝覆盖已有文件。Python 全量回归另用 Python 3.10 或以上及 NumPy：

```bash
python3 -m unittest discover -s src/obstacle_perception/test -p 'test_*.py' -v
```

若缺少 NumPy，`test_synthetic_replay` 导入失败属于依赖未齐，不应记录为全部测试通过。Linux、Qt 等环境限定用例的跳过项应单独说明。
