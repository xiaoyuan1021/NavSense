# 2026-11-19 VMware 感知核心与传感器验证

本轮独立感知核心、ROS 包测试、节点参数检查及离线深度核心通过。Gazebo 传感器数据检查通过，但仿真未在首轮 SIGINT 后正常退出，整次传感器审计仍判失败。本文记录该日期的实际结果，不代表完整导航任务或浏览器视频验收。

## 环境与证据来源

运行环境为既有 **VMware Ubuntu 22.04.5 / ROS 2 Humble**，GCC 11.4.0、CMake 3.22.1、PCL 1.12.1、GoogleTest 1.11；基准使用 Release 构建，报告的硬件线程数为 **2**。验证使用独立目录 `navsense-validation-20261119`，未将原部署目录作为测试输出目录。环境详情见 [环境快照](evidence/2026-11-19-core-sensor/environment-validation.txt) 和 [基准元数据](evidence/2026-11-19-core-sensor/core-baseline/summary.json)。

快照未包含 `.git`，基准中的提交与脏状态均为 `unknown`。[源文件 SHA-256 清单](evidence/2026-11-19-core-sensor/source-sha256.txt) 与环境记录在 **2026-11-19 07:39 UTC** 一并采集，属于聚类修复后的工作区快照，不能用来标识 `before-cluster-fix` 的修复前源码。原始证据另有 [SHA-256 清单](evidence/2026-11-19-core-sensor/evidence-sha256.txt)。

## 分项回归

| 检查 | 当次结果 | 原始记录 |
| --- | --- | --- |
| 独立感知核心 | CTest **7/7**：6 个 C++ 套件与 1 个基准 CLI 套件 | [核心日志](evidence/2026-11-19-core-sensor/test-core-fixed.log) |
| 默认 ROS 感知包 | CTest **33/33** 入口通过 | [ROS 日志](evidence/2026-11-19-core-sensor/test-ros.log) |
| 真实节点参数检查 | **18/18**，包含合法启动、SIGINT 退出及只读参数服务检查 | [节点日志](evidence/2026-11-19-core-sensor/test-node-parameters.log) |
| 独立深度核心 | CTest **18/18**，包括深度转换和最新帧缓存 | [深度日志](evidence/2026-11-19-core-sensor/test-depth-fixed.log) |

核心日志按套件统计；对应源码中 6 个 C++ 套件分别含 **4、9、6、5、6、3** 项，共 **33 项 GTest**，其测试文件哈希与上述源清单一致。CLI 套件含 **4 项检查**。这些口径与 ROS CTest 的入口数量不同，且覆盖存在重叠，不相加为总测试数。构建和复现命令见 [核心验证说明](CORE_VALIDATION.md)。

聚类修复前已实际复现两类错误：[重复索引导致 PCL 分支簇结果错误](evidence/2026-11-19-core-sensor/cluster-duplicate-before.log)，以及 [NaN/Inf 点触发 PCL 半径搜索断言](evidence/2026-11-19-core-sensor/cluster-finite-before.log)。修复后的核心回归包含这两项检查。

## 固定输入性能基线

每种实现预热 **5 帧**、采样 **30 帧**，种子为 **42**。输入为 `ground_two_boxes_v1` 的 **15,783 点**：地面网格与两个箱体的体积网格，坐标噪声范围 ±0.002 m，输入指纹 `2275b9b3ef8b8a7e`。两种实现均设置 `voxel_leaf_size=0`，未进行体素降采样。每帧独立检查点数、地面点数、两个障碍物及其质心误差；箱体体积采样不等同深度相机的可见表面。

以下为修复后 `core-baseline` 的完整 `process()` 耗时 `total_ms`，单位为毫秒，保留三位小数：

| 实现组合 | 中位数 | P95 | 最大值 |
| --- | ---: | ---: | ---: |
| 手写 RANSAC + 手写聚类 | 456.324 | 531.880 | 618.475 |
| PCL SAC + PCL 聚类 | 488.412 | 617.912 | 709.060 |

原始数据见 [逐帧 CSV](evidence/2026-11-19-core-sensor/core-baseline/frames.csv) 与 [JSON 摘要及完整参数](evidence/2026-11-19-core-sensor/core-baseline/summary.json)。P95 使用 nearest-rank，第 `ceil(0.95 × 30)` 即第 29 个排序样本；偶数样本中位数为中间两项均值。归档时从 CSV 独立重算了两次实验、两种实现的全部计时统计，均与 JSON 一致，见 [核验结果](evidence/2026-11-19-core-sensor/independent-verification.json)。

`total_ms` 包含调试点云拆分与复制，不包含输入生成、正确性检查、文件输出、TF 或 ROS 消息转换及发布。它不是传感器接收帧率，也不是端到端延迟。该次固定顺序先测手写组、后测 PCL 组，且未记录逐帧主机负载；不能据此宣称普遍性能优势或修复带来稳定提速。[修复前 CSV](evidence/2026-11-19-core-sensor/before-cluster-fix/frames.csv) 和 [摘要](evidence/2026-11-19-core-sensor/before-cluster-fix/summary.json) 保留用于追溯，不作为一般性加速结论。工具与场景限制见 [基准说明](CORE_BENCHMARK.md)。

## Gazebo 深度链与退出结果

首次运行 `sensor-audit` 强制 `ROS_LOCALHOST_ONLY=1`，Cyclone DDS 日志出现无法分配 participant index，90 秒内未获得深度图；[生命周期记录](evidence/2026-11-19-core-sensor/sensor-audit/lifecycle.json) 与 [仿真日志](evidence/2026-11-19-core-sensor/sensor-audit/simulation.log) 均保留。

第二次运行 `sensor-audit-network` 保持独立 ROS 域 89 与 Gazebo master，改为 `ROS_LOCALHOST_ONLY=0`。实际采样获得：

- 点云、深度图、CameraInfo、障碍物结果 **10 组相同时间戳**，以及 **5 次采集时刻 map TF** 检查；障碍物非空记录 **12 帧**。
- 深度话题 `/camera/depth/image_raw`：**160×120、32FC1、小端、step=640、76,800 字节**，数据长度与行步长相符，帧为 `camera_depth_optical_frame`。
- CameraInfo：`fx=fy=116.93567576624817`，`cx=80.5`、`cy=60.5`，`plumb_bob` 模型，5 个畸变系数均为 0。
- 深度发布端为 `navsense_depth_driver`，QoS 为 RELIABLE / VOLATILE / depth 5；其余话题详情见 [传感器报告](evidence/2026-11-19-core-sensor/sensor-audit-network/sensor-report.json)。

探针请求最多 60 秒，在 **37.586 秒**采样后达到检查条件并返回 0。这不是持续 60 秒的吞吐测量，也未验证 RGB 话题、实体相机或图像编码视频。

退出阶段向仿真进程组发出 SIGINT 后 **10 秒仍未全部停止**，随后使用 SIGTERM，组主进程返回 **-15**。最终 `all_owned_groups_stopped=true`，但 `graceful_shutdown=false`，审计整体 **exit_code=1**。日志同时记录节点进入清理后 launch 再次转发 SIGINT，以及多个节点以 -2 退出。详见 [退出记录](evidence/2026-11-19-core-sensor/sensor-audit-network/lifecycle.json) 和 [仿真日志](evidence/2026-11-19-core-sensor/sensor-audit-network/simulation.log)。数据通过不能替代正常退出通过；后续修改必须另存复测结果，不能覆盖这次失败证据。

本记录不证明完整建图、导航、巡检或 JPEG/MJPEG 视频链路通过。2026-11-25 的后续验证另行记录，不回填为本次实验结果。
