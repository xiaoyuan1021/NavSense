# 固定输入 C++ 感知基线

`benchmark_core` 直接调用 `PerceptionPipeline`，在同一份合成点云上比较 `ransac + hand` 与 `pcl_sac + pcl`。不需要 ROS、Gazebo、NumPy 或相机；输出原始逐帧 CSV 和 JSON 统计。它验证核心算法的合成场景结果与运行耗时，不代表真实场景精度、ROS 节点延迟或导航验收。

## 构建与运行

依赖安装见 [核心独立验证](CORE_VALIDATION.md)。在仓库根目录执行：

```bash
cmake -S src/obstacle_perception -B build/core \
  -DNAVSENSE_CORE_ONLY=ON -DBUILD_TESTING=ON -DCMAKE_BUILD_TYPE=Release
cmake --build build/core --parallel 2
build/core/benchmark_core --output-dir output/core-baseline-001 \
  --samples 30 --warmup 5 --seed 42
```

默认 ROS/colcon 构建也会编译此工具，加载工作区后可用 `ros2 run obstacle_perception benchmark_core` 加相同参数运行。独立模式不需要启动 ROS。

| 参数 | 默认值 | 范围与用途 |
| --- | --- | --- |
| `--output-dir` | 必填 | 必须是尚不存在的目录；父目录可自动创建 |
| `--samples` | 30 | 每种实现采样 1–10,000 帧 |
| `--warmup` | 5 | 每种实现预热 0–1,000 帧；不进入统计 |
| `--seed` | 42 | 0–4,294,967,295；控制点云噪声和手写 RANSAC |

`--help` 输出用法。非法参数、场景结果校验失败、输出目录已存在或写入失败都返回非零状态。整个输出目录通过一次目录创建保留；即使它为空也拒绝复用。失败时可能留下未完成目录，请换一个新目录重新运行。只有成功生成的 `summary.json` 才是完成记录；`.tmp` 文件不代表成功。

## 输入与正确性检查

场景 `ground_two_boxes_v1` 共 **15,783 点**：8,601 个地面网格点、3,136 个近处箱体网格点和 4,046 个远处箱体网格点。箱体使用体积网格，不是实际深度相机的可见表面采样。

每个坐标增加 **±0.002 m 均匀噪声**。使用 `mt19937` 原始 32 位输出的固定映射，避免标准库 `uniform_real_distribution` 实现差异；相同种子保持点云生成顺序与数值输入可复现。JSON 包含网格原点、步长、点数、噪声参数及 XYZ 浮点位模式的 FNV-1a 指纹。更换种子会改变输入；PCL RANSAC 仍使用其自身默认种子，不能声称该参数控制了 PCL 随机数。

两组均关闭体素降采样，使用完整记录在 JSON 中的 ROI、地面、聚类和特征参数。每个预热及采样帧都检查点数、地面点数、簇数和障碍数，并将两个检测质心与独立指定的理想网格质心进行一对一匹配：

- 近处物体：`[1.995, 0.395, 0.425] m`。
- 远处物体：`[3.99, -0.81, 0.375] m`。
- 允许的三维质心距离误差：`0.02 m`。

这些检查独立应用于两种实现，并非仅要求两种实现互相一致。

## 输出与统计口径

`frames.csv` 每个采样帧一行，共 `2 × samples` 行数据。包含实现名、从 0 开始的采样编号、输入/滤波/地面点数、簇数/障碍数，以及以下毫秒计时：

- `filter_ms`、`ground_ms`、`cluster_ms`、`features_ms`：流水线内部阶段计时。
- `total_ms`：完整 `process()` 内计时，包含拆分调试点云、分配和编排开销。
- `call_ms`：调用者包围 `process()` 的墙钟计时，额外包含函数返回阶段。
- `tf_ms`：此工具输入已经位于参考系，没有 TF 处理，故为 0。

计时使用单调时钟；点云生成、正确性检查及输出写盘均在计时区间外。阶段和通常小于 `total_ms`，不要强行让占比相加到 100%。固定顺序先运行手写组，再运行 PCL 组，结果可能受缓存、CPU 调频和系统负载影响。

`summary.json` 给出每组每个计时字段的中位数、P95 和最大值。偶数样本中位数为中间两项均值；P95 使用 nearest-rank，即排序后第 `ceil(0.95 × N)` 项，序号从 1 开始。单帧采样时三项相同。JSON 同时记录采样/预热量、全部算法参数、编译器及版本、PCL 版本、构建类型、C++ 标准、平台与硬件线程数；Linux 下还记录运行内核，检测到 Microsoft 内核时标为 WSL。

JSON 中的 `git_revision_at_configure` 和 `git_dirty_at_configure` 是 CMake 配置时的 Git 快照，包含未跟踪文件的脏状态；Git 不可用时为 `unknown`。仅重新编译源文件不保证刷新该快照，复现实验应重新执行配置命令，并另外保留实际源文件哈希清单与未提交修改。

**WSL 主机上的结果不能写成 VMware Ubuntu 目标运行环境结果。** 未识别的虚拟机类型需在实验记录中补充。保存结果时另外记录 CPU 型号、内存、CPU/内存配额、操作系统版本和后台负载；本工具不会自动采集这些信息。跨编译器、PCL 版本、机器或构建类型比较时先核对输入指纹与参数。

## 最小核验

当 CMake 找到 Python 3 时，CTest 会额外注册 `test_core_benchmark_cli`，使用标准库检查输出、种子与失败路径。Python 不可用时仍可编译工具和运行六个核心 C++ 测试入口。也可直接运行：

```bash
python3 src/obstacle_perception/test/check_core_benchmark.py \
  --executable build/core/benchmark_core
```

1. 正常运行后检查退出码为 0，CSV 每组帧数与 JSON 声明一致；从 CSV 独立重算中位数、P95、最大值。
2. 用相同种子输出到不同目录，检查输入指纹相同；换种子检查指纹变化。
3. 用 `--samples 1 --warmup 0` 检查单样本统计边界。
4. 对已有目录再次运行，应返回非零且原文件不变；`--samples 0`、负数、超过上限和未知参数同样应失败。

本文件规定复现方法；实际构建、运行环境、结果和未通过项目随各次输出保存。[2026-11-19 VMware 实验记录](VALIDATION_2026_11_19.md)已包含 30 帧原始 CSV、JSON 统计、独立复算结果和源文件哈希；其固定体积网格耗时不代表实际相机处理速率。
