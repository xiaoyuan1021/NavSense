# 深度调试视频：离线 C++ 核心

本模块落实 [开发规划](DEVELOPMENT_ROADMAP.md) 中的视频基础处理：深度解码、固定距离伪彩和容量为 1 的最新帧缓存。默认构建仅使用 C++17 标准库，可脱离 ROS、PCL、OpenCV 和 GStreamer 编译；编码器、工作线程和 Linux HTTP 服务为可选组件。测试使用本地安装的 GoogleTest，不自动下载依赖。

ROS 图像订阅和状态页面由 [depth_debug_video 节点](DEPTH_VIDEO.md)接入，已通过合成 ROS/HTTP 集成检查；真实 Gazebo 视频、浏览器显示与视频对感知性能的影响仍待验证。`src/depth_debug_core/COLCON_IGNORE` 使本目录不被 colcon 单独发现，但视频 ROS 包通过 CMake 子目录复用这些库。

## 构建与验证

从仓库根目录运行：

```bash
cmake -S src/depth_debug_core -B output/depth-core-build -DCMAKE_BUILD_TYPE=Release
cmake --build output/depth-core-build --parallel 2
ctest --test-dir output/depth-core-build --output-on-failure
```

需要 CMake 3.16+、C++17 编译器、线程库和 GoogleTest。Ubuntu 可使用发行版的 `libgtest-dev`。只编译核心库时加 `-DBUILD_TESTING=OFF`，此时不需要 GoogleTest。不要将不同编译器或操作系统复用到同一个构建目录。

2026-11-19 已在既有 VMware Ubuntu 22.04.5 / GCC 11.4 / CMake 3.22.1 / GoogleTest 1.11 完成构建，CTest **18/18** 通过。测试覆盖两种编码 × 大小端 × 有/无行填充、已知颜色、无效值、输入所有权、预算边界、尺寸溢出、缓存覆盖/关闭/唤醒、并发计数及超大等待时长拒绝。

2026-11-25 开启 GStreamer 与 HTTP 后，全新构建的完整视频模块 **48/48** 项通过：本核心 18 项、编码器 10 项、工作线程 10 项、HTTP 10 项，见 [CTest 日志](evidence/2026-11-25-video/test-video-clean-20261125.log)。这包含原有核心检查，不与 18 项相加。

Windows GNU 13.1 已通过直接编译和转换/缓存冒烟程序；Windows MinGW Makefiles 构建曾受中文绝对路径影响，不能将冒烟结果写成 Windows 全量 GTest 通过。离线测试与合成 ROS/HTTP 检查的范围分别记录；真实浏览器视频仍待验证。其他模块的本轮验证见 [CORE_VALIDATION.md](CORE_VALIDATION.md)。

## 深度格式和显示约定

入口为 `depth_debug_core::colorizeDepth(DepthImageView, ColorizerConfig)`，结果 `BgrImage` 自己持有连续 BGR8 数据；输出 `step_bytes = width * 3`，无行填充。`DepthImageView` 只在函数调用期间借用输入内存，调用方负责保持数据有效，转换不会修改输入。

| 输入 | 单位 | 解码 |
| --- | --- | --- |
| `32FC1` / `DepthEncoding::Float32Meters` | 米 | IEEE-754 binary32，支持大小端、不要求内存对齐 |
| `16UC1` / `DepthEncoding::Uint16Millimeters` | 毫米 | 无符号 16 位整数，乘 0.001 转换为米 |

`parseDepthEncoding()` 仅接受上述两个大小写精确匹配的编码名称。输入要求宽高和步长为正、步长不小于一行实际像素字节数、数据长度恰好等于 `step_bytes * height`；允许行尾填充。调用适配器若从整数读取字节序标记，应先验证它为 0 或 1，再转换为本接口的 `bool`。

默认范围固定为 **0.1–4.5 m**，不按每帧最大/最小深度拉伸：

| 在显示范围内的位置 | 颜色 | BGR |
| --- | --- | --- |
| 近端 0% | 红 | `(0, 0, 255)` |
| 25% | 黄 | `(0, 255, 255)` |
| 50% | 绿 | `(0, 255, 0)` |
| 75% | 青 | `(255, 255, 0)` |
| 远端 100% | 蓝 | `(255, 0, 0)` |
| 无效值 | 品红 | `(255, 0, 255)` |

各色标点之间线性插值并四舍五入为 8 位通道。NaN、正负无穷、零和负深度算无效值。有效但超出显示范围的深度钳位到端点颜色，不算无效；结果分别提供 `valid_pixels`、`invalid_pixels`、`below_range_pixels` 和 `above_range_pixels`。范围与无效色可以通过 `ColorizerConfig` 修改，范围必须满足有限的 `0 < min_depth_m < max_depth_m`。伪彩只能用于显示，不能当作测距输入。

默认资源预算为 1,000,000 像素、8 MiB 输入（包含行填充）和 4 MiB 输出，三个上限分别校验且必须为正。乘法前使用除法检查，拒绝尺寸溢出；只限制像素数量不足以防止巨大的行填充。预算超限抛 `std::length_error`，不合法布局/配置抛 `std::invalid_argument`。`validateDepthImage()` 可在不访问像素内容的情况下先做检查；调用方仍须提供与声明长度相符的真实内存。

简单示例，表示小端 1000 mm 深度：

```cpp
#include "depth_debug_core/depth_colorizer.hpp"

const std::vector<uint8_t> bytes{0xe8, 0x03};
const depth_debug_core::DepthImageView input{
    1, 1, 2, depth_debug_core::DepthEncoding::Uint16Millimeters,
    false, bytes.data(), bytes.size()};
const auto bgr = depth_debug_core::colorizeDepth(input);
```

## 最新帧缓存与生命周期

`LatestFrameBuffer<T>` 存储一个 `std::shared_ptr<const T>` 待处理帧。发布者须保证没有其他可写别名继续修改该对象。

- `publish(frame)` 替换尚未取走的旧帧；不会等待消费者。空指针抛异常；关闭后返回 `false`，不计为接收成功。
- `takeFor(milliseconds)` 等待新帧或关闭，取走后待处理槽为空；零超时可用于轮询。允许范围为 0–24 小时（含端点，`kMaxWait`）；负值和更大的等待时长抛异常，避免标准库将极大时长转换为截止时间时溢出。返回空指针表示超时或关闭，可通过 `stats().closed` 区分。
- `close()` 丢弃尚未取走的帧，唤醒全部等待者，之后不能重新打开。重复调用不重复增加计数。已经由消费者取走的帧仍然有效。
- 关闭顺序必须是 **close → join 所有使用该缓存的线程 → 销毁缓存**。对象析构不能替代线程生命周期管理。

所有状态和计数受同一个互斥锁保护；被替换/丢弃对象在释放锁后析构。`stats()` 提供一致快照，满足：

```text
accepted = taken + overwritten + discarded_on_close + (pending ? 1 : 0)
```

`overwritten` 只统计尚未消费便被新帧替换的帧；`discarded_on_close` 单独统计关闭时丢弃的待处理帧。缓存只保证自身的一个槽有界，不限制消费者自行保存的历史帧数量；编码器和 [HTTP 客户端](MJPEG_SERVER.md)另有独立预算。

缓存不推断源时间、会话或图像有效性，也不隐式启动线程。现有视频适配器与工作线程另行保存源时间戳、接收单调时间、帧序号和代次；显示新鲜度使用单调时间，源时间回退时清除旧输出并隔离上一代结果，见 [视频线程与时间约定](DEPTH_VIDEO.md#线程缓存与时间)。

## 接入边界

现有 `ros_observations.py` 消费 `/camera/depth/image_raw` 与 `/camera/depth/camera_info`，并约定同样的两种深度编码；`prepare_sensor_model.py` 配置了 160×120、5 Hz、0.1–4.5 m 的仿真深度相机。11 月 19 日与 25 日的 VMware 探针已采到 160×120、32FC1、小端、step=640、76,800 字节；发布端 QoS 为 RELIABLE / VOLATILE / depth 5。见[实际采样记录](VALIDATION_2026_11_19.md)。这不证明 RGB 话题可用，配置的 5 Hz 也不是墙钟接收帧率测量。

可选 [GStreamer JPEG 编码器](GSTREAMER_ENCODER.md)、工作线程与 HTTP MJPEG 已由 ROS 视频节点串联。页面通过独立 `/status.json` 更新输入/输出新鲜度、时间及障碍物状态，并显示固定距离色标。[合成集成报告](evidence/2026-11-25-video/video-node-final-20261125/report.json)已验证断流、恢复、源时间回退、非法编码拒绝、HTTP 重连及 JPEG 解码；真实 Gazebo 输入与浏览器中的显示效果仍在验证。
