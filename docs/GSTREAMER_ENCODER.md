# 可选 GStreamer JPEG 编码器

`depth_debug_core` 增加独立可选库 `depth_debug_gstreamer`，将 BGR8 图像转换为持有独立字节数据的 JPEG。链路固定为：

```text
BgrImage → GstVideoInfo 对齐与行复制
         → appsrc → videoconvert → I420（full-range BT.601）→ jpegenc → appsink
         → JpegFrame
```

本模块不订阅 ROS、不启动 HTTP 服务、不提供浏览器视频。现有深度伪彩与缓存库继续只依赖 C++17 标准库；`DEPTH_DEBUG_WITH_GSTREAMER` 默认关闭，关闭时 CMake 不查找 GStreamer 或 pkg-config。整个独立目录仍由 `COLCON_IGNORE` 排除在 ROS 工作区之外。

## 依赖与构建

编码器要求 GStreamer 1.20 或以上，使用 `gstreamer-1.0`、`gstreamer-app-1.0`、`gstreamer-video-1.0` 开发接口。运行时需要 `appsrc`、`appsink`、`videoconvert`、`jpegenc`；验证 JPEG 的测试额外需要 `jpegdec`。Ubuntu 22.04 需同时安装开发包、运行插件与检查工具：

```bash
sudo apt-get install --no-install-recommends \
  libgstreamer1.0-dev libgstreamer-plugins-base1.0-dev \
  gstreamer1.0-plugins-base gstreamer1.0-plugins-good gstreamer1.0-tools
pkg-config --modversion gstreamer-1.0 gstreamer-app-1.0 gstreamer-video-1.0
gst-inspect-1.0 appsrc
gst-inspect-1.0 appsink
gst-inspect-1.0 videoconvert
gst-inspect-1.0 jpegenc
gst-inspect-1.0 jpegdec
```

在仓库根目录独立构建，默认测试需要本地 GoogleTest：

```bash
cmake -S src/depth_debug_core -B output/depth-gst-build \
  -DCMAKE_BUILD_TYPE=Release -DDEPTH_DEBUG_WITH_GSTREAMER=ON
cmake --build output/depth-gst-build --parallel 2
ctest --test-dir output/depth-gst-build --output-on-failure
```

仅编译时加 `-DBUILD_TESTING=OFF`。纯核心构建可显式传 `-DDEPTH_DEBUG_WITH_GSTREAMER=OFF`，不会链接 GStreamer。

2026-11-25 在现有 VMware Ubuntu 环境完成开发 SDK、编译和实际解码验证：GStreamer core 为 1.20.3，app/video 库为 1.20.1，结果见本文验证范围。已有离线深度转换验证见 [DEPTH_DEBUG_CORE.md](DEPTH_DEBUG_CORE.md)。

## API 与尺寸约定

头文件 `depth_debug_core/gstreamer_jpeg_encoder.hpp` 不暴露 GStreamer 类型：

```cpp
#include "depth_debug_core/gstreamer_jpeg_encoder.hpp"

// 由同一个工作线程创建、使用和关闭，不在 ROS 回调中编码。
depth_debug_core::GstreamerJpegEncoder encoder(160, 120);
// depth_debug_core::BgrImage bgr = ...;  // 必须与实例尺寸一致。
// const auto jpeg = encoder.encode(bgr);
encoder.close();
```

一个实例固定宽高。输入尺寸改变时抛 `std::invalid_argument`，已有实例仍可处理原尺寸；需要新尺寸时关闭并重建。输入 `BgrImage` 可紧密排列，也可带行尾填充，必须满足 `step_bytes >= width * 3` 且 `data.size() == step_bytes * height`。计数等附加字段不参与编码。

不能把紧密 BGR8 的 `width * 3` 当成 GStreamer 默认步长：编码器通过 `gst_video_info_set_format()` 得到 `GstVideoInfo` 的帧大小、平面偏移和步长，逐行复制有效像素并将填充清零。奇数宽度因此不需要调用方手工补齐。[GstVideoInfo 官方 API](https://gstreamer.freedesktop.org/documentation/video/video-info.html)

编码前通过 capsfilter 显式选择 I420，以生成 YCbCr JPEG；颜色范围设为 0–255、矩阵为 BT.601、chroma-site 为 JPEG，避免默认 limited-range I420 被当作 full-range JPEG 解码而发生颜色偏移。该转换不缩放图像，161×121 等奇数尺寸仅由 GStreamer 对内部平面步长和存储高度补齐，JPEG 的逻辑宽高保持不变。JPEG 与 I420 色度采样均有损，不能用输出像素反推原始深度值。

## 资源、等待与故障

| 选项 | 默认值 | 约束 |
| --- | --- | --- |
| `quality` | 90 | 1–100 |
| `max_input_bytes` | 4 MiB | 正数，同时约束调用方输入（含 padding）与 GStreamer 对齐后的输入缓冲 |
| `max_jpeg_bytes` | 4 MiB | 正数，在映射/复制 JPEG 输出前检查 |
| `pull_timeout` | 1000 ms | 大于 0 且不超过 30 秒，拒绝极大时长以避免换算溢出 |

尺寸与字节数在乘法前做除法检查。非法布局或配置抛 `std::invalid_argument`；输入预算超限抛 `std::length_error`，均在推送前拒绝，不影响实例后续处理合法帧。

每次同步调用只推送一帧，再等待对应 JPEG；appsrc 和 appsink 队列各限制为 1 帧。appsrc 关闭阻塞推送并配置旧帧丢弃策略；appsink 采用 1.20 可用的 `max-buffers/drop`，关闭最后一帧保留与 EOS 等待。不依赖较新版本 appsink 才增加的字节队列属性。输出字节上限限制接受并复制到 `JpegFrame` 的数据，不声称能限制 JPEG 插件内部每次临时分配或整个进程 RSS。

等待使用 `gst_app_sink_try_pull_sample()`，每轮最长等待 20 ms，期间检查 bus 的错误/EOS，整体 sample 等待不超过配置期限。超时、bus 错误、异常推送状态、输出预算超限或时间戳不匹配会抛 `std::runtime_error` 并关闭实例，防止后来的调用拿到上一帧延迟输出。错误包含相关元素或失败阶段；没有无限重试。[appsink 超时拉取 API](https://gstreamer.freedesktop.org/documentation/applib/gstappsink.html)、[GstBus API](https://gstreamer.freedesktop.org/documentation/gstreamer/gstbus.html)

`pull_timeout` 限制的是等待样本的时长，不是整个 `encode()` 或 `close()` 的墙钟上限：行复制、编码线程调度、插件状态切换也需要时间。性能验收应单独测量这些操作，不能将配置超时直接作为端到端延迟结论。

## 时间与线程

调用方以一个工作线程串行使用实例，不能并发调用 `encode()`、`close()` 或析构；GStreamer 自己管理链路内部的 streaming thread。公共 API 不另外创建应用线程，也不负责 ROS 回调调度。

`JpegFrame.pts_ns` 是从该编码实例单调时钟起点算起的纳秒数，连续帧严格递增。它不读取 ROS `/clock`，也不接收采集时间作为 PTS。仿真暂停或回退不会使编码 PTS 倒退；若要在界面显示采集时刻、输入年龄或与感知结果配对，后续适配层必须另外携带原始 ROS 时间和接收单调时间。实例重建会建立新的 PTS 起点，跨实例不能直接比较。

## 所有权和关闭

输入像素先复制到编码器自己的 GstBuffer，成功输出再复制到 `JpegFrame.data`；这不是零拷贝。各资源由 RAII 持有，构造中途失败同样清理已创建的图和元素。

| 资源/操作 | 所有权处理 |
| --- | --- |
| `gst_bin_add()` | 成功后元素引用交给 pipeline；失败时本地 RAII 释放 |
| `gst_app_src_set_caps()` | API 复制 caps，调用方随后释放本地 caps |
| `gst_app_src_push_buffer()` | C API 接管 GstBuffer，包含错误返回路径；本地 release 后不再次 unref |
| `gst_app_sink_try_pull_sample()` | 获得的 sample 由本地 RAII unref |
| `gst_sample_get_buffer()` | 只借用 sample 内 buffer，映射期间保持 sample 存活 |
| `gst_buffer_map()` | RAII 保证对应 unmap，随后才释放 buffer/sample |

这些规则对应 [GstBin](https://gstreamer.freedesktop.org/documentation/gstreamer/gstbin.html)、[appsrc](https://gstreamer.freedesktop.org/documentation/applib/gstappsrc.html) 和 [GstSample](https://gstreamer.freedesktop.org/documentation/gstreamer/gstsample.html) 官方 API。

`close()` 幂等，将图切换到 NULL 后释放引用；不等待 EOS 样本排空。关闭后 `isClosed()` 为真，`encode()` 抛 `std::logic_error`。对象析构执行同样清理，不在组件内部调用进程级 `gst_deinit()`，以免破坏其他 GStreamer 使用者。应用应停止提交、等待所属工作线程返回，再由该线程关闭/销毁实例。

## 验证范围

可选 GTest 通过独立 `appsrc → jpegdec → I420 → videoconvert → BGR → appsink` 链实际解码 JPEG，再核对 160×120 和奇数宽高图像的尺寸与颜色近似；解码 caps 不提供预期宽高，尺寸必须来自 JPEG。原有颜色容差为每通道 20，采样避开色块交界。另覆盖输入布局/预算、连续帧 PTS、尺寸变化拒绝、输出预算错误和重复关闭。实际执行需要编码和解码插件同时存在。

目标 VM 的 GStreamer 1.20.3 首次解码测试暴露 `Improper call to JPEG library in state 205`。不使用项目编码器的 `videotestsrc → jpegenc → jpegdec → BGR` 控制链也失败；显式让 jpegdec 输出 I420、再转换为 BGR 的控制链通过。另一个强制 BGR 输入的控制链生成 RGB JPEG，要求 I420 解码输出时协商失败；编码端增加 BGR→I420 转换后，161×121 控制链正常完成。这些结果定位到插件格式路径的兼容问题，不能据此断言原 JPEG 字节损坏。编码器采用上述明确格式，测试仍保留完整解码、逻辑尺寸和原颜色容差检查。

2026-11-25 VMware 实测中，修正后的构建成功，CTest **28/28** 通过、退出码 **0**、总墙钟时间 **1.60 秒**。其中 18 项属于原深度转换与缓存核心，10 项属于可选 JPEG 编码器；160×120、161×121 的实际解码尺寸及每通道颜色容差 20 均通过。1.60 秒是整套测试运行时间，不是单帧编码延迟或视频吞吐率。

当前测试对超时仅验证配置边界拒绝，尚未通过故障注入实际触发 bus 错误或 sample 拉取超时；这两类故障的传播、关闭与恢复行为仍待专项实测。CI 已加入开启 GStreamer 选项的构建与测试步骤，尚未执行远端验证。

下一步才能接 ROS 订阅与 HTTP MJPEG；本模块通过不等同已有浏览器视频、断流提示、慢客户端策略或在线感知开销验收。
