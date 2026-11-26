# C++ HTTP MJPEG 调试服务

`depth_debug_core` 的可选 `MjpegServer` 在 Linux 上提供 HTTP 页面、独立状态接口和 multipart JPEG 流。它只依赖 C++17、Threads 与 Linux socket/eventfd，不依赖 ROS 或 GStreamer；生产端负责把已经编码好的 JPEG 和状态交给回调。传输层不会把深度数据当 JPEG，也不承担图像编码或测距。

## 接口与运行边界

头文件为 `depth_debug_core/mjpeg_server.hpp`。构造函数绑定监听端口并启动一个 poll 工作线程；绑定失败立即抛异常。`port()` 返回实际端口，测试可用 `port=0` 自动选取空闲端口。`stop()` 唤醒并 join 工作线程，关闭已接收连接和监听 socket，重复调用安全；析构执行相同清理，没有分离的后台线程。

默认监听 `127.0.0.1:8080`。`bind_address` 必须是 IPv4 字面地址，不执行 DNS 查询；远程访问应明确选择网卡地址或使用 SSH 端口转发。此服务用于受控调试环境，不提供 TLS 或身份认证，不应直接暴露到公网。

```cpp
using namespace depth_debug_core;
MjpegServerOptions options;
options.port = 8080;
MjpegServer server(options,
    [&]() -> std::shared_ptr<const HttpFrame> { return latest_http_frame(); },
    [&]() -> std::string { return current_status_json(); });
// 使用期间保持两个 provider 的所有者存活。
// 先停止服务器，再销毁 provider 所引用的数据。
server.stop();
```

`FrameProvider` 返回 `HttpFrame{sequence, jpeg}`，其中 `jpeg` 为不可变字节数组的共享所有权。序号必须能区分新帧；同一个序号不会对已消费该帧的客户端重复发送。没有当前帧时返回空指针。图像分辨率或源时钟变化由生产端处理；HTTP 不推断时间同步。

`StatusProvider` 返回 UTF-8 JSON，服务只检查长度，不解析或验证 JSON 内容。两个 provider 都在 HTTP 工作线程上执行，必须快速、线程安全且不阻塞，不能在回调中调用 `stop()`。停止和析构由拥有服务器的线程串行调用。网络操作有期限不等于能够中断任意阻塞的 provider。

## 端点与页面

| 请求 | 响应 |
| --- | --- |
| `GET /` | 中文深度调试页、近红远蓝色标、紫红色无效深度说明 |
| `GET /status.json` | 状态 provider 的 JSON，`Cache-Control: no-store`，完成后关闭连接 |
| `GET /stream.mjpg` | `multipart/x-mixed-replace; boundary=navsense-frame`，每帧独立 `Content-Length` 与 `X-Sequence` |
| 其他路径 / 方法 | 404 / 405；服务不接受请求体和分块上传 |

流中的每一部分为 `--navsense-frame\r\n`、`Content-Type: image/jpeg`、长度与序号头、空行、JPEG 原始字节及 `\r\n`。客户端须按二进制长度读取，不能根据 JPEG 内部字节搜索下一部分边界。断开连接结束流；服务不缓存视频历史。

页面每次状态请求完成后等待 500 ms 再轮询，请求自身有 1.5 秒超时。仅在 `state=="live"` 且视频连接已收到图像时取消遮罩；状态断开、输入过期或未收到视频时明确遮住旧画面。图像连接报错后重连。所有来自状态的文字使用 `textContent`，不插入 HTML。

状态适配层使用：`state`、`sequence`、`source_stamp_ns`、`source_age_ms`、`output_age_ms`、`rx_fps`、`encoded_fps`、`min_depth_m`、`max_depth_m`。纳秒时间戳应为十进制字符串，避免 JavaScript 整数精度丢失。色标标签随有限的 min/max 值更新。页面显示原始深度全幅并明确三维 ROI 未投影。

可选 `obstacles` 对象包含 `available`、`synchronized`、`count`、`nearest_horizontal_m`、`stamp_ns`、`age_ms`、`image_delta_ms`。仅 `synchronized===true` 标记与当前图像同步，否则显示未同步；页面不绘制投影框。是否同步及数据是否过期由生产端根据当前图像和结果时间判断。

## 缓冲、慢客户端与关闭

| 限制 | 默认值 / 行为 |
| --- | --- |
| 客户端数 | 4，允许配置 1–64，包含尚未发完请求的连接；超额连接尽力发送 503 后关闭 |
| 请求头总量 | 固定 4096 字节；超限 431；不按持续到达数据刷新期限 |
| 请求完成期限 | 2 秒，配置须大于 0 且不超过 30 秒 |
| 单次响应 / 单帧发送期限 | 2 秒，绝对期限；部分发送不会延期，超时关闭该客户端 |
| JPEG 长度 | 4 MiB，允许配置 1 字节至 64 MiB；非法或超预算图像关闭对应流并计错误 |
| JSON 长度 | 16 KiB，允许配置 1 字节至 1 MiB；超预算或 provider 异常返回 503 |
| socket 发送缓冲 | 请求设置 64 KiB；Linux 内核可能按自身规则调整该值 |
| 每轮每客户端写入 | 最多 64 KiB，随后让其他连接获得处理机会 |

每个流客户端只持有正在发送的一帧，没有帧队列；完成后重新向 provider 获取最新帧。客户端可以跳过未发送的旧序号。最多 `max_clients` 个图像引用仍可分别指向不同帧，因此保留图像的上界是 `max_clients × max_jpeg_bytes`，不能声称所有客户端合计只存一张图。此预算也不包含生产端自身缓存、内核 socket 缓冲和 provider 内部内存。

所有 socket 为非阻塞模式，发送使用 `MSG_NOSIGNAL`；客户端断开不会触发进程级 SIGPIPE。poll 等待最长 50 ms，并由 eventfd 主动唤醒停止。由于 provider 和线程调度不受此数值约束，不能把 50 ms 直接当作整个 `stop()` 的严格墙钟上限。

`stats()` 返回连接接受/拒绝、当前连接、已完成帧、请求超时、发送超时、provider 错误、服务器线程错误和运行状态。计数分别原子读取，是并发诊断快照，不保证跨字段同一时刻的一致性。`frames_sent` 代表完整写入 socket 的帧部分数，不证明浏览器已渲染或测得端到端延迟。

## 验证范围

`test_mjpeg_server.cpp` 使用本机真实 TCP socket 检查响应、multipart 长度与字节、多个客户端、请求限制、慢连接、发送超时、provider 错误以及幂等关闭。传输测试的二进制 fixture 不作为有效 JPEG 证明；实际 JPEG 编解码另由 [编码器测试](GSTREAMER_ENCODER.md)验证。模块测试通过也不替代 ROS 输入、浏览器视觉显示和视频运行开销验收；实际执行结果应随实验记录保留。
