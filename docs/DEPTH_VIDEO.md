# C++ 深度调试视频

`depth_debug_video` 是独立 ROS 2 节点：订阅深度图与几何障碍物结果，在浏览器显示深度伪彩、距离色标、帧时间和数据新鲜度。它不发布运动指令，不将 JPEG 回流为测距输入，也不向图像投影三维 ROI 或障碍框。

## 构建与启动

目标环境为现有 VMware Ubuntu 22.04 / ROS 2 Humble。先按 [JPEG 编码器说明](GSTREAMER_ENCODER.md) 安装 GStreamer 开发包及 base/good 运行插件，然后在仓库根目录执行：

```bash
source /opt/ros/humble/setup.bash
colcon build --packages-up-to depth_debug_video --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
ros2 run depth_debug_video depth_debug_video_node
```

相机或既有 Gazebo 仿真需另外启动，节点会等待 `/camera/depth/image_raw`。默认浏览器地址为 `http://127.0.0.1:8080/`，仅监听虚拟机回环地址。在 Windows 查看可先建立 SSH 转发：

```bash
ssh -N -L 18080:127.0.0.1:8080 xiaoyuan@192.168.44.128
```

然后在 Windows 浏览器打开 `http://127.0.0.1:18080/`。账号、地址按实际环境替换。需要绑定虚拟机网卡时显式设置 `-p bind_address:=0.0.0.0`；当前服务用于受控调试网络，没有账户认证或 TLS。

所有项目参数为启动时只读，修改后重启：

| 参数 | 默认值 | 含义 |
| --- | --- | --- |
| `image_topic` | `/camera/depth/image_raw` | 32FC1 米或 16UC1 毫米图像 |
| `obstacle_topic` | `/obstacle_perception/output/obstacles` | 独立几何结果，只用于页面状态 |
| `min_depth_m` / `max_depth_m` | 0.1 / 4.5 | 固定色标范围，超范围有效深度饱和 |
| `jpeg_quality` | 90 | 1–100 |
| `stale_after_ms` | 2000 | 输入或当前输出超过此年龄即显示过期 |
| `bind_address` / `port` | `127.0.0.1` / 8080 | IPv4 地址与端口，0 可选择空闲端口并输出日志 |
| `max_clients` | 4 | 包括 MJPEG、状态请求及未完成请求的总连接数，范围 1–64 |

## 线程、缓存与时间

ROS 回调验证消息布局后，通过别名 `shared_ptr` 保留消息数据的所有权，不执行颜色转换、编码或网络发送。DDS 使用 SensorDataQoS、depth 1；工作线程队列只保留一个待处理帧，处理中的帧另外计数。新帧替换旧待处理帧，`overwritten` 统计这些覆盖。

工作线程独占 GStreamer 实例，负责深度转换与 JPEG 编码。尺寸变化时重建实例；编码错误会记录原因并退避，默认一秒后遇到新帧才重试。HTTP 线程读取不可变的最新输出，每个客户端至多保留一个正在发送的帧，详细限制见 [HTTP 服务](MJPEG_SERVER.md)。

源 ROS 时间、GStreamer PTS 和本机单调时间分别保存。接收时记录单调时间，输入与输出年龄不依赖 `/clock`；仿真暂停后画面仍会过期。源时间回退时递增 `generation`、清除旧输出，并丢弃尚在编码的上一代结果。PTS 由当前编码器生成，不等同源时间。

`/status.json` 使用字符串保存纳秒时间戳，避免浏览器整数精度损失；`rx_fps` 和 `encoded_fps` 是自工作线程创建以来的平均速率。`encode_ms` 是最近一次转换/编码尝试的墙钟耗时，不是浏览器端到端延迟。`output_age_ms` 从该 JPEG 对应输入的接收时刻计算，因此包括排队与编码时间。

障碍物结果保留自身源时间、接收年龄和接收时的视频代次。只有视频为 live、结果尚未过期、代次与当前图像一致且源时间差不超过 100 ms 时，页面标为“与当前图像同步”；否则标为“未同步”。因此即使源时间只回退 50 ms，也不会把上一代障碍物误配给新图像。最近距离来自感知消息的水平距离字段，不从 JPEG 推断。

停止顺序为停止订阅、停止并 join HTTP 线程、关闭输入缓存、join 编码线程后销毁资源。本次合成 ROS/HTTP 检查中，视频节点收到单次 SIGINT 后退出码为 0；这不替代 Gazebo/Nav2 整体退出验收。GStreamer 样本等待期限不限制故障插件内部关闭的墙钟时间，接口未承诺强制终止任意插件。

## 验证与边界

核心、编码器、worker 与 Linux socket 测试可独立运行：

```bash
cmake -S src/depth_debug_core -B build/depth-video \
  -DCMAKE_BUILD_TYPE=Release -DDEPTH_DEBUG_WITH_GSTREAMER=ON \
  -DDEPTH_DEBUG_WITH_HTTP=ON
cmake --build build/depth-video --parallel 2
ctest --test-dir build/depth-video --output-on-failure
```

ROS/HTTP 集成检查使用隔离话题和合成深度，包含暂停、恢复、源时间回退、HTTP 重连与 JPEG 解码；它不启动或操控机器人：

```bash
python3 src/depth_debug_video/test/check_video_node.py \
  --executable "$PWD/install/depth_debug_video/lib/depth_debug_video/depth_debug_video_node" \
  --output-dir output/video-node-check-001
```

输出目录必须不存在。合成检查、Gazebo 图像接入、浏览器显示和完整导航分别记录，不能互相替代。

2026-11-25 已在既有 VMware Ubuntu 完成以下验证：

| 检查 | 结果 | 原始证据 |
| --- | --- | --- |
| 独立视频模块全新构建 | **48/48** 项通过：18 核心、10 编码器、10 工作线程、10 HTTP；CTest 总墙钟 2.72 秒 | [测试日志](evidence/2026-11-25-video/test-video-clean-20261125.log) |
| ROS 视频节点全新构建与安装 | 成功生成并安装 `depth_debug_video_node` | [构建日志](evidence/2026-11-25-video/build-video-node-clean-20261125.log)、[安装日志](evidence/2026-11-25-video/install-video-node-clean-20261125.log) |
| 合成 ROS/HTTP 集成 | **7 项检查全部通过**，单次 SIGINT 后节点退出码为 **0** | [报告](evidence/2026-11-25-video/video-node-final-20261125/report.json) |

7 项检查分别为无输入、实时输入、小幅源时间回退时拒绝上一代障碍物配对、断流、回退后恢复、非法编码拒绝、HTTP 重连与实际 JPEG 解码。报告中的数据来自隔离话题上的合成深度与障碍物消息；不是 Gazebo 画面，也未经过浏览器显示验收。测试总时长和状态快照中的 `encode_ms` 不能作为持续视频吞吐或端到端延迟结论。

对应源码见 [文件哈希清单](evidence/2026-11-25-video/video-source-20261125.txt)。本地完整源码包为 `output/video-current-20261125.tar`，SHA-256 为 `44cdfaae82d981d9572e251f5fa927ca254c10902ad6b7585f97ea397200ec9b`；该忽略目录中的包不是发布产物。

真实 Gazebo 视频接入与浏览器显示仍在验证；在线故障组合、慢客户端长时运行和视频开销尚待验收。既有 Nav2 正常退出仍未通过，见 [退出复测记录](VALIDATION_2026_11_25.md)，不能用视频节点单独退出正常来替代。
