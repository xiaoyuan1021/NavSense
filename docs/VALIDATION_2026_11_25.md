# 2026-11-25 JPEG 编码与退出流程复测

本轮在既有 VMware Ubuntu 环境完成可选 JPEG 编码器的真实编码、解码验证：修复格式协商后，深度核心与编码器 **28/28** 项通过。Gazebo 数据检查再次通过；但 ROS launch 内部仍升级使用 SIGTERM，旧审计脚本将其误记为正常退出。该次生命周期不能判通过，原始记录保留并在本文纠正解释。

## 环境与回归范围

继续使用 VMware Ubuntu 22.04.5 / ROS 2 Humble，验证目录为 `navsense-validation-20261119`。GStreamer core 为 **1.20.3**，app/video 库为 **1.20.1**；插件、开发包及 libjpeg-turbo 版本见 [环境记录](evidence/2026-11-25-jpeg-shutdown/environment-20261125.txt) 和 [CMake 配置日志](evidence/2026-11-25-jpeg-shutdown/configure-depth-gst-20261125.log)。JPEG 变更前后分别保存了 [源码哈希清单](evidence/2026-11-25-jpeg-shutdown/jpeg-before-source-20261125.txt) 与 [修复后清单](evidence/2026-11-25-jpeg-shutdown/jpeg-fixed-source-20261125.txt)，全部归档证据另有 [SHA-256 清单](evidence/2026-11-25-jpeg-shutdown/evidence-sha256.txt)。

| 检查 | 当次结果 | 原始记录 |
| --- | --- | --- |
| ROS 感知包最终回归 | supervisor 修改后 CTest **34/34** 入口通过，总测试墙钟 **52.69 秒** | [最终 ROS 日志](evidence/2026-11-25-jpeg-shutdown/test-ros-final-20261125.log) |
| 可选 JPEG 编码器首次验证 | **28 项中 7 项失败**，均涉及实际解码路径 | [失败日志](evidence/2026-11-25-jpeg-shutdown/test-depth-gst-20261125.log) |
| 修复后的深度核心与 JPEG 编码器 | CTest **28/28** 通过，18 项深度核心 + 10 项编码器；总测试墙钟 **1.60 秒** | [通过日志](evidence/2026-11-25-jpeg-shutdown/test-depth-gst-fixed-20261125.log) |
| Windows Python 回归 | **327 项，317 项通过、10 项平台限定检查跳过，无失败** | [Python 日志](evidence/2026-11-25-jpeg-shutdown/python-regression-20261125-final.log) |
| Linux supervisor 进程策略 | **14/14** 通过，包含 3 项新增真实进程用例 | [进程日志](evidence/2026-11-25-jpeg-shutdown/test-shutdown-20261125.log) |
| 退出日志判定器 | **6/6** 通过 | [判定器日志](evidence/2026-11-25-jpeg-shutdown/test-audit-parser-20261125.log) |

测试入口、单项测试和平台跳过的口径不同，且覆盖重叠，不累加为总数。1.60 秒是整个 CTest 运行时间，不是编码延迟或视频帧率。此前新增传感器探针入口后的 [首次 ROS 34/34 记录](evidence/2026-11-25-jpeg-shutdown/test-ros-20261125.log) 也保留；最终回归覆盖随后修改的 supervisor，相关 [源码哈希](evidence/2026-11-25-jpeg-shutdown/shutdown-source-20261125.txt) 单独归档。

## JPEG 失败定位与修复

第一次构建成功，但独立解码图未得到有效帧，调试日志记录 `Improper call to JPEG library in state 205`。使用不经过项目编码器的 GStreamer 标准元素做对照，`videotestsrc → jpegenc → jpegdec → BGR` 同样失败，改为 `jpegdec → I420 → videoconvert → BGR` 后通过；因此不能仅凭首次失败断言项目产生了损坏的 JPEG。[调试日志](evidence/2026-11-25-jpeg-shutdown/debug-jpeg-20261125.log)、[解码对照](evidence/2026-11-25-jpeg-shutdown/decoder-controls-20261125.log)

另一个强制 BGR 输入的标准编码链在要求 I420 解码输出时协商失败，而编码与解码均显式使用 I420 的奇数尺寸控制链通过。[格式对照](evidence/2026-11-25-jpeg-shutdown/decoder-controls-bgr-20261125.log)

最终编码路径为 `appsrc(BGR) → videoconvert → I420 → jpegenc → appsink`，I420 明确使用 **full-range（0–255）、BT.601 矩阵与 JPEG chroma-site**。独立测试解码为 I420，再转换回 BGR。这样明确编码与解码格式，并避免 limited-range 转换造成的颜色偏移；没有放宽原有每通道 20 的颜色误差容限。

通过用例实际检查了 **160×120、161×121** 的 JPEG 解码尺寸与多个位置的颜色，还覆盖输入行填充、连续帧内容和递增 PTS、尺寸变化拒绝、输入与输出预算、关闭及输出存储所有权。具体接口、依赖和复现命令见 [编码器说明](GSTREAMER_ENCODER.md)。本轮没有对 bus 错误或实际拉取超时进行故障注入；`pull_timeout` 也不是整个编码或插件关闭的墙钟上限。

## 传感器通过，正常退出仍未通过

`sensor-audit-leader-20261125` 在独立 ROS 域中采得 **11 组**点云、深度图、CameraInfo 与障碍物的匹配时间戳，**5 次**采集时刻 map TF 检查，非空障碍物记录 **12 帧**。深度仍为 **160×120、32FC1、小端、step=640、76,800 字节**。探针请求最多 60 秒，在 **16.517 秒**达到条件后返回 0；这不是持续 60 秒的吞吐测量。[传感器报告](evidence/2026-11-25-jpeg-shutdown/sensor-audit-leader-20261125/sensor-report.json)

该次临时启动器首轮只给 ROS launch 主进程发送 SIGINT，由 launch 转发给子节点。所有自有进程最终停止，旧 [lifecycle.json](evidence/2026-11-25-jpeg-shutdown/sensor-audit-leader-20261125/lifecycle.json) 因只统计启动器自身发送的信号，写出了 `graceful_shutdown=true` 和 `exit_code=0`。

但 [simulation.log](evidence/2026-11-25-jpeg-shutdown/sensor-audit-leader-20261125/simulation.log) 明确记录 launch 在子节点收到 SIGINT 后等待 5 秒，随后内部升级到 SIGTERM；`bt_navigator` 以 **-15** 退出，`gzserver` 也收到升级后的 SIGTERM。因此旧 JSON 的“正常退出”结论不成立，不能将所有进程已清理等同于全部正常退出。

原始 JSON 和日志保持不变。[重新判定记录](evidence/2026-11-25-jpeg-shutdown/shutdown-reassessment.json) 从日志识别出 6 条内部升级或异常退出证据，明确给出 `accepted=false`、`graceful_shutdown=false`；[审计脚本快照](evidence/2026-11-25-jpeg-shutdown/run_sensor_probe.py) 同时检查 launch 内部升级、子节点非零退出和整组清理状态。

正式 supervisor 的最小修复改为首轮只通知 launch 主进程、超时后仍清理整个自有进程组。Linux 的 3 项新增真实进程用例检查了单次信号转发、主进程提前退出后的孤儿清理，以及忽略信号后的整组 KILL 升级；所属套件共 14 项通过。验证结束后，针对 `gzserver`、`ros2 launch` 及测试用主/子进程的 [残留检查](evidence/2026-11-25-jpeg-shutdown/remaining-validation-processes-20261125.txt) 未发现匹配项。这证明进程策略的相应分支与当次清理状态，不能替代整条 Gazebo/Nav2 仿真正常退出验收。

## 尚未证明的能力

此次 JPEG 测试输入为离线构造图像，尚无 ROS 图像订阅到编码器的在线适配、HTTP MJPEG 或浏览器视频。未验收慢客户端、输入断流显示或视频对感知的运行开销，也未重跑完整建图、导航或巡检任务。上一轮原始性能与失败记录见 [2026-11-19 实验记录](VALIDATION_2026_11_19.md)。
