# QML 图形界面

## 在当前虚拟机启动

ROS2 位于 `/opt/ros/humble`，源码位于 `/home/xiaoyuan/projects/navsense`，
项目编译结果位于该目录下的 `install/`。ROS/PCL 的系统包无需重复编译。

默认打开“环境巡检”界面。要同时启动仿真和界面，在 Ubuntu 桌面终端运行：

```bash
cd ~/projects/navsense
bash scripts/run_system.sh
```

如果仿真已经启动，只打开界面：

```bash
bash scripts/run_gui.sh
```

当前虚拟机也已添加应用菜单入口，按 Super 键搜索 `NavSense` 即可打开界面。
修改入口代码后需重新编译安装，桌面入口才会使用新默认界面。

也可加载 `/opt/ros/humble/setup.bash` 和项目 `install/setup.bash` 后执行：

```bash
ros2 run obstacle_perception navsense_gui.py
```

无参数与 `--system` 均打开系统窗口；`--system` 保留兼容现有一键启动脚本。
只打开界面的命令不会自动启动仿真。系统操作流程见 [系统运行说明](SYSTEM_DEMO.md)。

需要原来的合成感知、RViz、评估和变化回放工具时，显式选择：

```bash
bash scripts/run_gui.sh --tools
# 或 ros2 run obstacle_perception navsense_gui.py --tools
```

`--tools` 与 `--system` 不能同时使用。`--smoke-test`、`--replay-smoke-test`
仍运行原来的工具界面检查，不会进入默认系统窗口。

## 巡检主界面

界面顶部显示“准备路线 → 记录现场 → 对比巡检 → 查看结果”，中央是地图，右侧是当前任务与变化发现。

1. 首次演示时，打开右上“设置 → 演示场景”，应用“初始现场”。
2. 点击地图下方“使用示例路线”，或点击“编辑路线”，在地图选点后逐个“加入路线”。
3. 定位与观测就绪后，点击“开始首次记录”。首次记录中的物体不作为变化事件显示。
4. 记录完成后，在“设置 → 演示场景”选择并应用变化，再点击“开始对比巡检”。
5. 结果卡片显示新增、移动、消失等已确认发现；点击卡片可展开平面坐标与证据帧数。“导出”保存本轮进度与结果。

“停止本次任务”会等待真实停止确认；路线到达 2/2 不等于整个任务结束，机器人可能继续复核。失败或中止会保留已确认发现，并标注本轮未完整结束；不会显示为成功或“没有变化”。

“设置 → 路线”包含路线详情、清空、仅导航检查与重新记录；“运行详情”包含诊断、手动导航和出生点定位。主页面不展开这些调试操作。

地图组件复用 Bot_Project 的 QML 交互，并接入真实 ROS 地图、位姿和路径。路线编号、到达状态及变化位置使用实际输入坐标；当前使用已知地图定位，未增加 SLAM 建图或语义识别。

布局可在 1040×720 以上窗口使用。录屏建议 1280×780 或更大尺寸，关闭设置侧栏，让地图、当前任务与结果同时可见。output/preview_navigation_layout.py 仅用于不连接 ROS 的排版检查，窗口明确标注示例数据，不能作为机器人系统运行证据。

## 旧工具面板（--tools）

以下合成演示、回放、功能边界与相关检查说明针对旧工具面板。

1. 点击“启动演示”：启动感知节点与默认合成点云，收到数据后显示实时框、位置和距离。
2. 点击“打开 RViz”：独立窗口显示完整三维点云与障碍物标记。
3. 点击“30 帧评估”：日志显示默认合成场景召回率、误检和质心误差。
4. 点击“停止全部”或关闭窗口：结束本控制台启动的进程，包括 RViz。不会停止其他终端启动的节点。

每个控制台实例使用独立 ROS 话题前缀，输入、障碍物、调试点云和 TF 均隔离；RViz 与评估器使用同一组重映射。CLI 默认话题与 GUI 的话题不同。
两秒未收到数据时，界面清空旧障碍物并显示等待/断流状态；正常的零障碍物帧仍属于实时数据。
俯视图以 base_link 为坐标系，X 向前、Y 向左；障碍物编号只是当前帧序号，不是跨帧跟踪 ID。

## 功能边界

控制台目前完整串联的是“合成点云 → ROS 感知 → 障碍物 → 可视化/评估”。
点击“变化回放”可在独立窗口查看四个已有合成观测场景。支持播放、暂停、单步、重置、切换场景、速度调节和报告导出。
窗口显示当前状态、累计确认事件、中文深度依据及可展开的原始证据。只显示已播放到的事件；内部复用命令行回放算法，数据加载后预计算，界面节奏不改变原始时间戳。
报告保存至 `~/.local/share/navsense/reports/`，文件名唯一，包含 `playback.scene_id/index/total_frames/done`，区分部分进度与完整回放。
RGB-D 同步、参考记录与任务调度仍按各自文档单独运行，尚未接入此界面；
相机、SLAM、Nav2、仿真机器人和模型训练尚未构成完整系统。

## 依赖与构建

QML 使用 Qt Quick Controls 2，Python/PyQt5 后端订阅 ROS 消息并管理进程。
当前 Ubuntu 已安装下列额外依赖；新机器可运行：

```bash
sudo apt install python3-pyqt5 python3-pyqt5.qtquick qml-module-qtquick2 \
  qml-module-qtquick-window2 qml-module-qtquick-controls2 qml-module-qtquick-layouts
source /opt/ros/humble/setup.bash
cd ~/projects/navsense
CMAKE_BUILD_PARALLEL_LEVEL=2 colcon build --executor sequential
```

不需要 Qt Creator 即可运行。界面源文件是 `src/obstacle_perception/qml/Main.qml`，
ROS 桥接与进程管理是 `src/obstacle_perception/tools/navsense_gui.py`。
工作区采用普通安装，修改源文件后需要重新 `colcon build`。

无显示器的集成验证（使用实际 ROS 消息）：

```bash
QT_QPA_PLATFORM=offscreen bash scripts/run_gui.sh --smoke-test
QT_QPA_PLATFORM=offscreen python3 src/obstacle_perception/test/check_gui_runtime.py
python3 src/obstacle_perception/test/check_replay_gui.py
QT_QPA_PLATFORM=offscreen bash scripts/run_gui.sh --replay-smoke-test
```

测试加载实际 QML、重复调用启动检查防重入、采集至少 10 帧且最后检测 3 个障碍物，随后退出并清理子进程。
第二条检查评估、停止、重启及子进程清理。须先加载 ROS 和工作区环境。
在 Ubuntu 桌面终端执行 `bash scripts/run_gui.sh --smoke-test --screenshot /tmp/navsense-gui.png` 可保存实际窗口截图；offscreen 平台不保证支持窗口截图。
截图与进程检查不能替代全部人工交互测试。

设计参考：[Qt Quick Controls 官方入门](https://doc.qt.io/qt-6.12/qtquickcontrols-gettingstarted.html)。本项目使用 Ubuntu 自带 Qt 5.15，不要求升级 Qt 6。

2026-10-31 验证：Ubuntu 图形会话 QML 测试收到超过 100 帧、3 个障碍物，正常退出无残留节点；运行时检查通过启动防重入、评估、停止、重启与退出清理。

2026-11-04：新增 15 项回放/匹配单测，Python 累计 177 项通过。虚拟机验证回放暂停、重置、导出及真实 QML 窗口，默认深度场景 12 帧产生 1 个确认消失事件；无发布者的评估返回 2。评估现在采用一对一匹配，退出 0 只表示收齐请求帧数，不代表达到所有精度验收阈值。

## 录屏建议

实际机器人地图、单点导航、多点巡视和取消流程见 [系统运行说明](SYSTEM_DEMO.md)。地图交互来自 Bot_Project/BotCockpit，现接收真实 ROS 数据；当前使用已有地图定位，不是 SLAM 建图演示。以下仍是独立的合成变化回放录制流程。

录制前关闭额外终端窗口，将回放窗口最大化，选择“遮挡与真实移除（深度证据）”，点击重置并设为慢速。

1. 基线：说明已有一把椅子的历史位置。
2. 第 1–3 帧：停在“不确定 / 更近物体遮挡”，解释测得 1 m 而历史深度为 2 m，不能直接判消失。
3. 第 4–6 帧：历史位置仍有表面，继续保留不确定。
4. 第 7–9 帧：无效深度不累计消失证据。
5. 第 10–12 帧：深度到达 4 m 背景，先疑似消失，连续有效观测后确认。事件与证据同时可见。
6. 切换“不变”场景展示零误报，再展示移动/新增场景与报告导出。

保持“合成观测数据”标识可见。该演示验证算法与证据链，不宣称 SLAM、导航或真实主动复核已经完成。
