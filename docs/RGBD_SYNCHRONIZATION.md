# 异步检测、深度与位姿同步

`tools/rgbd_sync.py` 提供 ROS 无关的有界输入同步器。它把异步输入转换成
`rgbd_observations.build_frame` 接受的数据，再交给变化判断或任务运行时。
它不运行检测模型、不做深度对齐，也不执行 tf2 查询或位姿插值。

## 输入约定

三个流分别为 `detections`、`depth`、`pose`。每个输入字典必须包含共同字段：

| 字段 | 含义 |
| --- | --- |
| timestamp_ns | 当前会话统一时钟的采集时间；检测结果必须使用源图像时间，不是推理完成时间 |
| session_id | 采集会话身份；时钟重置或回放循环时新建同步器 |
| camera_id | 同一光学相机的标识 |
| calibration_id | 同一标定版本；标定变更时新建同步器 |
| reference_frame | 所有位姿使用的参考坐标系，如 map |

各流另外要求：

- detections：`image_width`、`image_height`、`model_version`、`detections_valid`、
  `detections_2d`。推理失败必须显式标记无效，不可作为成功的空检测。
- depth：`width`、`height`、`fx`、`fy`、`cx`、`cy`、`depth_m`、`evidence`。
  深度必须已经对齐到检测图像，是以米为单位的光轴 Z。
- pose：`reference_to_camera`（rotation、translation）和 `localization_ok`。
  变换方向是参考系到光学相机，时间必须描述该变换对应的传感器时刻。

同步器校验来源身份、时间和必填字段；数值、图像形状、旋转矩阵、框等完整校验
由后续 `build_frame` 执行。调用者必须处理投影异常，不能将异常替换成空观测。

## 调用

```python
from rgbd_sync import RGBDSynchronizer
from rgbd_observations import build_frame

sync = RGBDSynchronizer(session_id='patrol-1', camera_id='front',
                       calibration_id='calib-v1', reference_frame='map')
# 三路生产者分别调用；packet 由各自适配器按上述格式生成。
accepted = sync.push('depth', depth_packet, received_ns)
# 单消费者周期调用，now_ns 与采集时间使用同一时钟。
raw = sync.pop(now_ns)
if raw is not None:
    frame, projection_report = build_frame(raw, detector.visibility_targets())
    # frame 可提交 MissionRuntime；raw['synchronization'] 需保留在采集诊断中。
```

## 配对及丢弃策略

- 每流默认最多 5 个输入，默认最大年龄 500 ms，三路最大时间跨度 50 ms。
  上限限制的是包数量，不是字节；真实相机还需限制分辨率和输入大小。
- 在当前队列中选择最早可配对的检测，再选择总跨度最小的深度/位姿组合；
  相同跨度按深度、位姿时间排序。不是等待未来数据的全局最优同步。
- 三路时间的最大值减最小值必须在限制内，不能仅分别与检测时间比较。
- 每个包至多消费一次。已选包之前的未选包丢弃并记为 superseded；已消费的
  深度不会用于后续检测，以免积累重复的清空证据。
- 每路重复或倒序输入拒绝；过期、容量溢出、消费及跳过均有计数。队列操作受锁保护，
  入队深拷贝，生产者修改原字典不会改变已排队的数据。
- 缺一路不输出 Frame；外层任务的断流监测处理长期缺失。位姿或推理无效标志
  原样传递，不会因为成功配对就变为有效。

50 ms 是初始配置，不是运动场景下的几何误差保证。真实接入优先查询深度采集时刻的
tf2 位姿；高速运动应收紧跨度并验证定位误差。`build_frame` 的时间门限独立生效。
当前测试使用合成输入，尚未接入相机驱动、ROS message_filters 或真实推理队列。

测试：`python -m unittest discover -s src/obstacle_perception/test -p test_rgbd_sync.py`
