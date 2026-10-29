# Obs3D 阶段 0：代码核查与离线数据基础

核查日期：2026-10-29。本文记录本次实际完成的范围，不代表整个阶段 0 已验收。
扩展方向以根目录《Obs3D机器人项目规划.md》为准；SPEC.md 描述旧版点云 MVP，
其中“不做 SLAM、导航、训练”的范围限制不再代表新项目的最终目标。

## 可复用与缺口

| 模块 | 当前代码情况 | 后续工作 |
| --- | --- | --- |
| 滤波、地面分割、聚类、特征 | 已有 C++ 实现与 GTest | 在 ROS/PCL 环境构建，检查真实验收结果 |
| 点云坐标与时间 | 节点按输入时间查 tf，输出保留输入时间；默认 base_link | 跨轮次比较必须增加稳定参考系与定位质量门控 |
| 物体身份 | Obstacle.id 是帧内序号，没有类别和历史 | 新建观测与物体记录接口，不把帧内 id 当历史身份 |
| 合成数据 | 两个静态场景，固定种子 | 本次补充独立导出与测试；后续补变化序列与观测证据 |
| ROS 参数 | 节点只在启动时读参数 | 增加合法性检查和动态更新，或明确重启要求 |
| 算法构建 | 算法源码与 ROS 分层，但 core 构建仍包含 tf 源码 | 后续拆开构建依赖，支持离线 C++ 验证 |
| SLAM、视觉类别、变化判断、导航 | 尚未实现 | 按阶段增加，先做回放验证 |

工作区已有 ground_segmentation.cpp 修改，本次未改动该文件。

## 本次代码改动

- 将生成逻辑提取至 tools/synthetic_scene.py，ROS 发布器和导出器共用。
- 修复 sensor.rpy_deg 被忽略：点云逆变换与静态 tf 使用同一姿态。
- 新增 tools/export_synthetic_replay.py，保存无 pickle 的 NPZ 文件。
- 补齐 Python 运行依赖，将离线回归测试加入 CTest。

## 数据契约 v1

这是一段静态几何合成序列：同一份点云在多个相对时间戳重复，与当前在线发布器一致。
不是 rosbag，不含视觉类别、真实相机视锥、遮挡或 SLAM 轨迹，不能据此验收变化感知。
物体所有侧面都会生成点，ground truth 来自场景配置而非检测输出。

| NPZ 键 | 含义 |
| --- | --- |
| schema_version | 整数 1 |
| points | N×3 float32，传感器坐标，单位米，各帧共用 |
| timestamps_ns | F 个 int64，相对采集时间，从 0 开始，严格递增 |
| frame_id / reference_frame | 传感器系名称 / base_link |
| sensor_xyz | 传感器原点在参考系的位置 |
| sensor_quaternion_xyzw / sensor_rotation | 传感器到参考系的四元数 / 旋转矩阵 |
| scene_json | 完整场景配置，含种子、物体几何真值 |
| numpy_version | 生成时 NumPy 版本，用于复现追溯 |

旋转采用角度制固定轴 roll、pitch、yaw，R = Rz(yaw) Ry(pitch) Rx(roll)。
行向量表达下：sensor = (reference - translation) @ R；reference = sensor @ R.T + translation。
这里的 base_link 是静止合成场景的参考系，不代表移动机器人跨轮次的地图坐标系。

从仓库根目录读取并按时间迭代：

```python
import numpy as np

with np.load('output/basic_replay.npz', allow_pickle=False) as replay:
    assert int(replay['schema_version']) == 1
    for timestamp_ns in replay['timestamps_ns']:
        points_sensor = replay['points']
        points_reference = points_sensor @ replay['sensor_rotation'].T + replay['sensor_xyz']
        # 将 timestamp_ns、frame_id 和点云一起传给后续离线算法。
```

复现承诺是同配置、同 NumPy 版本的数组与元数据一致，不比较 ZIP 容器文件的字节哈希。
导出不会覆盖已有文件。运行命令见 README。

## 验证记录

- Windows 上使用 Python 与 NumPy 2.3.5：8 个 unittest 全部通过。
- 覆盖两个场景重复生成、零旋转兼容、90 度旋转方向、复合姿态往返、
  空场景、非法时间参数、非法姿态与已有文件保护。
- 默认终端 Python 未安装 NumPy；本次使用应用附带的 Python/NumPy 完成测试。
  用户自己的 Python 环境需安装 NumPy；精确复现本次结果使用 2.3.5。
- WSL 启动失败，未执行 colcon build/test、ROS 静态 tf 和 RViz 集成验证。
  这不意味着机器没有安装 WSL/ROS，环境仍需确认。

## 下一步

1. 确认可用 Linux/WSL、ROS/PCL 环境，以及硬件或仿真条件；执行已有 C++ 测试。
2. 准备跨轮次观测格式：时间、稳定参考系、定位质量、类别、位置与证据来源。
3. 建立参考物体记录，再按规划逐项实现关联、多帧确认和可见性判断。

阶段 0 尚缺真实/仿真数据来源确认；不能用本次静态数据替代后续遮挡与消失实验。
