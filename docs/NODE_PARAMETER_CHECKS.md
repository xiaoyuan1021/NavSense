# 真实 ROS 节点参数检查

`test/check_node_parameters.py` 启动实际编译的 `obstacle_perception_node`，检查 ROS 参数覆盖、构造失败诊断和正常退出。它不使用模拟节点，不发布点云、速度或导航目标，也不启动机器人仿真。

先在 Ubuntu ROS2 Humble 环境完成默认 colcon 构建，并加载环境：

```bash
source scripts/ros_environment.sh
colcon build --executor sequential --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
python3 src/obstacle_perception/test/check_node_parameters.py \
  --executable install/obstacle_perception/lib/obstacle_perception/obstacle_perception_node \
  --domain-id 88 --check-read-only
```

未使用 `--merge-install` 时，上述路径是 colcon 默认安装布局；自定义安装前缀或合并安装时传入实际可执行文件路径。仅 core-only 构建没有 ROS 节点，不能运行此检查。

默认检查只依赖 Python 标准库与可运行的 ROS 节点。`--check-read-only` 额外使用运行环境中已有的 `rclpy` 和 ROS 参数服务；缺少 rclpy 时会明确跳过该项，不自动安装依赖。该脚本不放入纯 Python 离线测试发现流程，也不放入无需 ROS 的核心 CTest。

覆盖内容：

- `roi_min`、`roi_max` 短数组及颠倒的 ROI。
- 负聚类半径、负地面距离阈值。
- 不支持的地面/聚类方法、`input_mode` 和 `thread_count`。
- 负种子、超过 uint32 的种子，以及超过 int32 范围的迭代数、聚类点数和障碍物上限。
- 默认合法算法参数启动后发送 SIGINT，要求正常返回 0。
- 可选真实服务检查：描述 `cluster_tolerance` 的只读属性，读取初值，尝试改成 0.25，确认更新被拒绝且初值保持不变。

每个非法用例要求节点在限时内以正常非零状态退出，日志包含对应字段，且未到达“启动完成”状态。信号崩溃、段错误、abort 和超时均视为失败。合法节点通过启动日志确认就绪后才检查服务或发送 SIGINT；失败时清理仍存活的测试进程。

脚本通过单独的 `ROS_DOMAIN_ID`、每例随机命名空间和 `ROS_LOCALHOST_ONLY=1` 隔离；默认域在 80–99 中选择，也可指定一个未使用的 0–101 域。日志保存在临时目录中，失败内容会包含在测试输出，运行结束后清理。保存验收记录时重定向完整脚本输出，并记录节点二进制来源和 ROS 环境。脚本成功仅证明参数与生命周期检查通过，不代表点云处理或机器人运动验收。
