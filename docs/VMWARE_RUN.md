# VMware Ubuntu 运行记录

## 环境（2026-10-31）

- Ubuntu 22.04.5，2 核、4 GB 内存，ROS2 Humble Desktop、RViz2、PCL 1.12.1、colcon 已安装。
- 虚拟磁盘从 20 GB 扩至 40 GB；`/dev/sda3` ext4 根分区约 39 GB，扩容后可用约 22 GB。
- 扩容前关机备份：Windows `E:\VMware-backups\Ubuntu22-before-expand-20261031`。
- Ubuntu 项目目录：`/home/xiaoyuan/projects/navsense`。这是 Windows 仓库的部署副本，修改不会自动同步。
- 基础代码版本为 `3f7947b`，附本次 CMake 安装修复。
- ROS/PCL 使用系统二进制包；本次从源码编译的是项目接口包、感知库和节点。

## 编译与测试

在 Ubuntu 终端执行：

```bash
cd ~/projects/navsense
source /opt/ros/humble/setup.bash
CMAKE_BUILD_PARALLEL_LEVEL=2 colcon build --executor sequential --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
colcon test --executor sequential
colcon test-result --verbose
python3 -m unittest discover -s src/obstacle_perception/test -p 'test_*.py'
```

`colcon build` 已将库、节点、头文件与脚本安装至工作区 `install/`，不需要 `sudo make install`。
每个新终端都需要加载 ROS 和工作区的 `setup.bash`。

## 启动合成点云演示

推荐使用 [QML 图形控制台](GUI.md)：在 Ubuntu 桌面终端运行 `bash ~/projects/navsense/scripts/run_gui.sh`，点击“启动演示”。下面保留多终端方式。

Ubuntu 桌面终端 A：

```bash
source /opt/ros/humble/setup.bash
source ~/projects/navsense/install/setup.bash
ros2 launch obstacle_perception perception.launch.py
```

该命令默认启动 RViz；SSH 无图形会话时加 `rviz:=false`。

终端 B：

```bash
source /opt/ros/humble/setup.bash
source ~/projects/navsense/install/setup.bash
ros2 run obstacle_perception synth_cloud_pub.py
```

终端 C 评估：

```bash
source /opt/ros/humble/setup.bash
source ~/projects/navsense/install/setup.bash
ros2 run obstacle_perception eval_accuracy.py --frames 30
```

结束后在 A、B 分别按 Ctrl+C。

## 实测结果与范围

- 两个 ROS 包编译成功；CTest 14 个测试入口全部通过，colcon 汇总 26 条测试结果，无失败。
- Python 单独全量运行 162 项测试通过。上述统计口径有重叠，不能相加。
- 默认合成场景连续 30 帧、3 个真值障碍：平均/最低召回率 100%，平均误检 0，质心平均误差 1.17 cm、最大误差 1.90 cm。
- 此次联调使用 `rviz:=false`；这些结果证明合成点云 ROS 感知链路可运行，不代表实际相机、SLAM、Nav2 或仿真导航已接入。
- 临时诊断日志位于 Ubuntu `/tmp/navsense-build.log`、`/tmp/navsense-test.log`、`/tmp/navsense-python-tests.log`、`/tmp/navsense-eval.log`，重启后可能清除。
