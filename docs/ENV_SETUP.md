# ROS2 Humble + PCL 环境搭建

> 当前使用 VMware Ubuntu 22.04。已完成的安装、编译验证和启动命令见
> [VMWARE_RUN.md](VMWARE_RUN.md)。下面的 WSL 步骤仅作历史参考，当前无需安装 WSL。

> 目标：在 Windows 上得到一个能编译、能跑 rviz2 的 ROS2 环境。全程约 1–2 小时。
> 如果你已有 Ubuntu 物理机/虚拟机，跳到第 3 步。

---

## 1. 装 WSL2 + Ubuntu 22.04

**Windows 11 / Windows 10 20H1 以上**：以**管理员**打开 PowerShell：

```powershell
wsl --install -d Ubuntu-22.04
```

装完重启，首次进入 Ubuntu 会让你设用户名/密码。

检查：

```powershell
wsl -l -v          # 应显示 Ubuntu-22.04，VERSION = 2
```

> 如果 `wsl --install` 报错或版本不是 2，运行 `wsl --set-default-version 2` 后重试。

**更新系统**（在 Ubuntu 里）：

```bash
sudo apt update && sudo apt upgrade -y
sudo apt install -y curl gnupg lsb-release software-properties-common git build-essential
```

---

## 2. 让 rviz2 能显示（关键坑）

rviz2 是图形程序，WSL2 默认没有 X 显示。

### Windows 11（推荐）

WSLg 内置，**什么都不用装**，直接跑 rviz2 就有窗口。

验证：

```bash
sudo apt install -y x11-apps
xeyes        # 应该弹出一双眼睛
```

### Windows 10

需要装 X Server：

1. 下载安装 **VcXsrv**（或 X410、MobaXterm 自带的 X server）
2. 启动 XLaunch，勾选 "Disable access control"
3. 在 Ubuntu 的 `~/.bashrc` 追加：

```bash
export DISPLAY=$(cat /etc/resolv.conf | grep nameserver | awk '{print $2}'):0
export LIBGL_ALWAYS_INDIRECT=1
```

4. `source ~/.bashrc` 后 `xeyes` 验证

> **如果 rviz2 启动卡住/黑屏**：多数是 OpenGL 走软渲染。可以试 `export LIBGL_ALWAYS_SOFTWARE=1`。
> 实在不行：先只用命令行验证话题（`ros2 topic echo`），可视化留到最后再解决——**不要卡在这里。**

---

## 3. 装 ROS2 Humble

```bash
# 3.1 启用 universe 源
sudo add-apt-repository universe -y

# 3.2 添加 ROS2 apt 源
sudo curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key \
  -o /usr/share/keyrings/ros-archive-keyring.gpg

echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] \
http://packages.ros.org/ros2/ubuntu $(. /etc/os-release && echo $UBUNTU_CODENAME) main" \
  | sudo tee /etc/apt/sources.list.d/ros2.list > /dev/null

sudo apt update

# 3.3 安装（desktop 版含 rviz2、demo、教程）
sudo apt install -y ros-humble-desktop ros-dev-tools
```

> 若 `ros.key` 下载失败（网络问题），可从镜像替换 `packages.ros.org` 为国内镜像源，见文末。

**配置环境变量**（追加到 `~/.bashrc`）：

```bash
echo "source /opt/ros/humble/setup.bash" >> ~/.bashrc
source ~/.bashrc
```

**验证 ROS2**：

```bash
# 终端 A
ros2 run demo_nodes_cpp talker
# 终端 B
ros2 run demo_nodes_cpp listener
# 终端 C（图形）
ros2 run rviz2 rviz2
```

三个都能跑 = ROS2 装好了。

---

## 4. 装 PCL、Eigen、colcon

```bash
sudo apt install -y \
  libpcl-dev \
  libeigen3-dev \
  python3-colcon-common-extensions \
  python3-rosdep \
  python3-numpy \
  python3-scipy
```

**验证 PCL**：

```bash
pkg-config --modversion pcl_common        # 应输出 1.12.x
ls /usr/include/pcl-1.12/                 # 头文件存在
```

> PCL 1.12 由 apt 提供，**不要自己编译 PCL**（依赖地狱）。如果 `apt install libpcl-dev` 报依赖冲突，先 `sudo apt --fix-broken install`。

**验证 colcon**：

```bash
colcon version-check
```

---

## 5. 构建本项目

```bash
cd /mnt/d/xiaoyuan/ros2_obstacle_perception          # WSL 里通过 /mnt/d 访问 D 盘
source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-select obstacle_perception_interfaces obstacle_perception
source install/setup.bash
```

**预期结果**：两个包编译通过；当前已实现滤波、地面分割、聚类与障碍物输出。

> **注意**：`/mnt/d` 下编译较慢（跨文件系统 IO）。若嫌慢，可以把仓库复制到 WSL 家目录 `~/obstacle_perception` 编译，代码仍在 D 盘用编辑器改（或用 VS Code + WSL 插件直接在 WSL 里编辑）。

---

## 6. 跑起来

**终端 1**（合成点云）：

```bash
cd /mnt/d/xiaoyuan/ros2_obstacle_perception
source install/setup.bash
ros2 run obstacle_perception synth_cloud_pub.py
```

**终端 2**（感知节点 + rviz）：

```bash
cd /mnt/d/xiaoyuan/ros2_obstacle_perception
source install/setup.bash
ros2 launch obstacle_perception perception.launch.py
```

**终端 3**（验证话题）：

```bash
source install/setup.bash
ros2 topic list
ros2 topic hz /obstacle_perception/output/obstacles
ros2 topic echo /obstacle_perception/output/obstacles --once
```

---

## 7. 常用命令速查

```bash
# 看话题列表 / 类型 / 频率
ros2 topic list
ros2 topic info /topic --verbose        # 看 QoS
ros2 topic hz /topic
ros2 topic echo /topic --once

# 参数
ros2 param list /obstacle_perception
ros2 param get  /obstacle_perception cluster_tolerance
ros2 param set  /obstacle_perception cluster_tolerance 0.25

# tf
ros2 run tf2_tools view_frames          # 生成 frames.pdf
ros2 run tf2_ros tf2_echo base_link camera_link

# 建图外的话题工具
ros2 bag record /obstacle_perception/output/obstacles -o test_bag
ros2 bag play test_bag
```

---

## 8. 排错清单

| 症状 | 原因 | 解决 |
|---|---|---|
| `colcon build` 找不到 `obstacle_perception_interfaces` | 没先 build interfaces | 按顺序 build，或先 build 接口包 |
| `ros2 launch` 找不到 launch 文件 | 没 `source install/setup.bash` | 每个新终端都要 source |
| rviz2 黑屏/卡死 | OpenGL | 见 §2；或先放弃可视化 |
| tf 报 `Lookup would require extrapolation` | 时间戳不同步 | 用 `use_sim_time` 或用 `rospy.Time(0)` 取最新 |
| `libpcl` 链接错误 | CMake 没找到 PCL | 确认 `find_package(PCL REQUIRED)` 与 `${PCL_LIBRARIES}` |
| WSL 内存吃满（编译时） | WSL2 默认吃满内存 | 建 `C:\Users\<你>\.wslconfig` 限制内存 |

`.wslconfig` 示例（放 `C:\Users\你的用户名\.wslconfig`）：

```ini
[wsl2]
memory=8GB
processors=4
swap=2GB
```

---

## 9. 国内镜像（可选，网络慢时用）

如果 `packages.ros.org` 拉不动，在 `~/.bashrc` 或 apt 配置里替换为清华 TUNA 镜像：

```bash
sudo sed -i 's|http://packages.ros.org/ros2/ubuntu|https://mirrors.tuna.tsinghua.edu.cn/ros2/ubuntu|' \
  /etc/apt/sources.list.d/ros2.list
```

清华源说明：`https://mirrors.tuna.tsinghua.edu.cn/help/ros2/`
