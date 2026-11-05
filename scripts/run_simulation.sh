#!/usr/bin/env bash
# Start the laser mapping or known-map inspection simulator.
set -e
project_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
source "$project_dir/scripts/ros_environment.sh"
if [[ ! -f "$project_dir/install/setup.bash" ]]; then
    echo "请先在 $project_dir 运行 colcon build。" >&2
    exit 1
fi
source "$project_dir/install/setup.bash"
if [[ -z "${DISPLAY:-}" ]]; then
    echo "请在 Ubuntu 桌面的图形会话运行仿真；SSH 测试需设置 DISPLAY 和 XAUTHORITY。" >&2
    exit 2
fi
for package in nav2_bringup turtlebot3_gazebo gazebo_ros; do
    if ! ros2 pkg prefix "$package" >/dev/null 2>&1; then
        echo "缺少仿真依赖：$package；请按 docs/SYSTEM_DEMO.md 安装。" >&2
        exit 1
    fi
done
export TURTLEBOT3_MODEL=waffle
source /usr/share/gazebo/setup.sh
export GAZEBO_MODEL_PATH="$(ros2 pkg prefix turtlebot3_gazebo)/share/turtlebot3_gazebo/models:${GAZEBO_MODEL_PATH:-}"
# ROS launch takes the last occurrence of each argument. Select defaults using
# the same rule, and forward the original arguments last to preserve overrides.
slam_mode=False
for arg in "$@"; do
    case "$arg" in slam:=*) slam_mode="${arg#slam:=}" ;; esac
done
if [[ ${slam_mode,,} =~ ^[[:space:]]*(true|1)[[:space:]]*$ ]]; then
    params_file="$project_dir/src/obstacle_perception/config/slam_vm.yaml"
    robot_sdf="$(ros2 pkg prefix --share nav2_bringup)/worlds/waffle.model"
else
    params_file="$(python3 "$project_dir/scripts/prepare_simulation.py")"
    robot_sdf="$(python3 "$project_dir/scripts/prepare_sensor_model.py")"
fi
exec ros2 launch "$project_dir/src/obstacle_perception/launch/system_simulation.launch.py" \
    params_file:="$params_file" robot_sdf:="$robot_sdf" "$@"
