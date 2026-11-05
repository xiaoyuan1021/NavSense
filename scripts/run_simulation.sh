#!/usr/bin/env bash
# Start the laser mapping or known-map inspection simulator.
set -e
project_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
if [[ ! -f "$project_dir/install/setup.bash" ]]; then
    echo "请先在 $project_dir 运行 colcon build。" >&2
    exit 1
fi
if [[ "${NAVSENSE_ROS_WORKSPACE:-}" != "$project_dir" ]] || ! command -v ros2 >/dev/null; then
    source "$project_dir/scripts/ros_environment.sh"
    source "$project_dir/install/setup.bash"
fi
if [[ -z "${DISPLAY:-}" ]]; then
    echo "请在 Ubuntu 桌面的图形会话运行仿真；SSH 测试需设置 DISPLAY 和 XAUTHORITY。" >&2
    exit 2
fi
tb3_share="$(python3 -c 'from ament_index_python.packages import get_package_share_directory as share, PackageNotFoundError
import sys
try:
    share("nav2_bringup")
    share("gazebo_ros")
    print(share("turtlebot3_gazebo"))
except PackageNotFoundError as exc:
    sys.exit(f"找不到仿真依赖 {exc}；请按 docs/SYSTEM_DEMO.md 安装。")')"
export TURTLEBOT3_MODEL=waffle
source /usr/share/gazebo/setup.sh
export GAZEBO_MODEL_PATH="$tb3_share/models:${GAZEBO_MODEL_PATH:-}"
# ROS launch takes the last occurrence of each argument. Select defaults using
# the same rule, and forward the original arguments last to preserve overrides.
slam_mode=False
for arg in "$@"; do
    case "$arg" in slam:=*) slam_mode="${arg#slam:=}" ;; esac
done
if [[ ${slam_mode,,} =~ ^[[:space:]]*(true|1)[[:space:]]*$ ]]; then
    params_file="$project_dir/src/obstacle_perception/config/slam_vm.yaml"
    launch_args=()
else
    params_file="$(python3 "$project_dir/scripts/prepare_simulation.py")"
    robot_sdf="$(python3 "$project_dir/scripts/prepare_sensor_model.py")"
    launch_args=(robot_sdf:="$robot_sdf")
fi
exec ros2 launch "$project_dir/src/obstacle_perception/launch/system_simulation.launch.py" \
    params_file:="$params_file" "${launch_args[@]}" "$@"
