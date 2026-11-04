#!/usr/bin/env bash
set -e
project_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
source "$project_dir/scripts/ros_environment.sh"
if [[ ! -f "$project_dir/install/setup.bash" ]]; then
    echo "请先在 $project_dir 运行 colcon build。" >&2
    exit 1
fi
source "$project_dir/install/setup.bash"
# VMware 软件渲染也可运行 QML；RViz 使用自身的渲染路径。
export QT_QUICK_BACKEND="${QT_QUICK_BACKEND:-software}"
exec ros2 run obstacle_perception navsense_gui.py "$@"
