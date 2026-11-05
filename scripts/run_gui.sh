#!/usr/bin/env bash
set -e
project_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
export NAVSENSE_WORKSPACE="$project_dir"
# Capture QML warnings and Python startup failures when launched from the desktop menu.
if [[ $# -eq 0 ]]; then
    state_root="${XDG_STATE_HOME:-$HOME/.local/state}"
    [[ "$state_root" = /* ]] || state_root="$HOME/.local/state"
    if mkdir -p "$state_root/navsense/logs" &&
       NAVSENSE_GUI_LOG="$(mktemp "$state_root/navsense/logs/desktop-XXXXXXXX.log")"; then
        export NAVSENSE_GUI_LOG PYTHONFAULTHANDLER=1
        exec > >(tee -a "$NAVSENSE_GUI_LOG") 2>&1
    fi
fi
source "$project_dir/scripts/ros_environment.sh"
if [[ ! -f "$project_dir/install/setup.bash" ]]; then
    echo "请先在 $project_dir 运行 colcon build。" >&2
    exit 1
fi
source "$project_dir/install/setup.bash"
# A simulator started by this window inherits this exact overlay and its RMW.
export NAVSENSE_ROS_WORKSPACE="$project_dir"
# VMware 软件渲染也可运行 QML；RViz 使用自身的渲染路径。
export QT_QUICK_BACKEND="${QT_QUICK_BACKEND:-software}"
exec ros2 run obstacle_perception navsense_gui.py "$@"
