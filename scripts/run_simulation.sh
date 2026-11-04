#!/usr/bin/env bash
# Base simulator + localization + Nav2. Mission orchestration is added separately.
set -e
source /opt/ros/humble/setup.bash
for package in nav2_bringup turtlebot3_gazebo gazebo_ros; do
    if ! ros2 pkg prefix "$package" >/dev/null 2>&1; then
        echo "缺少仿真依赖：$package；请按 docs/SYSTEM_DEMO.md 安装。" >&2
        exit 1
    fi
done
export TURTLEBOT3_MODEL=waffle
source /usr/share/gazebo/setup.sh
export GAZEBO_MODEL_PATH="$(ros2 pkg prefix turtlebot3_gazebo)/share/turtlebot3_gazebo/models:${GAZEBO_MODEL_PATH:-}"
exec ros2 launch nav2_bringup tb3_simulation_launch.py headless:=True use_rviz:=False "$@"
