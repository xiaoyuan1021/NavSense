#!/usr/bin/env bash
# Source from every NavSense entry point so GUI, simulator and CLI agree.
source /opt/ros/humble/setup.bash
export RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION:-rmw_cyclonedds_cpp}"
if ! ros2 pkg prefix "$RMW_IMPLEMENTATION" >/dev/null 2>&1; then
    echo "缺少 ROS 通信依赖 $RMW_IMPLEMENTATION；请按 docs/SYSTEM_DEMO.md 安装。" >&2
    return 1
fi
