"""obstacle_perception 启动文件：感知节点 +（可选）rviz2。

用法：
  ros2 launch obstacle_perception perception.launch.py
  ros2 launch obstacle_perception perception.launch.py rviz:=false
  ros2 launch obstacle_perception perception.launch.py params_file:=/abs/path/params.yaml
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory('obstacle_perception')

    default_params = os.path.join(pkg_share, 'config', 'params.yaml')
    default_rviz = os.path.join(pkg_share, 'config', 'obstacle_perception.rviz')

    declare_rviz = DeclareLaunchArgument(
        'rviz', default_value='true',
        description='是否同时启动 rviz2')
    declare_params = DeclareLaunchArgument(
        'params_file', default_value=default_params,
        description='参数文件路径')
    declare_sim_time = DeclareLaunchArgument(
        'use_sim_time', default_value='false',
        description='是否使用仿真时间')

    perception_node = Node(
        package='obstacle_perception',
        executable='obstacle_perception_node',
        name='obstacle_perception',
        output='screen',
        parameters=[
            LaunchConfiguration('params_file'),
            {'use_sim_time': LaunchConfiguration('use_sim_time')},
        ],
    )

    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', default_rviz],
        condition=IfCondition(LaunchConfiguration('rviz')),
        output='screen',
    )

    return LaunchDescription([
        declare_rviz,
        declare_params,
        declare_sim_time,
        perception_node,
        rviz_node,
    ])
