"""Nav2's real TurtleBot3 simulator with finite VM-friendly heartbeat grace."""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, SetParameter


def generate_launch_description():
    upstream = os.path.join(get_package_share_directory('nav2_bringup'), 'launch', 'tb3_simulation_launch.py')
    return LaunchDescription([
        DeclareLaunchArgument('params_file'),
        DeclareLaunchArgument('robot_sdf'),
        DeclareLaunchArgument('headless', default_value='True'),
        DeclareLaunchArgument('use_rviz', default_value='False'),
        # Global launch parameters reach both lifecycle manager Nodes; the
        # upstream managers do not load Nav2's params_file. Keep heartbeat on.
        SetParameter(name='bond_timeout', value=15.0),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(upstream), launch_arguments={
            'params_file': LaunchConfiguration('params_file'),
            'robot_sdf': LaunchConfiguration('robot_sdf'),
            'headless': LaunchConfiguration('headless'),
            'use_rviz': LaunchConfiguration('use_rviz'),
            'use_composition': 'False',
            'use_sim_time': 'True',
        }.items()),
        Node(package='obstacle_perception', executable='obstacle_perception_node',
             name='obstacle_perception', output='screen', parameters=[
                 os.path.join(get_package_share_directory('obstacle_perception'), 'config', 'simulation.yaml')]),
    ])
