"""Choose one map source and one robot motion owner for the simulator."""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, SetParameter


def generate_launch_description():
    bringup = get_package_share_directory('nav2_bringup')
    upstream = os.path.join(bringup, 'launch', 'tb3_simulation_launch.py')
    mapping = os.path.join(os.path.dirname(__file__), 'slam_simulation.launch.py')
    slam = LaunchConfiguration('slam')
    return LaunchDescription([
        DeclareLaunchArgument('params_file'),
        DeclareLaunchArgument('robot_sdf', default_value=os.path.join(bringup, 'worlds', 'waffle.model')),
        DeclareLaunchArgument('headless', default_value='True'),
        DeclareLaunchArgument('use_rviz', default_value='False'),
        DeclareLaunchArgument('slam', default_value='False',
                              description='Build a live laser map with manual driving'),
        DeclareLaunchArgument('map', default_value=os.path.join(bringup, 'maps', 'turtlebot3_world.yaml'),
                              description='Map YAML for known-map navigation'),
        # Global launch parameters reach both lifecycle manager Nodes; the
        # upstream managers do not load Nav2's params_file. Keep heartbeat on.
        SetParameter(name='bond_timeout', value=15.0),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(upstream), condition=UnlessCondition(slam),
                                 launch_arguments={
            'slam': 'False',
            'map': LaunchConfiguration('map'),
            'params_file': LaunchConfiguration('params_file'),
            'robot_sdf': LaunchConfiguration('robot_sdf'),
            'headless': LaunchConfiguration('headless'),
            'use_rviz': LaunchConfiguration('use_rviz'),
            'use_composition': 'False',
            'use_sim_time': 'True',
        }.items()),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(mapping), condition=IfCondition(slam)),
        Node(package='obstacle_perception', executable='obstacle_perception_node',
             condition=UnlessCondition(slam), name='obstacle_perception', output='screen', parameters=[
                 os.path.join(get_package_share_directory('obstacle_perception'), 'config', 'simulation.yaml')]),
    ])
