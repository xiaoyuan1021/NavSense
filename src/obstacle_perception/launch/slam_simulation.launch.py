"""TurtleBot3 laser mapping with a manual velocity input and an occupancy map saver."""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, Shutdown
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    bringup = Path(get_package_share_directory('nav2_bringup'))
    config = Path(get_package_share_directory('obstacle_perception')) / 'config/slam_vm.yaml'
    description = (bringup / 'urdf/turtlebot3_waffle.urdf').read_text(encoding='utf-8')
    return LaunchDescription([
        DeclareLaunchArgument('headless', default_value='True'),
        DeclareLaunchArgument('use_rviz', default_value='False'),
        DeclareLaunchArgument('world', default_value=str(bringup / 'worlds/world_only.model')),
        DeclareLaunchArgument('robot_sdf', default_value=str(bringup / 'worlds/waffle.model')),
        DeclareLaunchArgument('params_file', default_value=str(config)),
        ExecuteProcess(cmd=['gzserver', '-s', 'libgazebo_ros_init.so', '-s',
                            'libgazebo_ros_factory.so', LaunchConfiguration('world')],
                       output='screen', on_exit=Shutdown(reason='Gazebo server exited')),
        ExecuteProcess(cmd=['gzclient'], condition=UnlessCondition(LaunchConfiguration('headless')),
                       output='screen'),
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'use_sim_time': True, 'robot_description': ParameterValue(description, value_type=str)}]),
        Node(package='gazebo_ros', executable='spawn_entity.py', output='screen',
             arguments=['-entity', 'turtlebot3_waffle', '-file', LaunchConfiguration('robot_sdf'),
                        '-x', '-2.0', '-y', '-0.5', '-z', '0.01']),
        Node(package='obstacle_perception', executable='manual_drive_watchdog.py', output='screen',
             on_exit=Shutdown(reason='Manual drive watchdog exited')),
        # The upstream SLAM-only launch also activates nav2_map_server's saver.
        # tb3_simulation_launch.py with slam:=True would additionally start a velocity controller.
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(bringup / 'launch/slam_launch.py')),
            launch_arguments={'namespace': '', 'params_file': LaunchConfiguration('params_file'),
                              'use_sim_time': 'True',
                              'autostart': 'True', 'use_respawn': 'False'}.items()),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(bringup / 'launch/rviz_launch.py')),
            condition=IfCondition(LaunchConfiguration('use_rviz')),
            launch_arguments={'namespace': '', 'use_namespace': 'False',
                              'rviz_config': str(bringup / 'rviz/nav2_default_view.rviz')}.items()),
    ])
