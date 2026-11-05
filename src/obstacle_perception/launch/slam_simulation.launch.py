"""TurtleBot3 laser mapping with a manual velocity input and an occupancy map saver."""
from pathlib import Path
import tempfile
import xml.etree.ElementTree as ET


ROBOT_NAME = 'turtlebot3_waffle'
SPAWN_XYZ = ('-2.0', '-0.5', '0.01')


def write_stock_mapping_world(world_path, model_path, destination):
    """Assemble the installed Nav2 world and Waffle without modifying either package asset."""
    tree = ET.parse(world_path)
    world = tree.getroot().find('world')
    robot = ET.parse(model_path).getroot().find('model')
    if world is None or robot is None or robot.get('name') != ROBOT_NAME:
        raise ValueError('Unexpected Nav2 world or Waffle model')
    if world.find(f"model[@name='{ROBOT_NAME}']") is not None:
        raise ValueError('Nav2 world already contains the Waffle')
    pose = robot.find('pose')
    if pose is None:
        pose = ET.SubElement(robot, 'pose')
    pose.clear()
    pose.text = ' '.join((*SPAWN_XYZ, '0', '0', '0'))
    for link in robot.findall('link'):
        for depth in link.findall("sensor[@type='depth']"):
            link.remove(depth)
    world.append(robot)
    tree.write(destination, encoding='utf-8', xml_declaration=True)


def gazebo_actions(context, bringup):
    from launch.actions import ExecuteProcess, LogInfo, OpaqueFunction, RegisterEventHandler, Shutdown
    from launch.event_handlers import OnShutdown
    from launch.substitutions import LaunchConfiguration
    from launch_ros.actions import Node

    world = Path(LaunchConfiguration('world').perform(context))
    model = Path(LaunchConfiguration('robot_sdf').perform(context))
    server = ['gzserver', '-s', 'libgazebo_ros_init.so']
    required = Shutdown(reason='Gazebo server exited')
    if world == bringup / 'worlds/world_only.model' and model == bringup / 'worlds/waffle.model':
        directory = tempfile.TemporaryDirectory(prefix='navsense-slam-')
        generated = Path(directory.name) / 'mapping.world'
        try:
            write_stock_mapping_world(world, model, generated)
        except Exception:
            directory.cleanup()
            raise
        # Keep the unique directory alive until launch shutdown (also finalized on normal process exit).
        cleanup = OpaqueFunction(function=lambda context: directory.cleanup())
        return [
            RegisterEventHandler(OnShutdown(on_shutdown=[cleanup])),
            LogInfo(msg='Loading Waffle directly in the SLAM world at (-2.0, -0.5, 0.01)'),
            ExecuteProcess(cmd=[*server, str(generated)], output='screen', on_exit=required),
        ]
    # Explicit world/model overrides retain Gazebo's factory, including its handling of relative assets.
    return [
        ExecuteProcess(cmd=[*server, '-s', 'libgazebo_ros_factory.so', str(world)],
                       output='screen', on_exit=required),
        Node(package='gazebo_ros', executable='spawn_entity.py', output='screen',
             arguments=['-entity', ROBOT_NAME, '-file', str(model),
                        '-x', SPAWN_XYZ[0], '-y', SPAWN_XYZ[1], '-z', SPAWN_XYZ[2]]),
    ]


def generate_launch_description():
    from ament_index_python.packages import get_package_share_directory
    from launch import LaunchDescription
    from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, OpaqueFunction, Shutdown
    from launch.conditions import IfCondition, UnlessCondition
    from launch.launch_description_sources import PythonLaunchDescriptionSource
    from launch.substitutions import LaunchConfiguration
    from launch_ros.actions import Node
    from launch_ros.parameter_descriptions import ParameterValue

    bringup = Path(get_package_share_directory('nav2_bringup'))
    config = Path(get_package_share_directory('obstacle_perception')) / 'config/slam_vm.yaml'
    description = (bringup / 'urdf/turtlebot3_waffle.urdf').read_text(encoding='utf-8')
    return LaunchDescription([
        DeclareLaunchArgument('headless', default_value='True'),
        DeclareLaunchArgument('use_rviz', default_value='False'),
        DeclareLaunchArgument('world', default_value=str(bringup / 'worlds/world_only.model')),
        DeclareLaunchArgument('robot_sdf', default_value=str(bringup / 'worlds/waffle.model')),
        DeclareLaunchArgument('params_file', default_value=str(config)),
        OpaqueFunction(function=gazebo_actions, args=[bringup]),
        ExecuteProcess(cmd=['gzclient'], condition=UnlessCondition(LaunchConfiguration('headless')),
                       output='screen'),
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'use_sim_time': True, 'robot_description': ParameterValue(description, value_type=str)}]),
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
