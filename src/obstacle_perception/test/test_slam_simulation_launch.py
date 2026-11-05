"""Check the stock-model launch optimization without Gazebo or the ROS Python modules."""
import importlib.util
from pathlib import Path
import sys
import tempfile
from types import SimpleNamespace as NS
import unittest
from unittest.mock import patch
import xml.etree.ElementTree as ET


script = Path(__file__).resolve().parents[1] / 'launch/slam_simulation.launch.py'
spec = importlib.util.spec_from_file_location('slam_simulation_launch', script)
mapping = importlib.util.module_from_spec(spec)
spec.loader.exec_module(mapping)


class StockLaunchTests(unittest.TestCase):
    def setUp(self):
        tempdir = tempfile.TemporaryDirectory()
        self.addCleanup(tempdir.cleanup)
        self.bringup = Path(tempdir.name)
        worlds = self.bringup / 'worlds'
        worlds.mkdir()
        self.world = worlds / 'world_only.model'
        self.robot = worlds / 'waffle.model'
        self.world.write_text('<sdf version="1.6"><world name="test"><include><uri>model://sun</uri>'
                              '</include><physics type="ode"><max_step_size>0.001</max_step_size>'
                              '</physics></world></sdf>', encoding='utf-8')
        self.robot.write_text('<sdf version="1.6"><model name="turtlebot3_waffle"><pose>0 0 0 0 0 0</pose>'
                              '<link name="camera"><inertial><mass>0.035</mass></inertial><collision name="camera"/>'
                              '<sensor name="camera" type="depth"><plugin filename="libgazebo_ros_camera.so"/>'
                              '</sensor></link><link name="lidar"><sensor type="ray"><samples>360</samples>'
                              '</sensor></link><link name="imu"><sensor type="imu"/></link>'
                              '<plugin name="drive" filename="libgazebo_ros_diff_drive.so"/></model></sdf>',
                              encoding='utf-8')

    def actions(self, world=None, robot=None):
        config = {'world': str(world or self.world), 'robot_sdf': str(robot or self.robot)}
        # Capture public launch action arguments; subscriptions/plugins are exercised on the VM.
        constructors = NS(ExecuteProcess=NS, LogInfo=NS, OpaqueFunction=NS, Shutdown=NS,
                          RegisterEventHandler=lambda handler: NS(handler=handler))
        modules = {'launch.actions': constructors, 'launch.event_handlers': NS(OnShutdown=NS),
                   'launch.substitutions': NS(LaunchConfiguration=lambda name: NS(perform=lambda ctx: ctx[name])),
                   'launch_ros.actions': NS(Node=NS)}
        with patch.dict(sys.modules, modules):
            return mapping.gazebo_actions(config, self.bringup)

    def test_stock_world_preserves_robot_and_laser_and_is_cleaned_per_launch(self):
        before = self.world.read_bytes(), self.robot.read_bytes()
        first, second = self.actions(), self.actions()
        for actions in (first, second):
            self.addCleanup(actions[0].handler.on_shutdown[0].function, None)
        world_files = []
        for actions in (first, second):
            server, = [action for action in actions if hasattr(action, 'cmd')]
            generated = Path(server.cmd[-1])
            world_files.append(generated)
            self.assertNotIn('libgazebo_ros_factory.so', server.cmd)
            self.assertFalse(any(hasattr(action, 'executable') for action in actions))
            world = ET.parse(generated).getroot().find('world')
            self.assertEqual(world.findtext('include/uri'), 'model://sun')
            self.assertEqual(world.findtext('physics/max_step_size'), '0.001')
            robot = world.find("model[@name='turtlebot3_waffle']")
            self.assertEqual(robot.findtext('pose'), '-2.0 -0.5 0.01 0 0 0')
            self.assertIsNone(robot.find(".//sensor[@type='depth']"))
            self.assertEqual(robot.findtext("link[@name='camera']/inertial/mass"), '0.035')
            self.assertIsNotNone(robot.find("link[@name='camera']/collision"))
            source = ET.parse(self.robot).getroot().find('model')
            for name in ('lidar', 'imu'):
                xpath = f"link[@name='{name}']"
                self.assertEqual(ET.tostring(robot.find(xpath)), ET.tostring(source.find(xpath)))
            self.assertIsNotNone(robot.find("plugin[@filename='libgazebo_ros_diff_drive.so']"))
        self.assertNotEqual(*world_files)
        first[0].handler.on_shutdown[0].function(None)
        self.assertFalse(world_files[0].exists())
        self.assertTrue(world_files[1].is_file())
        self.assertEqual(before, (self.world.read_bytes(), self.robot.read_bytes()))

    def test_custom_world_or_model_uses_original_factory_and_spawn_pose(self):
        for world, model in ((self.bringup / 'other.world', self.robot), (self.world, self.bringup / 'other.sdf')):
            with self.subTest(world=world, model=model):
                server, spawn = self.actions(world, model)
                self.assertEqual(server.cmd[-1], str(world))
                self.assertIn('libgazebo_ros_factory.so', server.cmd)
                self.assertEqual(spawn.executable, 'spawn_entity.py')
                self.assertEqual(spawn.arguments, ['-entity', 'turtlebot3_waffle', '-file', str(model),
                                                   '-x', '-2.0', '-y', '-0.5', '-z', '0.01'])


if __name__ == '__main__':
    unittest.main()
