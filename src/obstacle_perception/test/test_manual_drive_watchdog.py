"""Check the independent drive brake against silence, release, and invalid input."""
from pathlib import Path
import sys
from types import SimpleNamespace as NS
import unittest
from unittest.mock import Mock, patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'tools'))
from manual_drive_watchdog import ManualDriveWatchdog


class Twist:
    def __init__(self, linear=0.0, angular=0.0):
        self.linear, self.angular = NS(x=linear), NS(z=angular)


class WatchdogTests(unittest.TestCase):
    def setUp(self):
        self.node = Mock()
        with patch.dict(sys.modules, {
            'geometry_msgs.msg': NS(Twist=Twist),
            'rclpy.clock': NS(Clock=Mock(), ClockType=NS(STEADY_TIME=1)),
        }):
            self.guard = ManualDriveWatchdog(self.node)
        self.published = self.node.create_publisher.return_value.publish

    def velocity(self):
        output = self.published.call_args.args[0]
        return output.linear.x, output.angular.z

    def test_disconnect_brakes_after_half_a_wall_second_without_a_release(self):
        with patch('manual_drive_watchdog.time.monotonic', return_value=4.0):
            self.guard.receive(Twist(0.2, 0.4))
        self.assertEqual(self.velocity(), (0.2, 0.4))
        with patch('manual_drive_watchdog.time.monotonic', return_value=4.4):
            self.guard.check_timeout()
        self.assertEqual(self.published.call_count, 1)
        with patch('manual_drive_watchdog.time.monotonic', return_value=4.5):
            self.guard.check_timeout()
        self.assertEqual(self.velocity(), (0.0, 0.0))

    def test_repeat_extends_deadline_and_release_stops_immediately(self):
        with patch('manual_drive_watchdog.time.monotonic', return_value=0.0):
            self.guard.receive(Twist(0.1))
        with patch('manual_drive_watchdog.time.monotonic', return_value=0.4):
            self.guard.receive(Twist(0.1))
        with patch('manual_drive_watchdog.time.monotonic', return_value=0.6):
            self.guard.check_timeout()
        self.assertEqual(self.velocity(), (0.1, 0.0))
        self.guard.receive(Twist())
        self.assertEqual(self.velocity(), (0.0, 0.0))

    def test_bad_and_out_of_range_commands_cannot_reach_the_drive(self):
        self.guard.receive(Twist(-100.0, 50.0))
        self.assertEqual(self.velocity(), (-0.26, 1.0))
        self.guard.receive(Twist(float('nan'), 0.1))
        self.assertEqual(self.velocity(), (0.0, 0.0))


if __name__ == '__main__':
    unittest.main()
