"""Exercise freshness, bounded ROS warning summaries, and mapping session isolation."""
import json
import math
from pathlib import Path
import sys
from types import SimpleNamespace as NS
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'tools'))
from workbench_ros_diagnostics import WorkbenchRosDiagnostics


class FakeNode:
    def __init__(self):
        self.readers = {}

    def create_subscription(self, message_type, topic, callback, qos):
        self.readers[topic] = callback
        return topic

    def destroy_subscription(self, reader):
        del self.readers[reader]


def pose(stamp, yaw=0, linear=0.0, angular=0.0):
    q = NS(x=0.0, y=0.0, z=math.sin(yaw / 2.0), w=math.cos(yaw / 2.0))
    return NS(header=NS(stamp=NS(sec=stamp, nanosec=30), frame_id='odom'), child_frame_id='base_footprint',
              pose=NS(pose=NS(position=NS(x=-1.4, y=0.2), orientation=q)),
              twist=NS(twist=NS(linear=NS(x=linear), angular=NS(z=angular))))


def log(level, text, source='slam_toolbox'):
    return NS(level=level, msg=text, name=source, stamp=NS(sec=4, nanosec=50),
              file='mapping.cpp', function='laserCallback', line=241)


class DiagnosticsTests(unittest.TestCase):
    def setUp(self):
        self.now = 100.0
        modules = {
            'geometry_msgs.msg': NS(PoseWithCovarianceStamped=object),
            'nav_msgs.msg': NS(Odometry=object),
            'rcl_interfaces.msg': NS(Log=object),
            'rclpy.qos': NS(QoSProfile=NS, ReliabilityPolicy=NS(BEST_EFFORT=1), DurabilityPolicy=NS(VOLATILE=1)),
        }
        ros = patch.dict(sys.modules, modules)
        ros.start()
        self.addCleanup(ros.stop)
        self.node = FakeNode()
        self.diag = WorkbenchRosDiagnostics(self.node, clock=lambda: self.now)
        self.diag.start_session()

    def test_reports_real_motion_and_distinguishes_slam_accepted_pose(self):
        self.node.readers['/odom'](pose(4, yaw=0.5, angular=0.45))
        self.node.readers['/pose'](pose(3))
        self.now += 1.0
        snapshot = self.diag.snapshot()
        self.assertEqual(snapshot['odom']['stamp_ns'], 4_000_000_030)
        self.assertEqual(snapshot['odom']['age_s'], 1.0)
        self.assertAlmostEqual(snapshot['odom']['yaw'], 0.5)
        self.assertEqual((snapshot['odom']['linear_x'], snapshot['odom']['angular_z']), (0.0, 0.45))
        self.assertEqual(snapshot['slam_pose']['stamp_ns'], 3_000_000_030)
        self.node.readers['/odom'](pose(5))
        self.assertEqual(self.diag.snapshot()['odom']['angular_z'], 0.0)
        self.assertEqual(self.diag.snapshot()['slam_pose']['count'], 1)
        json.dumps(snapshot, allow_nan=False)

    def test_stale_duplicate_reordered_or_invalid_samples_cannot_prove_a_stop(self):
        self.node.readers['/odom'](pose(4, linear=0.13))
        self.now += 4.0
        for candidate in (pose(4), pose(3), pose(5, yaw=float('nan')), pose(6, linear=float('inf'))):
            self.node.readers['/odom'](candidate)
        odom = self.diag.snapshot()['odom']
        self.assertEqual((odom['count'], odom['duplicates'], odom['out_of_order'], odom['invalid']), (1, 1, 1, 2))
        self.assertEqual(odom['linear_x'], 0.13)
        self.assertFalse(odom['fresh'])
        self.assertEqual(odom['age_s'], 4.0)

    def test_warning_flood_keeps_first_text_and_throttles_repeat_summaries(self):
        callback = self.node.readers['/rosout']
        callback(log(20, 'Starting'))
        callback(log(30, 'Discarded scan at time 10.05'))
        self.assertEqual(len(self.diag.drain_events()), 1)
        for i in range(120):
            callback(log(30, f'Discarded scan at time {i}.1'))
        self.now += 1.0
        self.assertEqual(self.diag.drain_events(), [])
        self.now += 5.0
        repeated, = self.diag.drain_events()
        self.assertEqual(repeated['message'], 'Discarded scan at time 10.05')
        self.assertEqual(repeated['count'], 121)
        self.assertEqual(repeated['source'], 'slam_toolbox')
        self.assertEqual(repeated['line'], 241)
        self.assertEqual(self.diag.snapshot()['rosout']['received'], 121)

    def test_many_unique_warnings_preserve_first_failure_and_limit_gui_work(self):
        callback = self.node.readers['/rosout']
        callback(log(30, 'first warning'))
        callback(log(50, 'driver lost', source='gazebo'))
        for i in range(200):
            callback(log(30, f'warning {i}'))
        rosout = self.diag.snapshot()['rosout']
        self.assertLessEqual(len(rosout['warnings']), 32)
        self.assertGreater(rosout['evicted'], 0)
        self.assertIn('first warning', [e['message'] for e in rosout['warnings']])
        batch = self.diag.drain_events()
        self.assertLessEqual(len(batch), 4)
        self.assertEqual((batch[0]['level'], batch[0]['source']), ('fatal', 'gazebo'))
        self.assertEqual(self.diag.drain_events(), [])

    def test_old_callbacks_do_not_cross_sessions_and_final_snapshot_is_frozen(self):
        old = self.node.readers.copy()
        old['/odom'](pose(1, linear=0.1))
        old['/rosout'](log(40, 'sensor stopped'))
        self.now += 2.0
        self.diag.end_session()
        final = self.diag.snapshot()
        self.assertFalse(final['active'])
        self.assertFalse(final['odom']['fresh'])
        self.assertFalse(self.node.readers)
        self.now += 20.0
        old['/odom'](pose(20))
        self.assertEqual(self.diag.snapshot(), final)
        self.diag.start_session()
        old['/rosout'](log(50, 'late old message'))
        self.assertEqual(self.diag.snapshot()['rosout']['received'], 0)
        self.assertEqual(self.diag.snapshot()['odom']['count'], 0)
        self.assertIsNone(self.diag.snapshot()['odom']['age_s'])
        self.node.readers['/odom'](pose(1))
        self.assertTrue(self.diag.snapshot()['odom']['fresh'])


if __name__ == '__main__':
    unittest.main()
