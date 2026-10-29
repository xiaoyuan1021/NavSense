"""Offline regression tests; run with unittest, NumPy and no ROS."""

import copy
import json
from pathlib import Path
import sys
import tempfile
import unittest

import numpy as np

PACKAGE = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PACKAGE / 'tools'))
from export_synthetic_replay import export_replay
from synthetic_scene import generate_points, sensor_pose, world_to_sensor


class SyntheticReplayTests(unittest.TestCase):
    def setUp(self):
        self.scene = json.loads((PACKAGE / 'data/scenes/scene_basic.json').read_text(
            encoding='utf-8'))

    def test_both_scenes_repeat_exactly(self):
        for path in sorted((PACKAGE / 'data/scenes').glob('*.json')):
            with self.subTest(scene=path.name), tempfile.TemporaryDirectory() as tmp:
                scene = json.loads(path.read_text(encoding='utf-8'))
                a, b = Path(tmp) / 'a.npz', Path(tmp) / 'b.npz'
                export_replay(scene, a)
                export_replay(scene, b)
                with np.load(a, allow_pickle=False) as first, np.load(b, allow_pickle=False) as second:
                    for key in first.files:
                        np.testing.assert_array_equal(first[key], second[key])
                    self.assertEqual(first['points'].shape[1], 3)
                    self.assertTrue(np.isfinite(first['points']).all())
                    self.assertEqual(first['timestamps_ns'][-1], 2_900_000_000)
                    self.assertEqual(json.loads(str(first['scene_json'])), scene)

    def test_yaw_direction_and_translation(self):
        scene = {'sensor': {'xyz': [1, 2, 3], 'rpy_deg': [0, 0, 90]}}
        xyz, q, rotation = sensor_pose(scene)
        sensor = world_to_sensor(np.array([[1, 3, 3]]), xyz, rotation)
        np.testing.assert_allclose(sensor, [[1, 0, 0]], atol=1e-14)
        np.testing.assert_allclose(q, [0, 0, 2**-0.5, 2**-0.5])

    def test_export_rotated_points_recover_reference(self):
        scene = copy.deepcopy(self.scene)
        scene['sensor']['rpy_deg'] = [15, -25, 70]
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / 'cloud.npz'
            export_replay(scene, path)
            with np.load(path, allow_pickle=False) as replay:
                recovered = replay['points'] @ replay['sensor_rotation'].T + replay['sensor_xyz']
                expected = generate_points(scene, np.random.default_rng(scene['random_seed']))
                np.testing.assert_allclose(recovered, expected, atol=1e-6)

    def test_zero_rotation_preserves_original_publisher_geometry(self):
        xyz, _, rotation = sensor_pose(self.scene)
        points = generate_points(self.scene, np.random.default_rng(42))
        np.testing.assert_array_equal(world_to_sensor(points, xyz, rotation), points - xyz)

    def test_empty_scene(self):
        scene = {'ground': {'enabled': False}}
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / 'empty.npz'
            export_replay(scene, path, frames=1)
            with np.load(path, allow_pickle=False) as replay:
                self.assertEqual(replay['points'].shape, (0, 3))
                np.testing.assert_array_equal(replay['timestamps_ns'], [0])

    def test_invalid_time_parameters_do_not_create_file(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / 'invalid.npz'
            for kwargs in ({'frames': 0}, {'frames': 1.5}, {'rate_hz': 0},
                           {'rate_hz': float('nan')}, {'rate_hz': 1e12}):
                with self.subTest(kwargs=kwargs), self.assertRaises(ValueError):
                    export_replay(self.scene, path, **kwargs)
                self.assertFalse(path.exists())

    def test_existing_file_is_preserved(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / 'existing.npz'
            path.write_bytes(b'original')
            with self.assertRaises(FileExistsError):
                export_replay(self.scene, path)
            self.assertEqual(path.read_bytes(), b'original')

    def test_invalid_pose(self):
        for sensor in ({'xyz': [1, 2]}, {'rpy_deg': [0, float('nan'), 0]}):
            with self.subTest(sensor=sensor), self.assertRaises(ValueError):
                sensor_pose({'sensor': sensor})


if __name__ == '__main__':
    unittest.main()
