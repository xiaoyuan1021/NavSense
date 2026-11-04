import json
from pathlib import Path
import sys
import tempfile
import unittest

PACKAGE = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PACKAGE / 'tools'))
from change_replay_session import ChangeReplaySession
from replay_changes import replay


class ChangeReplaySessionTests(unittest.TestCase):
    def setUp(self):
        self.directory = PACKAGE / 'data/observations'

    def test_all_scenes_match_existing_cli_results_without_future_events(self):
        for scene in ChangeReplaySession.scenes():
            with self.subTest(scene=scene['id']):
                data = json.loads((self.directory / f"{scene['id']}.json").read_text(encoding='utf-8'))
                expected = json.loads(json.dumps(replay(data)))
                session = ChangeReplaySession(self.directory, scene['id'])
                self.assertEqual(session.snapshot()['index'], 0)
                self.assertFalse(session.report()['events'])
                self.assertFalse(session.report()['results'])
                events = []
                for index, result in enumerate(expected['results'], 1):
                    snapshot = session.step()
                    events.extend(result['events'])
                    self.assertEqual(snapshot['index'], index)
                    self.assertEqual(snapshot['states'], result['states'])
                    self.assertEqual(snapshot['frame_events'], result['events'])
                    self.assertEqual(snapshot['events'], events)
                    self.assertEqual(session.report()['results'], expected['results'][:index])
                    self.assertEqual(snapshot['observations'], data['frames'][index - 1]['detections'])
                self.assertEqual(session.report(), expected)
                self.assertTrue(snapshot['done'])
                self.assertEqual(session.step(), snapshot)
                json.dumps(snapshot, allow_nan=False)

    def test_occlusion_and_depth_evidence_are_exposed_without_removal(self):
        session = ChangeReplaySession(self.directory)
        snapshot = session.step()
        self.assertEqual(snapshot['states'][0]['status'], 'uncertain')
        self.assertEqual(snapshot['states'][0]['reason'], 'occluded')
        self.assertFalse(snapshot['events'])
        self.assertTrue(snapshot['reference_objects'][0]['present'])
        self.assertEqual(snapshot['visibility']['obj-0001']['source_id'], 'depth')
        self.assertEqual(snapshot['visibility']['obj-0001']['reference'], 'synthetic/depth/1')
        self.assertEqual(snapshot['depth_view']['evidence'], 'synthetic/depth/1')
        while not snapshot['done']:
            snapshot = session.step()
        self.assertEqual(snapshot['events'][0]['kind'], 'removed')
        self.assertEqual(snapshot['events'][0]['timestamp_ns'], 1_200_000_000)
        self.assertFalse(snapshot['reference_objects'][0]['present'])
        self.assertEqual(len(snapshot['events'][0]['supporting_observations']), 3)

    def test_pause_reset_and_snapshot_mutation_do_not_change_session(self):
        session = ChangeReplaySession(self.directory, 'change_demo')
        initial = session.snapshot()
        first = session.step()
        self.assertEqual(session.snapshot(), first)  # no timer or implicit advance
        corrupted = session.snapshot()
        corrupted['reference_objects'][0]['position'][0] = 999
        corrupted['observations'].clear()
        corrupted['effective_config']['confirmations'] = 1
        self.assertEqual(session.snapshot(), first)
        self.assertEqual(session.reset(), initial)
        self.assertEqual(session.step(), first)

    def test_confirmed_reference_moves_only_on_confirmation(self):
        session = ChangeReplaySession(self.directory, 'change_demo')
        first = session.step()
        self.assertEqual(first['reference_objects'][0]['position'], [0, 0, 0])
        session.step()
        confirmed = session.step()
        self.assertEqual(confirmed['reference_objects'][0]['position'], [0.5, 0, 0])
        self.assertEqual(confirmed['frame_events'][0]['kind'], 'moved')
        exported = session.report()
        exported['events'][0]['supporting_observations'].clear()
        self.assertEqual(len(session.report()['events'][0]['supporting_observations']), 3)

    def test_scene_selection_is_whitelisted_and_resets_previous_events(self):
        session = ChangeReplaySession(self.directory, 'change_demo')
        for _ in range(3):
            session.step()
        before = session.snapshot()
        for invalid in ('../change_demo', 'missing', 'change_demo.json', None, []):
            with self.subTest(invalid=invalid), self.assertRaises(ValueError):
                session.select(invalid)
            self.assertEqual(session.snapshot(), before)
        selected = session.select('unchanged')
        self.assertEqual(selected['index'], 0)
        self.assertFalse(selected['events'])
        self.assertEqual(selected['scene_id'], 'unchanged')

    def test_localization_gate_and_failed_load_preserve_evidence_and_state(self):
        data = json.loads((self.directory / 'depth_change_demo.json').read_text(encoding='utf-8'))
        data['frames'][0]['localization_ok'] = False
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / 'depth_change_demo.json'
            path.write_text(json.dumps(data), encoding='utf-8')
            session = ChangeReplaySession(directory)
            snapshot = session.step()
            self.assertFalse(snapshot['localization_ok'])
            self.assertEqual(snapshot['states'][0]['reason'], 'localization_unreliable')
            self.assertFalse(snapshot['events'])
            path.write_text('{}', encoding='utf-8')
            with self.assertRaises(ValueError):
                session.select('depth_change_demo')
            self.assertEqual(session.snapshot(), snapshot)


if __name__ == '__main__':
    unittest.main()
