import json
from pathlib import Path
import sys
import unittest

PACKAGE = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PACKAGE / 'tools'))
from change_detection import ChangeDetector, Config, Detection, Frame, VisibilityEvidence
from replay_changes import replay


def detection(x=0, category='chair'):
    return Detection(category, (x, 0, 0), f'fixture/{category}/{x}')


class ChangeTests(unittest.TestCase):
    def setUp(self):
        self.detector = ChangeDetector(Frame(0, 'map', True, (detection(),)))
        self.time = 0

    def step(self, detections=(), visibility=None, ok=True, dt=100_000_000):
        self.time += dt
        return self.detector.process(Frame(self.time, 'map', ok, tuple(detections), visibility or {}))

    def test_unchanged_has_no_events(self):
        for _ in range(5):
            result = self.step([detection(.05)])
            self.assertFalse(result['events'])
            self.assertEqual(result['states'][0]['status'], 'unchanged')

    def test_movement_requires_three_frames_and_emits_once(self):
        self.assertFalse(self.step([detection(.5)])['events'])
        self.assertFalse(self.step([detection(.5)])['events'])
        event = self.step([detection(.5)])['events'][0]
        self.assertEqual(event['kind'], 'moved')
        self.assertEqual(event['before'], (0, 0, 0))
        self.assertEqual(event['after'], (.5, 0, 0))
        self.assertEqual([s['timestamp_ns'] for s in event['supporting_observations']],
                         [100_000_000, 200_000_000, 300_000_000])
        self.assertFalse(self.step([detection(.5)])['events'])

    def test_addition_not_a_single_frame_detection(self):
        for _ in range(2):
            self.assertFalse(self.step([detection(), detection(2, 'box')])['events'])
        self.assertEqual(self.step([detection(), detection(2, 'box')])['events'][0]['kind'], 'added')

    def test_missing_candidate_is_discarded(self):
        self.step([detection(2, 'box')])
        self.step()
        self.assertEqual(len(self.detector.records), 1)
        self.assertFalse(self.step([detection(2, 'box')])['events'])

    def test_occlusion_and_unknown_never_remove(self):
        for reason in ('occluded', 'out_of_view', 'invalid_depth', 'unknown'):
            for _ in range(4):
                result = self.step(visibility={'obj-0001': reason})
                self.assertFalse(result['events'])
                self.assertEqual(result['states'][0]['reason'], reason)
        self.assertFalse(self.step()['events'])

    def test_clear_misses_remove_once_and_reappearance_is_confirmed(self):
        for _ in range(2):
            self.assertEqual(self.step(visibility={'obj-0001': 'clear'})['states'][0]['status'],
                             'suspected_missing')
        self.assertEqual(self.step(visibility={'obj-0001': 'clear'})['events'][0]['kind'], 'removed')
        self.assertFalse(self.step(visibility={'obj-0001': 'clear'})['events'])
        for _ in range(2):
            self.assertFalse(self.step([detection()])['events'])
        self.assertEqual(self.step([detection()])['events'][0]['kind'], 'reappeared')

    def test_occlusion_resets_missing_streak(self):
        self.step(visibility={'obj-0001': 'clear'})
        self.step(visibility={'obj-0001': 'clear'})
        self.step(visibility={'obj-0001': 'occluded'})
        self.assertFalse(self.step(visibility={'obj-0001': 'clear'})['events'])

    def test_bad_localization_resets_and_blocks_new_tracks(self):
        self.step([detection(.5)])
        self.step([detection(.5)])
        result = self.step([detection(2, 'box')], ok=False)
        self.assertFalse(result['events'])
        self.assertEqual(len(self.detector.records), 1)
        self.assertFalse(self.step([detection(.5)])['events'])

    def test_gap_resets_confirmation(self):
        self.step([detection(.5)])
        self.step([detection(.5)])
        self.assertFalse(self.step([detection(.5)], dt=2_000_000_000)['events'])

    def test_inconsistent_positions_do_not_confirm_move(self):
        for x in [.4, .8, .4, .8, .4]:
            self.assertFalse(self.step([detection(x)])['events'])

    def test_one_record_two_detections_is_ambiguous(self):
        for _ in range(4):
            result = self.step([detection(.1), detection(.6)], {'obj-0001': 'clear'})
            self.assertFalse(result['events'])
            self.assertEqual(result['states'][0]['reason'], 'ambiguous_association')
            self.assertEqual(len(self.detector.records), 1)

    def test_two_records_one_detection_is_ambiguous(self):
        self.detector = ChangeDetector(Frame(0, 'map', True, (detection(), detection(.8))))
        result = self.step([detection(.4)])
        self.assertEqual([s['reason'] for s in result['states']], ['ambiguous_association'] * 2)

    def test_invalid_frame_does_not_advance_time(self):
        for frame in (Frame(1, 'odom', True), Frame(0, 'map', True),
                      Frame(1, 'map', True, visibility={'bad-id': 'clear'})):
            with self.assertRaises(ValueError):
                self.detector.process(frame)
        self.assertEqual(self.detector.last_timestamp_ns, 0)

    def test_input_validation(self):
        with self.assertRaises(ValueError):
            detection(float('nan'))
        with self.assertRaises(ValueError):
            Frame(1, 'map', 'false')
        with self.assertRaises(ValueError):
            Config(confirmations=0)
        with self.assertRaises(ValueError):
            Config(movement_distance=2)
        with self.assertRaises(ValueError):
            ChangeDetector(Frame(0, 'map', False))

    def test_fixture_expected_events_and_occlusion(self):
        data = json.loads((PACKAGE / 'data/observations/change_demo.json').read_text(encoding='utf-8'))
        result = replay(data)
        self.assertEqual([(e['object_id'], e['kind']) for e in result['events']],
                         [('obj-0001', 'moved'), ('obj-0002', 'added'), ('obj-0001', 'removed')])
        self.assertEqual(result, replay(data))
        for frame in result['results'][6:9]:
            self.assertEqual(frame['states'][0]['reason'], 'occluded')
            self.assertFalse(frame['events'])

    def test_missing_detection_field_is_rejected_but_explicit_empty_is_valid(self):
        data = {'timestamp_ns': 1, 'frame_id': 'map', 'localization_ok': True}
        with self.assertRaisesRegex(ValueError, 'explicit list'):
            Frame.from_dict(data)
        data['detections'] = []
        self.assertEqual(Frame.from_dict(data).detections, ())
        data['detections'] = None
        with self.assertRaises(ValueError):
            Frame.from_dict(data)

    def test_unavailable_inference_resets_confirmation(self):
        self.step(visibility={'obj-0001': 'clear'})
        self.step(visibility={'obj-0001': 'clear'})
        self.time += 100_000_000
        result = self.detector.process(Frame(self.time, 'map', True, (),
                                             {'obj-0001': 'clear'}, detections_valid=False))
        self.assertEqual(result['states'][0]['reason'], 'detections_unavailable')
        self.assertFalse(result['events'])
        self.assertFalse(self.step(visibility={'obj-0001': 'clear'})['events'])
        self.assertFalse(self.step(visibility={'obj-0001': 'clear'})['events'])
        self.assertEqual(self.step(visibility={'obj-0001': 'clear'})['events'][0]['kind'], 'removed')

    def test_unavailable_inference_cannot_supply_detections_or_baseline(self):
        with self.assertRaises(ValueError):
            Frame(1, 'map', True, (detection(),), detections_valid=False)
        with self.assertRaises(ValueError):
            ChangeDetector(Frame(0, 'map', True, detections_valid=False))
        with self.assertRaises(ValueError):
            Frame(1, 'map', True, detections_valid='false')

    def test_duplicate_and_older_evidence_do_not_increase_counter(self):
        for capture in (100, 100, 99, 100):
            result = self.step(visibility={'obj-0001': VisibilityEvidence('clear', 'depth', capture, 'same')})
            self.assertFalse(result['events'])
        self.assertEqual(self.detector.records['obj-0001'].misses, 1)
        self.assertFalse(self.step(visibility={'obj-0001': VisibilityEvidence('clear', 'depth', 101, 'new')})['events'])
        event = self.step(visibility={'obj-0001': VisibilityEvidence('clear', 'depth', 102, 'newer')})['events'][0]
        self.assertEqual([o['visibility_timestamp_ns'] for o in event['supporting_observations']], [100, 101, 102])

    def test_watermark_survives_streak_reset(self):
        evidence = VisibilityEvidence('clear', 'depth', 100, 'capture')
        self.step(visibility={'obj-0001': evidence})
        self.step(ok=False)
        result = self.step(visibility={'obj-0001': evidence})
        self.assertEqual(result['states'][0]['reason'], 'reused_or_out_of_order_visibility')
        self.assertEqual(self.detector.records['obj-0001'].misses, 0)

    def test_repeated_evidence_cannot_keep_an_old_streak_alive(self):
        evidence = VisibilityEvidence('clear', 'depth', 100, 'capture')
        for _ in range(13):
            self.step(visibility={'obj-0001': evidence})
        self.assertFalse(self.step(visibility={'obj-0001': VisibilityEvidence('clear', 'depth', 101, 'new')})['events'])
        self.assertFalse(self.step(visibility={'obj-0001': VisibilityEvidence('clear', 'depth', 102, 'newer')})['events'])

    def test_transient_duplicate_candidates_expire_and_tracking_recovers(self):
        self.detector = ChangeDetector(Frame(0, 'map', True), Config(candidate_ttl_ns=300_000_000))
        self.step([detection(), detection(.5)])
        self.step([detection()])
        self.step([detection()])
        result = self.step([detection()])
        self.assertEqual(sum(s['reason'] == 'candidate_expired' for s in result['states']), 2)
        self.assertEqual(len(self.detector.records), 1)
        self.assertFalse(self.step([detection()])['events'])
        event = self.step([detection()])['events'][0]
        self.assertEqual(event['kind'], 'added')
        self.assertEqual(event['object_id'], 'obj-0003')

    def test_confirmed_ambiguous_records_do_not_expire(self):
        self.detector = ChangeDetector(Frame(0, 'map', True, (detection(), detection(.5))),
                                      Config(candidate_ttl_ns=100_000_000))
        for _ in range(10):
            self.step([detection(.2)])
        self.assertEqual(len(self.detector.records), 2)

    def test_unique_matches_refresh_candidate_lifetime(self):
        self.detector = ChangeDetector(Frame(0, 'map', True),
                                      Config(confirmations=5, candidate_ttl_ns=200_000_000))
        for _ in range(4):
            self.assertFalse(self.step([detection()])['events'])
        self.assertEqual(self.step([detection()])['events'][0]['kind'], 'added')

    def test_visibility_targets_are_detached_immutable_snapshots(self):
        targets = self.detector.visibility_targets()
        with self.assertRaises(AttributeError):
            targets[0].position = (2, 0, 0)
        self.step([detection(.5)])
        self.step([detection(.5)])
        self.step([detection(.5)])
        self.assertEqual(targets[0].position, (0, 0, 0))
        self.assertEqual(self.detector.visibility_targets()[0].position, (.5, 0, 0))


if __name__ == '__main__':
    unittest.main()
