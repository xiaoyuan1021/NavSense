import copy
import json
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import patch

PACKAGE = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PACKAGE / 'tools'))
from change_detection import ChangeDetector, Detection, Frame
from reference_store import ReferenceMap, save_reference, load_reference


def detector():
    return ChangeDetector(Frame(100, 'map', True, (Detection('chair', (0,0,2), 'ref', .8, 'model-v1'),)))


def restore(reference, **overrides):
    context = dict(map_id='room-v1', frame_id='map', session_id='patrol-2', timestamp_ns=0, localization_ok=True)
    context.update(overrides)
    return ChangeDetector.from_reference(reference, **context)


class ReferenceTests(unittest.TestCase):
    def test_roundtrip_preserves_objects_config_and_evidence(self):
        reference = detector().export_reference('room-v1', 'patrol-1')
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp)/'reference.json'
            save_reference(reference, path)
            loaded = load_reference(path)
            self.assertEqual(reference, loaded)
            new = restore(loaded)
            record = new.records['obj-0001']
            self.assertEqual(record.confidence, .8)
            self.assertEqual(record.model_version, 'model-v1')
            self.assertEqual(record.evidence, 'ref')
            self.assertEqual(new.config, reference.config)

    def test_pending_candidate_not_persisted_and_id_not_reused(self):
        current = detector()
        current.process(Frame(101, 'map', True, (Detection('box', (5,0,0), 'candidate'),)))
        new = restore(current.export_reference('room-v1', 'patrol-1'))
        self.assertEqual(list(new.records), ['obj-0001'])
        for stamp in (1,2,3):
            result = new.process(Frame(stamp, 'map', True, (Detection('box', (5,0,0), 'new'),)))
        self.assertEqual(result['events'][0]['object_id'], 'obj-0003')

    def test_old_miss_streak_is_not_restored(self):
        current = detector()
        for stamp in (101,102):
            current.process(Frame(stamp, 'map', True, visibility={'obj-0001':'clear'}))
        new = restore(current.export_reference('room-v1', 'patrol-1'))
        for stamp in (1,2):
            self.assertFalse(new.process(Frame(stamp, 'map', True, visibility={'obj-0001':'clear'}))['events'])
        event = new.process(Frame(3, 'map', True, visibility={'obj-0001':'clear'}))['events'][0]
        self.assertEqual(event['kind'], 'removed')
        self.assertEqual(event['reference_context']['source_session_id'], 'patrol-1')

    def test_removed_identity_requires_fresh_reappearance_confirmation(self):
        current = detector()
        for stamp in (101,102,103):
            current.process(Frame(stamp, 'map', True, visibility={'obj-0001':'clear'}))
        new = restore(current.export_reference('room-v1', 'patrol-1'))
        self.assertFalse(new.records['obj-0001'].present)
        for stamp in (1,2,3):
            result = new.process(Frame(stamp, 'map', True, (Detection('chair', (0,0,2), 'again'),)))
        self.assertEqual(result['events'][0]['kind'], 'reappeared')
        self.assertEqual(result['events'][0]['object_id'], 'obj-0001')

    def test_map_session_and_localization_are_required(self):
        reference = detector().export_reference('room-v1', 'patrol-1')
        for args in ({'map_id':'room-v2'}, {'frame_id':'odom'}, {'session_id':'patrol-1'},
                     {'localization_ok':False}, {'session_id':''}, {'timestamp_ns':-1}):
            with self.subTest(args=args), self.assertRaises(ValueError):
                restore(reference, **args)

    def test_loaded_reference_cannot_be_silently_relabelled(self):
        new = restore(detector().export_reference('room-v1', 'patrol-1'))
        with self.assertRaises(ValueError):
            new.export_reference('another-room', 'patrol-2')
        self.assertEqual(new.export_reference('room-v1', 'patrol-2').source_session_id, 'patrol-2')

    def test_unknown_schema_duplicate_ids_invalid_next_id_rejected(self):
        original = detector().export_reference('room-v1', 'patrol-1').to_dict()
        variants = [dict(original, schema_version=2), dict(original, schema_version=True),
                    dict(original, next_object_id=1), dict(original, objects=original['objects']*2),
                    dict(original, config={})]
        bad = copy.deepcopy(original)
        bad['objects'][0]['detection']['position'] = [float('nan'),0,0]
        variants.append(bad)
        for data in variants:
            with self.assertRaises(ValueError):
                ReferenceMap.from_dict(data)

    def test_checksum_detects_corruption(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp)/'ref.json'
            save_reference(detector().export_reference('room-v1', 'patrol-1'), path)
            data = json.loads(path.read_text(encoding='utf-8'))
            data['payload']['map_id'] = 'changed'
            path.write_text(json.dumps(data), encoding='utf-8')
            with self.assertRaisesRegex(ValueError, 'checksum'):
                load_reference(path)

    def test_existing_file_never_overwritten(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp)/'ref.json'
            path.write_text('original', encoding='utf-8')
            with self.assertRaises(FileExistsError):
                save_reference(detector().export_reference('room-v1', 'patrol-1'), path)
            self.assertEqual(path.read_text(), 'original')
            self.assertEqual(len(list(Path(tmp).iterdir())), 1)

    def test_failed_publish_leaves_no_partial_file(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp)/'ref.json'
            with patch('reference_store.os.link', side_effect=OSError('publish failed')):
                with self.assertRaises(OSError):
                    save_reference(detector().export_reference('room-v1', 'patrol-1'), path)
            self.assertFalse(path.exists())
            self.assertFalse(list(Path(tmp).iterdir()))

    def test_size_limit_and_duplicate_json_keys(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp)/'ref.json'
            path.write_text('{"payload":{},"payload":{},"sha256":"x"}', encoding='utf-8')
            with self.assertRaisesRegex(ValueError, 'duplicate'):
                load_reference(path)
            with self.assertRaisesRegex(ValueError, 'size limit'):
                load_reference(path, max_bytes=2)

    def test_export_is_detached_from_later_tracker_updates(self):
        current = detector()
        reference = current.export_reference('room-v1', 'patrol-1')
        for stamp in (101,102,103):
            current.process(Frame(stamp, 'map', True, (Detection('chair', (.5,0,2), 'move'),)))
        self.assertEqual(reference.objects[0].detection.position, (0,0,2))
        self.assertEqual(current.records['obj-0001'].position, (.5,0,2))


if __name__ == '__main__':
    unittest.main()
