"""Step through bundled synthetic observations using the existing replay engine.

This is playback of precomputed, validated results, not a sensor or navigation
adapter. Only the revealed prefix is exposed; the caller controls timing and
pauses by not calling step(). No Qt or ROS imports are needed.
"""
from copy import deepcopy
from dataclasses import asdict
import json
from pathlib import Path

from change_detection import ChangeDetector, Config, Frame
from replay_changes import replay


_SCENES = (
    ('depth_change_demo', '遮挡与真实移除（深度证据）'),
    ('change_demo', '移动、新增与消失（标注证据）'),
    ('temporary_miss', '短暂漏检（保持不确定）'),
    ('unchanged', '物体不变（无变化事件）'),
)


class ChangeReplaySession:
    """A bounded, deterministic playback session for the bundled four scenes.

    index=0 is the curated baseline. Each step reveals exactly one observation
    frame; stepping at the end is a no-op. select() loads atomically so a bad
    scene does not replace the currently visible session. Returned values are
    JSON-compatible independent copies, including event evidence.
    """

    def __init__(self, observations_dir, scene_id='depth_change_demo'):
        self._directory = Path(observations_dir).resolve()
        self.select(scene_id)

    @staticmethod
    def scenes():
        return [{'id': key, 'title': title} for key, title in _SCENES]

    def select(self, scene_id):
        if not isinstance(scene_id, str) or scene_id not in dict(_SCENES):
            raise ValueError('unsupported bundled replay scene')
        path = (self._directory / f'{scene_id}.json').resolve()
        if path.parent != self._directory:
            raise ValueError('replay scene must remain in the observations directory')
        if path.stat().st_size > 5_000_000:
            raise ValueError('bundled replay scene exceeds size limit')
        data = json.loads(path.read_text(encoding='utf-8'))
        if not isinstance(data, dict) or not isinstance(data.get('frames'), list):
            raise ValueError('replay scene requires an explicit frame list')
        if len(data['frames']) > 10_000:
            raise ValueError('bundled replay scene exceeds frame limit')
        # Reuse the CLI's full visibility/classification path. Normalize tuples
        # to lists once so QVariant/JSON callers see the same representation.
        result = json.loads(json.dumps(replay(data), allow_nan=False))
        baseline = Frame.from_dict(data['baseline'])
        detector = ChangeDetector(baseline, Config(**data.get('config', {})))
        reference = detector.export_reference('synthetic-replay', scene_id)
        reference_objects = [dict(object_id=obj.object_id, present=obj.present,
                                  **asdict(obj.detection)) for obj in reference.objects]
        reference_objects = json.loads(json.dumps(reference_objects, allow_nan=False))
        self._scene_id = scene_id
        self._data = data
        self._result = result
        self._initial_reference = reference_objects
        return self.reset()

    def reset(self):
        self._index = 0
        self._reference = {obj['object_id']: deepcopy(obj) for obj in self._initial_reference}
        self._events = []
        return self.snapshot()

    def step(self):
        if self._index < len(self._result['results']):
            result = self._result['results'][self._index]
            self._index += 1
            for event in result['events']:
                self._events.append(event)
                object_id = event['object_id']
                if event['kind'] == 'removed':
                    self._reference[object_id]['present'] = False
                else:
                    self._reference[object_id] = {
                        'object_id': object_id, 'category': event['category'],
                        'position': event['after'], 'present': True,
                        'evidence': event['evidence'], 'confidence': event['observation_confidence'],
                        'model_version': event['model_version'],
                    }
        return self.snapshot()

    def snapshot(self):
        if self._index:
            raw_frame = self._data['frames'][self._index - 1]
            result = self._result['results'][self._index - 1]
        else:
            raw_frame = self._data['baseline']
            result = {
                'states': [dict(object_id=obj['object_id'], category=obj['category'],
                                position=obj['position'], status='reference', reason='curated_baseline')
                           for obj in self._initial_reference],
                'events': [],
            }
        checks = result.get('visibility_checks', {})
        visibility = dict(raw_frame.get('visibility', {}))
        # Preserve the same depth evidence passed into ChangeDetector by replay.
        for object_id, check in checks.items():
            visibility[object_id] = {
                'status': check['status'], 'source_id': 'depth',
                'timestamp_ns': check['depth_timestamp_ns'], 'reference': check['evidence'],
            }
        return deepcopy({
            'scene_id': self._scene_id,
            'title': dict(_SCENES)[self._scene_id],
            'description': self._data.get('description', ''),
            'source_type': 'synthetic_observations',
            'index': self._index, 'total_frames': len(self._data['frames']),
            'done': self._index == len(self._data['frames']),
            'timestamp_ns': raw_frame['timestamp_ns'], 'frame_id': raw_frame['frame_id'],
            'localization_ok': raw_frame['localization_ok'],
            'detections_valid': raw_frame.get('detections_valid', True),
            'observations': raw_frame['detections'],
            'reference_objects': list(self._reference.values()),
            'states': result['states'], 'frame_events': result['events'],
            'events': self._events, 'visibility': visibility, 'visibility_checks': checks,
            'depth_view': raw_frame.get('depth_view'),
            'effective_config': self._result['effective_config'],
        })

    def report(self):
        """Return a replay_changes-compatible report for only the played prefix."""
        return deepcopy({
            key: (value[:self._index] if key == 'results' else self._events if key == 'events' else value)
            for key, value in self._result.items()
        })
