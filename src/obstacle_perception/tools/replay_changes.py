#!/usr/bin/env python3
"""Replay annotated observations; output JSON contains states and change events."""
import argparse
import json
from dataclasses import asdict, replace
from pathlib import Path

from change_detection import ChangeDetector, Config, Frame
from depth_visibility import DepthView, VisibilityConfig


MODES = ('single_frame', 'multiframe', 'visibility')


def replay(data, mode='visibility'):
    if mode not in MODES:
        raise ValueError('unsupported comparison mode')
    if data['schema_version'] != 1:
        raise ValueError('unsupported schema_version')
    config = Config(**data.get('config', {}))
    if mode == 'single_frame':
        config = replace(config, confirmations=1)
    elif config.confirmations < 2:
        raise ValueError('multiframe and visibility modes require confirmations >= 2')
    detector = ChangeDetector(Frame.from_dict(data['baseline']), config)
    visibility_config = VisibilityConfig(**data.get('visibility_config', {}))
    results = []
    for raw_frame in data['frames']:
        frame_data = dict(raw_frame)
        checks = {}
        if 'depth_view' in raw_frame and 'visibility' in raw_frame:
            raise ValueError('use either depth_view or annotated visibility, not both')
        if mode != 'visibility':
            # Deliberate ablation: every last confirmed position is assumed
            # observable. Never interpret these annotations as sensor evidence.
            frame_data['visibility'] = {
                target.object_id: {'status': 'clear', 'source_id': 'ablation_assumption',
                    'timestamp_ns': raw_frame['timestamp_ns'],
                    'reference': f"ablation:{mode}:{raw_frame['timestamp_ns']}"}
                for target in detector.visibility_targets()}
        elif 'depth_view' in raw_frame:
            if 'visibility' in raw_frame:
                raise ValueError('use either depth_view or annotated visibility, not both')
            view = DepthView(raw_frame['depth_view'], detector.frame_id, visibility_config)
            for target in detector.visibility_targets():
                checks[target.object_id] = view.classify(target.position, raw_frame['timestamp_ns'])
            frame_data['visibility'] = {
                k: {'status': v['status'], 'source_id': 'depth',
                    'timestamp_ns': v['depth_timestamp_ns'], 'reference': v['evidence']}
                for k, v in checks.items()}
        result = detector.process(Frame.from_dict(frame_data))
        if mode == 'visibility' and 'depth_view' in raw_frame:
            result['visibility_checks'] = checks
        results.append(result)
    return {'schema_version': 1, 'source_type': 'synthetic_observations',
            'mode': mode, 'effective_config': asdict(config),
            'visibility_config': asdict(visibility_config),
            'results': results, 'events': [e for result in results for e in result['events']]}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--input', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--mode', choices=MODES, default='visibility')
    args = parser.parse_args()
    try:
        result = replay(json.loads(args.input.read_text(encoding='utf-8')), args.mode)
        args.output.parent.mkdir(parents=True, exist_ok=True)
        with args.output.open('x', encoding='utf-8') as stream:
            json.dump(result, stream, ensure_ascii=False, indent=2, allow_nan=False)
    except (ValueError, KeyError, TypeError, OSError) as exc:
        parser.exit(2, f'replay failed: {exc}\n')
    print(f"{len(result['results'])} frames; {len(result['events'])} events -> {args.output}")


if __name__ == '__main__':
    main()
