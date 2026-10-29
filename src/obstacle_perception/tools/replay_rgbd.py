#!/usr/bin/env python3
"""Replay aligned synthetic RGB-D/2D detections through 3D change detection."""
import argparse
import json
from pathlib import Path

from change_detection import ChangeDetector, Config
from depth_visibility import VisibilityConfig
from rgbd_observations import ProjectionConfig, build_frame


def replay_rgbd(data):
    if data['schema_version'] != 1:
        raise ValueError('unsupported RGB-D replay version')
    config = ProjectionConfig(**data.get('projection_config', {}))
    visibility = VisibilityConfig(**data.get('visibility_config', {}))
    baseline, baseline_diagnostics = build_frame(data['baseline'], config=config, visibility_config=visibility)
    detector = ChangeDetector(baseline, Config(**data.get('detector_config', {})))
    results, projections = [], []
    for raw in data['frames']:
        frame, diagnostics = build_frame(raw, detector.visibility_targets(), config, visibility)
        results.append(detector.process(frame))
        projections.append(diagnostics)
    return {'schema_version': 1, 'source_type': 'synthetic_aligned_rgbd',
            'baseline_projection': baseline_diagnostics, 'projections': projections,
            'results': results, 'events': [e for result in results for e in result['events']]}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--input', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    try:
        result = replay_rgbd(json.loads(args.input.read_text(encoding='utf-8')))
        result['input_file'] = str(args.input)
        args.output.parent.mkdir(parents=True, exist_ok=True)
        with args.output.open('x', encoding='utf-8') as stream:
            json.dump(result, stream, ensure_ascii=False, indent=2, allow_nan=False)
    except (ValueError, KeyError, TypeError, OSError) as exc:
        parser.exit(2, f'RGB-D replay failed: {exc}\n')
    print(f"{len(result['results'])} frames; {len(result['events'])} events")


if __name__ == '__main__':
    main()
