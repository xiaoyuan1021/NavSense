#!/usr/bin/env python3
"""Split change_demo into two synthetic patrol sessions using a saved reference."""
import argparse
import json
from pathlib import Path

from change_detection import ChangeDetector, Frame
from reference_store import save_reference, load_reference


def run_demo(data, reference_path):
    first = ChangeDetector(Frame.from_dict(data['baseline']))
    first_results = [first.process(Frame.from_dict(raw)) for raw in data['frames'][:6]]
    save_reference(first.export_reference('synthetic-room-v1', 'patrol-1'), reference_path)
    second = ChangeDetector.from_reference(load_reference(reference_path), map_id='synthetic-room-v1',
        frame_id=first.frame_id, session_id='patrol-2', timestamp_ns=0, localization_ok=True)
    offset = first.last_timestamp_ns
    second_results = [second.process(Frame.from_dict(dict(raw, timestamp_ns=raw['timestamp_ns']-offset)))
                      for raw in data['frames'][6:]]
    return {'schema_version': 1, 'execution': 'synthetic_two_session_replay',
            'reference_file': str(reference_path), 'first_patrol': first_results, 'second_patrol': second_results,
            'limitations': ['Map identity and relocalization are asserted by fixture, not estimated by SLAM.',
                            'New session timestamps are explicitly rebased; this is not crash recovery.']}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--input', type=Path, required=True, help='change_demo.json')
    parser.add_argument('--reference-output', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    try:
        if args.output.exists():
            raise FileExistsError(args.output)
        result = run_demo(json.loads(args.input.read_text(encoding='utf-8')), args.reference_output)
        args.output.parent.mkdir(parents=True, exist_ok=True)
        with args.output.open('x', encoding='utf-8') as stream:
            json.dump(result, stream, ensure_ascii=False, indent=2, allow_nan=False)
    except (ValueError, KeyError, TypeError, OSError) as exc:
        parser.exit(2, f'reference demo failed: {exc}\n')
    print('Saved reference and replayed second session')


if __name__ == '__main__':
    main()
