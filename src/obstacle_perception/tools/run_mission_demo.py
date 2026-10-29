#!/usr/bin/env python3
"""Fixed scripted mission using change_demo.json. No actual patrol/navigation."""
import argparse
import json
from pathlib import Path

from change_detection import Frame
from mission_controller import MissionController
from review_task import Viewpoint


def run_demo(data):
    mission = MissionController('scripted-mission', [
        Viewpoint('preset-view', (0, -1, 0), 0, True, 1, ('obj-0001',))])
    baseline = Frame.from_dict(data['baseline'])
    mission.establish_baseline(baseline, baseline.timestamp_ns)
    commands = []
    for i, raw in enumerate(data['frames']):
        frame = Frame.from_dict(raw)
        commands.extend({'timestamp_ns': frame.timestamp_ns, **c} for c in mission.ingest(frame, frame.timestamp_ns))
        if i == 6:
            mission.finish_patrol(frame.timestamp_ns)
            dispatched = mission.tick(frame.timestamp_ns)
            commands.extend({'timestamp_ns': frame.timestamp_ns, **c} for c in dispatched)
            for command in dispatched:
                if command['command'] == 'navigate':
                    arrival = frame.timestamp_ns + 50_000_000
                    commands.extend({'timestamp_ns': arrival, **c} for c in
                                    mission.navigation_result(command['goal_id'], 'succeeded', arrival))
    if data['frames']:
        mission.tick(data['frames'][-1]['timestamp_ns'])
    return {'schema_version': 1, 'execution': 'scripted_controller_demo', 'commands': commands,
            'mission': mission.report(), 'actual_navigation_distance_m': None,
            'limitations': ['Patrol completion and navigation success are injected.',
                            'Observations are prerecorded; navigation does not generate sensor data.']}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--input', type=Path, required=True, help='change_demo.json')
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    try:
        result = run_demo(json.loads(args.input.read_text(encoding='utf-8')))
        args.output.parent.mkdir(parents=True, exist_ok=True)
        with args.output.open('x', encoding='utf-8') as stream:
            json.dump(result, stream, indent=2, ensure_ascii=False, allow_nan=False)
    except (ValueError, KeyError, TypeError, OSError) as exc:
        parser.exit(2, f'mission demo failed: {exc}\n')
    print(result['mission']['state'], result['mission']['reason'])


if __name__ == '__main__':
    main()
