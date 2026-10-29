#!/usr/bin/env python3
"""Scripted controller demonstration; no robot, simulator or Nav2 execution."""
import argparse
import json
from pathlib import Path

from replay_changes import replay
from review_task import ReviewTask, Viewpoint


def run_demo(data):
    results = replay(data)['results']
    task = ReviewTask('scripted-review', 'obj-0001', data['baseline']['frame_id'],
                      [Viewpoint('preset-view', (0, -1, 0), 0, True, 1, ('obj-0001',))])
    commands = [{'timestamp_ns': 0, **c} for c in task.tick(0)]
    goal = commands[0]['goal_id']
    # Synthetic terminal action response, explicitly NOT measured robot motion.
    arrival = 500_000_000
    commands += [{'timestamp_ns': arrival, **c}
                 for c in task.navigation_result(goal, 'succeeded', arrival)]
    for result in results:
        if result['timestamp_ns'] > arrival:
            commands += [{'timestamp_ns': result['timestamp_ns'], **c}
                         for c in task.observation_result(goal, result, result['timestamp_ns'])]
    return {'schema_version': 1, 'execution': 'scripted_controller_demo',
            'navigation_response': 'injected_success_at_0.5s',
            'commands': commands, 'task': task.report(), 'detector_results': results,
            'actual_navigation_distance_m': None}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--input', type=Path, required=True, help='depth_change_demo.json')
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    try:
        result = run_demo(json.loads(args.input.read_text(encoding='utf-8')))
        args.output.parent.mkdir(parents=True, exist_ok=True)
        with args.output.open('x', encoding='utf-8') as stream:
            json.dump(result, stream, indent=2, ensure_ascii=False, allow_nan=False)
    except (ValueError, KeyError, TypeError, OSError) as exc:
        parser.exit(2, f'review demo failed: {exc}\n')
    print(result['task']['state'], result['task']['reason'])


if __name__ == '__main__':
    main()
