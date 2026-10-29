#!/usr/bin/env python3
"""Run controlled offline ablations, retaining every prediction and metric."""
import argparse
import json
from pathlib import Path

from evaluate_changes import evaluate, KINDS
from replay_changes import replay, MODES


def aggregate(metrics):
    tp, fp, fn = (sum(m[k] for m in metrics) for k in ('tp', 'fp', 'fn'))
    return {'tp': tp, 'fp': fp, 'fn': fn,
            'precision': tp/(tp+fp) if tp+fp else None,
            'recall': tp/(tp+fn) if tp+fn else None,
            'mean_confirmation_delay_s':
                sum(m['mean_confirmation_delay_s'] * m['tp'] for m in metrics if m['tp']) / tp if tp else None}


def compare(cases, tolerance_m=0.25):
    if not cases or len({case['name'] for case in cases}) != len(cases):
        raise ValueError('cases must be nonempty with unique names')
    runs = []
    for case in cases:
        if not isinstance(case['name'], str) or not case['name'].strip():
            raise ValueError('case name must be nonempty')
        modes = {}
        for mode in MODES:
            report = replay(case['observations'], mode)
            modes[mode] = {'report': report, 'metrics': evaluate(report, case['truth'], tolerance_m)}
        runs.append({'name': case['name'], 'modes': modes})
    summaries = {}
    for mode in MODES:
        metrics = [run['modes'][mode]['metrics'] for run in runs]
        uncertain = sum(m['uncertainty']['uncertain_object_frames'] for m in metrics)
        total = sum(m['uncertainty']['object_frames'] for m in metrics)
        overall = aggregate([m['overall'] for m in metrics])
        summaries[mode] = {'overall': overall,
                           'by_kind': {kind: aggregate([m['by_kind'][kind] for m in metrics]) for kind in KINDS},
                           'mean_false_alarms_per_patrol': overall['fp'] / len(runs),
                           'uncertainty': {'uncertain_object_frames': uncertain, 'object_frames': total,
                                           'ratio': uncertain/total if total else None}}
    return {'schema_version': 1, 'experiment': 'synthetic_offline_ablation_v1',
            'tolerance_m': tolerance_m, 'patrol_count': len(runs), 'summary': summaries, 'cases': runs,
            'limitations': ['Scenario regression fixtures, not real-world accuracy estimates.',
                            'All modes share category/distance association and validity gates.',
                            'No active navigation or review execution is measured.']}


def load_cases(manifest_path):
    manifest = json.loads(manifest_path.read_text(encoding='utf-8'))
    if manifest['schema_version'] != 1:
        raise ValueError('unsupported manifest version')
    return [{'name': item['name'],
             'observations': json.loads((manifest_path.parent / item['observations']).read_text(encoding='utf-8')),
             'truth': json.loads((manifest_path.parent / item['truth']).read_text(encoding='utf-8'))}
            for item in manifest['cases']]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--manifest', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--tolerance', type=float, default=.25)
    args = parser.parse_args()
    try:
        result = compare(load_cases(args.manifest), args.tolerance)
        result['manifest'] = str(args.manifest)
        args.output.parent.mkdir(parents=True, exist_ok=True)
        with args.output.open('x', encoding='utf-8') as stream:
            json.dump(result, stream, indent=2, ensure_ascii=False, allow_nan=False)
    except (ValueError, TypeError, KeyError, OSError) as exc:
        parser.exit(2, f'comparison failed: {exc}\n')
    for mode, summary in result['summary'].items():
        print(mode, json.dumps(summary['overall']))


if __name__ == '__main__':
    main()
