#!/usr/bin/env python3
"""Evaluate saved event reports against separately authored event annotations."""
import argparse
import json
import math
from pathlib import Path

KINDS = ('added', 'moved', 'removed', 'reappeared')


def position(value):
    return (isinstance(value, (list, tuple)) and len(value) == 3 and
            all(type(x) in (float, int) and math.isfinite(x) for x in value))


def validate_event(event, truth=False):
    if event['kind'] not in KINDS:
        raise ValueError('unsupported event kind')
    for key in ('category', 'frame_id'):
        if not isinstance(event[key], str) or not event[key].strip():
            raise ValueError(f'{key} must be nonempty')
    keys = ('onset_ns', 'deadline_ns') if truth else ('timestamp_ns',)
    for key in keys:
        if type(event[key]) is not int or event[key] < 0:
            raise ValueError(f'{key} must be a nonnegative integer')
    if truth and event['deadline_ns'] < event['onset_ns']:
        raise ValueError('deadline must not precede onset')
    for key in ('before', 'after'):
        optional = (event['kind'] == 'added' and key == 'before' or
                    event['kind'] == 'removed' and key == 'after')
        if not (optional and event.get(key) is None) and not position(event.get(key)):
            raise ValueError(f'{key} must be a finite 3D position')


def compatible(prediction, annotation, tolerance_m):
    if any(prediction[k] != annotation[k] for k in ('kind', 'category', 'frame_id')):
        return False
    if not annotation['onset_ns'] <= prediction['timestamp_ns'] <= annotation['deadline_ns']:
        return False
    return all((prediction.get(k) is None and annotation.get(k) is None) or
               (prediction.get(k) is not None and annotation.get(k) is not None and
                math.dist(prediction[k], annotation[k]) <= tolerance_m)
               for k in ('before', 'after'))


def evaluate(report, truth, tolerance_m=0.25):
    if report['schema_version'] != 1 or truth['schema_version'] != 1:
        raise ValueError('unsupported schema version')
    if type(tolerance_m) not in (int, float) or not math.isfinite(tolerance_m) or tolerance_m <= 0:
        raise ValueError('tolerance_m must be finite and positive')
    predicted, expected = report['events'], truth['events']
    for event in predicted:
        validate_event(event)
    for event in expected:
        validate_event(event, truth=True)
    # Maximum-cardinality bipartite matching. No tracker ID assumption and no
    # double counting: one annotation may explain at most one prediction.
    edges = [[j for j, annotation in enumerate(expected) if compatible(p, annotation, tolerance_m)]
             for p in predicted]
    matched = {}

    def augment(i, visited):
        for j in edges[i]:
            if j in visited:
                continue
            visited.add(j)
            if j not in matched or augment(matched[j], visited):
                matched[j] = i
                return True
        return False

    for i in sorted(range(len(predicted)), key=lambda i: (predicted[i]['timestamp_ns'], i)):
        augment(i, set())
    pairs = [{'prediction_index': i, 'annotation_index': j,
              'delay_s': (predicted[i]['timestamp_ns'] - expected[j]['onset_ns']) / 1e9}
             for j, i in sorted(matched.items())]

    def metrics(kind=None):
        pcount = sum(kind is None or e['kind'] == kind for e in predicted)
        gcount = sum(kind is None or e['kind'] == kind for e in expected)
        delays = [p['delay_s'] for p in pairs
                  if kind is None or expected[p['annotation_index']]['kind'] == kind]
        tp = len(delays)
        return {'tp': tp, 'fp': pcount-tp, 'fn': gcount-tp,
                'precision': tp / pcount if pcount else None,
                'recall': tp / gcount if gcount else None,
                'mean_confirmation_delay_s': sum(delays) / tp if tp else None}

    states = [s for r in report['results'] for s in r['states'] if s['status'] != 'discarded']
    uncertain = sum(s['status'] in ('uncertain', 'suspected_missing') for s in states)
    return {'schema_version': 1, 'evaluation_version': 'event-matching-v1',
            'tolerance_m': tolerance_m, 'overall': metrics(),
            'by_kind': {k: metrics(k) for k in KINDS}, 'matches': pairs,
            'unmatched_prediction_indices': sorted(set(range(len(predicted))) - set(matched.values())),
            'unmatched_annotation_indices': sorted(set(range(len(expected))) - set(matched)),
            'uncertainty': {'uncertain_object_frames': uncertain, 'object_frames': len(states),
                            'ratio': uncertain / len(states) if states else None}}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--predictions', required=True, type=Path)
    parser.add_argument('--truth', required=True, type=Path)
    parser.add_argument('--output', required=True, type=Path)
    parser.add_argument('--tolerance', type=float, default=0.25)
    args = parser.parse_args()
    try:
        result = evaluate(json.loads(args.predictions.read_text(encoding='utf-8')),
                          json.loads(args.truth.read_text(encoding='utf-8')), args.tolerance)
        result['prediction_file'] = str(args.predictions)
        result['truth_file'] = str(args.truth)
        args.output.parent.mkdir(parents=True, exist_ok=True)
        with args.output.open('x', encoding='utf-8') as stream:
            json.dump(result, stream, ensure_ascii=False, indent=2, allow_nan=False)
    except (ValueError, KeyError, TypeError, OSError) as exc:
        parser.exit(2, f'evaluation failed: {exc}\n')
    print(json.dumps(result['overall']))


if __name__ == '__main__':
    main()
