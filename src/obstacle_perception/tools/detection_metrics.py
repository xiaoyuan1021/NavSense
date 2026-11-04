"""Dependency-free, one-to-one matching for synthetic obstacle evaluation.

Maximize the number of matches within the radius, then minimize their total
horizontal distance. Ground-truth and detection indices are never reused.
"""
from dataclasses import dataclass
import math


@dataclass(frozen=True)
class FrameMetrics:
    truth_count: int
    detection_count: int
    matches: tuple  # (ground_truth_index, detection_index, distance_m)

    @property
    def true_positives(self):
        return len(self.matches)

    @property
    def false_positives(self):
        return self.detection_count - self.true_positives

    @property
    def false_negatives(self):
        return self.truth_count - self.true_positives

    @property
    def recall(self):
        return self.true_positives / self.truth_count if self.truth_count else None


def _points(points):
    result = []
    for point in points:
        if len(point) != 2:
            raise ValueError('Each position must contain exactly x and y')
        xy = tuple(float(value) for value in point)
        if not all(math.isfinite(value) for value in xy):
            raise ValueError('Positions must be finite')
        result.append(xy)
    return result


def match_detections(ground_truth, detections, radius):
    """Return an exact maximum-cardinality, minimum-distance assignment.

    Unit-capacity min-cost flow uses Bellman-Ford because reassignment edges
    have negative costs. This handles nearby objects without greedy undercounts.
    Empty ground truth has undefined recall (None), rather than a fake zero.
    """
    radius = float(radius)
    if not math.isfinite(radius) or radius <= 0:
        raise ValueError('Match radius must be finite and positive')
    truth, detected = _points(ground_truth), _points(detections)
    det_start = 1 + len(truth)
    sink = det_start + len(detected)
    graph = [[] for _ in range(sink + 1)]

    def edge(a, b, cost):
        forward = [b, 1, cost, len(graph[b])]
        backward = [a, 0, -cost, len(graph[a])]
        graph[a].append(forward)
        graph[b].append(backward)
        return forward

    candidates = []
    for gi, (gx, gy) in enumerate(truth):
        edge(0, 1 + gi, 0.0)
        for di, (dx, dy) in enumerate(detected):
            distance = math.hypot(dx - gx, dy - gy)
            if distance <= radius:
                candidates.append((gi, di, distance, edge(1 + gi, det_start + di, distance)))
    for di in range(len(detected)):
        edge(det_start + di, sink, 0.0)

    while True:
        distances = [math.inf] * len(graph)
        parents = [None] * len(graph)
        distances[0] = 0.0
        for _ in range(len(graph) - 1):
            changed = False
            for source, edges in enumerate(graph):
                if not math.isfinite(distances[source]):
                    continue
                for index, (target, capacity, cost, _) in enumerate(edges):
                    candidate = distances[source] + cost
                    if capacity and candidate < distances[target] - 1e-12:
                        distances[target] = candidate
                        parents[target] = (source, index)
                        changed = True
            if not changed:
                break
        if parents[sink] is None:
            break
        target = sink
        while target != 0:
            source, index = parents[target]
            forward = graph[source][index]
            forward[1] -= 1
            graph[target][forward[3]][1] += 1
            target = source

    matches = tuple((gi, di, distance) for gi, di, distance, forward in candidates if forward[1] == 0)
    return FrameMetrics(len(truth), len(detected), matches)
