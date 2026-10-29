"""Lift aligned 2D detections to reference-frame surface observations.

Input boxes use rectified depth-aligned pixels. These estimates describe visible
surface points, not complete object centroids; no classifier is run here.
"""
from dataclasses import dataclass, asdict
import math
from statistics import median

from change_detection import Detection, Frame, VisibilityEvidence
from depth_visibility import DepthView, VisibilityConfig, finite_number


@dataclass(frozen=True)
class ProjectionConfig:
    min_confidence: float = .5
    inner_fraction: float = .5
    min_samples: int = 5
    min_valid_fraction: float = .5
    min_inlier_fraction: float = .7
    min_depth_m: float = .1
    max_depth_m: float = 10.0
    min_band_m: float = .03
    mad_multiplier: float = 3.5
    max_spread_m: float = .2
    max_time_offset_ns: int = 50_000_000

    def __post_init__(self):
        for key in ('min_confidence', 'inner_fraction', 'min_valid_fraction', 'min_inlier_fraction'):
            value = getattr(self, key)
            if not finite_number(value) or not 0 < value <= 1:
                raise ValueError(f'{key} must be in (0, 1]')
        for key in ('min_depth_m', 'max_depth_m', 'min_band_m', 'mad_multiplier', 'max_spread_m'):
            if not finite_number(getattr(self, key)) or getattr(self, key) <= 0:
                raise ValueError(f'{key} must be positive and finite')
        if self.min_depth_m >= self.max_depth_m:
            raise ValueError('depth range is reversed')
        if type(self.min_samples) is not int or self.min_samples < 1:
            raise ValueError('min_samples must be a positive integer')
        if type(self.max_time_offset_ns) is not int or self.max_time_offset_ns < 0:
            raise ValueError('time tolerance must be a nonnegative integer')


def project_box(box, view, model_version, config):
    # Reuse Detection's category/evidence/score validation before any sampling.
    template = Detection(box['category'], (0, 0, 0), box['evidence'], box['confidence'], model_version)
    bounds = box['bbox_xyxy']
    if len(bounds) != 4 or not all(finite_number(x) for x in bounds):
        raise ValueError('bbox_xyxy must contain four finite values')
    left, top, right, bottom = bounds
    if left >= right or top >= bottom:
        raise ValueError('box bounds must increase')
    diagnostics = {'bbox_xyxy': list(bounds), 'category': template.category,
                   'confidence': template.confidence, 'model_version': model_version,
                   'image_evidence': template.evidence, 'depth_evidence': view.data['evidence']}

    def reject(reason):
        return None, dict(diagnostics, accepted=False, reason=reason)

    if template.confidence < config.min_confidence:
        return reject('low_confidence')
    # Do not clip a partially visible object into an apparently complete sample.
    if left < 0 or top < 0 or right > view.width or bottom > view.height:
        return reject('box_outside_image')
    pad_x = (right-left)*(1-config.inner_fraction)/2
    pad_y = (bottom-top)*(1-config.inner_fraction)/2
    x0, x1 = math.ceil(left+pad_x), math.ceil(right-pad_x)
    y0, y1 = math.ceil(top+pad_y), math.ceil(bottom-pad_y)
    samples = [(x, y, view.depth[y][x]) for y in range(y0, y1) for x in range(x0, x1)]
    valid = [(x, y, z) for x, y, z in samples if finite_number(z) and config.min_depth_m <= z <= config.max_depth_m]
    diagnostics.update(sample_count=len(samples), valid_count=len(valid))
    if len(valid) < config.min_samples or len(valid)/max(1, len(samples)) < config.min_valid_fraction:
        return reject('insufficient_valid_depth')
    mid = median(z for _, _, z in valid)
    mad = median(abs(z-mid) for _, _, z in valid)
    band = max(config.min_band_m, config.mad_multiplier*mad)
    inliers = [(x, y, z) for x, y, z in valid if abs(z-mid) <= band]
    diagnostics.update(median_depth_m=mid, mad_m=mad, inlier_count=len(inliers))
    if len(inliers) < config.min_samples or len(inliers)/len(valid) < config.min_inlier_fraction:
        return reject('insufficient_depth_consensus')
    spread = max(z for _, _, z in inliers)-min(z for _, _, z in inliers)
    diagnostics['inlier_spread_m'] = spread
    if spread > config.max_spread_m:
        return reject('mixed_or_slanted_surfaces')
    camera_points = [view.unproject(x, y, z) for x, y, z in inliers]
    camera_point = tuple(median(p[axis] for p in camera_points) for axis in range(3))
    reference = view.camera_to_reference(camera_point)
    detection = Detection(template.category, reference, template.evidence, template.confidence, model_version)
    diagnostics.update(accepted=True, reason='depth_consensus', camera_position=camera_point,
                       reference_position=reference)
    return detection, diagnostics


def build_frame(data, targets=(), config=None, visibility_config=None):
    """Return Frame + diagnostics. Any rejected box invalidates negative evidence.

    Conservative whole-frame suppression avoids silently treating a detected
    object with unusable depth as absent. Diagnostics retain partial estimates.
    """
    config = config or ProjectionConfig()
    # Validate metadata even if inference or localization is unavailable.
    base = Frame(data['timestamp_ns'], data['frame_id'], data['localization_ok'],
                 detections_valid=data.get('detections_valid', True))
    boxes = data['detections_2d']
    if not isinstance(boxes, list):
        raise ValueError('detections_2d must be an explicit list')
    if not base.detections_valid and boxes:
        raise ValueError('unavailable inference must have an empty detection list')
    model = data['model_version']
    if not isinstance(model, str) or not model.strip():
        raise ValueError('model_version must be nonempty')
    view = DepthView(data['depth_view'], base.frame_id, visibility_config or VisibilityConfig())
    if (type(data['image_width']) is not int or type(data['image_height']) is not int or
            (data['image_width'], data['image_height']) != (view.width, view.height)):
        raise ValueError('detections and aligned depth must share image dimensions')
    diagnostics = {'projection_version': 'surface-median-v1', 'config': asdict(config),
                   'model_version': model, 'timestamp_ns': base.timestamp_ns,
                   'depth_timestamp_ns': view.data['timestamp_ns'], 'boxes': [], 'visibility_checks': {}}
    if abs(base.timestamp_ns-view.data['timestamp_ns']) > config.max_time_offset_ns:
        diagnostics['reason'] = 'rgb_depth_time_mismatch'
        return Frame(base.timestamp_ns, base.frame_id, base.localization_ok, detections_valid=False), diagnostics
    detections = []
    for box in boxes:
        detection, detail = project_box(box, view, model, config)
        diagnostics['boxes'].append(detail)
        if detection is not None:
            detections.append(detection)
    valid = base.detections_valid and len(detections) == len(boxes)
    visibility = {}
    for target in targets:
        detail = view.classify(target.position, base.timestamp_ns)
        diagnostics['visibility_checks'][target.object_id] = detail
        visibility[target.object_id] = VisibilityEvidence(detail['status'], 'depth',
                                                          view.data['timestamp_ns'], view.data['evidence'])
    diagnostics['reason'] = 'ready' if valid else 'inference_or_projection_unavailable'
    return Frame(base.timestamp_ns, base.frame_id, base.localization_ok,
                 tuple(detections) if valid else (), visibility, valid), diagnostics
