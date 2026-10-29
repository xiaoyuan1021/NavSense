"""Conservative visibility of a reference point in a rectified depth image.

Depth is optical-axis Z in metres, not Euclidean range. Camera axes: x right,
y down, z forward. Pose maps reference points INTO the optical camera frame.
"""
from dataclasses import dataclass, asdict
import math


def finite_number(value):
    return type(value) in (int, float) and math.isfinite(value)


@dataclass(frozen=True)
class VisibilityConfig:
    depth_margin_m: float = 0.15
    max_depth_m: float = 10.0
    patch_radius: int = 1
    max_time_offset_ns: int = 50_000_000

    def __post_init__(self):
        for value in (self.depth_margin_m, self.max_depth_m):
            if not finite_number(value) or value <= 0:
                raise ValueError('depth limits must be finite and positive')
        if self.depth_margin_m >= self.max_depth_m:
            raise ValueError('depth margin must be smaller than maximum depth')
        if type(self.patch_radius) is not int or self.patch_radius < 0:
            raise ValueError('patch_radius must be a nonnegative integer')
        if type(self.max_time_offset_ns) is not int or self.max_time_offset_ns < 0:
            raise ValueError('max_time_offset_ns must be a nonnegative integer')


class DepthView:
    def __init__(self, data, reference_frame, config=None):
        self.config = config or VisibilityConfig()
        self.data = data
        if data['reference_frame'] != reference_frame:
            raise ValueError('depth pose reference frame does not match observations')
        if not isinstance(data['evidence'], str) or not data['evidence'].strip():
            raise ValueError('depth evidence reference must be nonempty')
        if type(data['timestamp_ns']) is not int or data['timestamp_ns'] < 0:
            raise ValueError('depth timestamp must be a nonnegative integer')
        self.width, self.height = data['width'], data['height']
        if any(type(v) is not int or v <= 0 for v in (self.width, self.height)):
            raise ValueError('depth dimensions must be positive integers')
        self.fx, self.fy, self.cx, self.cy = (data[k] for k in ('fx', 'fy', 'cx', 'cy'))
        if not all(finite_number(v) for v in (self.fx, self.fy, self.cx, self.cy)) or min(self.fx, self.fy) <= 0:
            raise ValueError('invalid camera intrinsics')
        self.rotation = data['reference_to_camera']['rotation']
        self.translation = data['reference_to_camera']['translation']
        if len(self.rotation) != 3 or any(len(row) != 3 for row in self.rotation):
            raise ValueError('rotation must be a 3x3 matrix')
        if len(self.translation) != 3 or not all(finite_number(v) for v in self.translation):
            raise ValueError('translation must contain three finite values')
        if not all(finite_number(v) for row in self.rotation for v in row):
            raise ValueError('rotation must be finite')
        r = self.rotation
        for i in range(3):
            for j in range(3):
                if abs(sum(r[i][k] * r[j][k] for k in range(3)) - int(i == j)) > 1e-6:
                    raise ValueError('rotation must be orthonormal')
        determinant = (r[0][0]*(r[1][1]*r[2][2]-r[1][2]*r[2][1])
                       - r[0][1]*(r[1][0]*r[2][2]-r[1][2]*r[2][0])
                       + r[0][2]*(r[1][0]*r[2][1]-r[1][1]*r[2][0]))
        if abs(determinant - 1) > 1e-6:
            raise ValueError('rotation must preserve handedness')
        self.depth = data['depth_m']
        if len(self.depth) != self.height or any(len(row) != self.width for row in self.depth):
            raise ValueError('depth image dimensions do not match intrinsics')
        # null denotes missing samples. Non-finite/zero/range failures are handled
        # as invalid sensor samples, while strings and booleans are schema errors.
        if any(v is not None and type(v) not in (int, float) for row in self.depth for v in row):
            raise ValueError('depth samples must be numbers or null')

    def unproject(self, u, v, depth_m):
        """Rectified pixel + optical Z -> optical camera point (metres)."""
        if not all(finite_number(x) for x in (u, v, depth_m)) or depth_m <= 0:
            raise ValueError('pixel and positive depth must be finite')
        return ((u-self.cx)*depth_m/self.fx, (v-self.cy)*depth_m/self.fy, depth_m)

    def camera_to_reference(self, point):
        """Inverse of the validated reference-to-camera rigid transform."""
        if len(point) != 3 or not all(finite_number(x) for x in point):
            raise ValueError('camera point must contain three finite numbers')
        shifted = [point[i]-self.translation[i] for i in range(3)]
        result = tuple(sum(self.rotation[j][i]*shifted[j] for j in range(3)) for i in range(3))
        if not all(math.isfinite(x) for x in result):
            raise ValueError('reference point overflow')
        return result

    def classify(self, position, timestamp_ns):
        if len(position) != 3 or not all(finite_number(v) for v in position):
            raise ValueError('reference position must contain three finite values')
        if type(timestamp_ns) is not int or timestamp_ns < 0:
            raise ValueError('observation timestamp must be a nonnegative integer')
        result = {'evidence': self.data['evidence'],
                  'depth_timestamp_ns': self.data['timestamp_ns'],
                  'config': asdict(self.config)}

        def finish(status, reason):
            return dict(result, status=status, reason=reason)

        if abs(timestamp_ns - self.data['timestamp_ns']) > self.config.max_time_offset_ns:
            return finish('unknown', 'depth_time_mismatch')
        camera = [sum(row[k] * position[k] for k in range(3)) + t
                  for row, t in zip(self.rotation, self.translation)]
        x, y, z = camera
        if not all(math.isfinite(v) for v in camera):
            return finish('unknown', 'projection_overflow')
        result['camera_position'] = camera
        if z <= 0:
            return finish('out_of_view', 'behind_camera')
        if z > self.config.max_depth_m:
            return finish('invalid_depth', 'target_outside_depth_range')
        u, v = self.fx * x / z + self.cx, self.fy * y / z + self.cy
        if not math.isfinite(u) or not math.isfinite(v):
            return finish('out_of_view', 'projection_outside_image')
        result['pixel'] = [u, v]
        if not (0 <= u < self.width and 0 <= v < self.height):
            return finish('out_of_view', 'projection_outside_image')
        col, row = math.floor(u), math.floor(v)
        radius = self.config.patch_radius
        if col-radius < 0 or row-radius < 0 or col+radius >= self.width or row+radius >= self.height:
            return finish('out_of_view', 'incomplete_depth_patch')
        samples = [self.depth[j][i] for j in range(row-radius, row+radius+1)
                   for i in range(col-radius, col+radius+1)]
        valid = [d for d in samples if finite_number(d) and 0 < d <= self.config.max_depth_m]
        result['valid_samples'] = len(valid)
        result['total_samples'] = len(samples)
        if len(valid) != len(samples):
            return finish('invalid_depth', 'incomplete_valid_depth')
        result['depth_min_m'], result['depth_max_m'] = min(valid), max(valid)
        if min(valid) < z - self.config.depth_margin_m:
            return finish('occluded', 'foreground_depth')
        if min(valid) > z + self.config.depth_margin_m:
            return finish('clear', 'background_beyond_reference')
        # A surface at the expected depth can be the original object missed by
        # the detector. Do not use this as negative evidence of its existence.
        return finish('unknown', 'surface_near_reference')
