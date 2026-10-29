#!/usr/bin/env python3
"""Export a static synthetic sequence without ROS (NumPy required).

The point cloud is stored once and reused at each timestamp, matching the
live publisher. This is geometry test data, not a camera visibility simulation.
"""

import argparse
import json
from pathlib import Path

import numpy as np

from synthetic_scene import generate_points, sensor_pose, world_to_sensor


def export_replay(scene, output, frames=30, rate_hz=10.0):
    if isinstance(frames, bool) or not isinstance(frames, int) or frames < 1:
        raise ValueError('frames must be a positive integer')
    if not np.isfinite(rate_hz) or rate_hz <= 0:
        raise ValueError('rate_hz must be finite and positive')
    # Relative acquisition timestamps, not wall clock or a claimed ROS epoch.
    end_ns = (frames - 1) / rate_hz * 1e9
    if not np.isfinite(end_ns) or end_ns >= np.iinfo(np.int64).max:
        raise ValueError('sequence duration exceeds int64 nanoseconds')
    stamps = np.rint(np.arange(frames) / rate_hz * 1e9).astype(np.int64)
    if np.any(np.diff(stamps) <= 0):
        raise ValueError('rate_hz exceeds nanosecond timestamp resolution')
    xyz, quaternion, rotation = sensor_pose(scene)
    rng = np.random.default_rng(int(scene.get('random_seed', 42)))
    world = generate_points(scene, rng)
    points = world_to_sensor(world, xyz, rotation).astype('<f4')
    frame = scene.get('frame_id', 'camera_link')
    if not isinstance(frame, str) or not frame.strip() or frame == 'base_link':
        raise ValueError('frame_id must name a sensor frame distinct from base_link')
    output = Path(output)
    output.parent.mkdir(parents=True, exist_ok=True)
    # Exclusive creation prevents accidental replacement of a captured fixture.
    with output.open('xb') as stream:
        np.savez_compressed(
            stream, schema_version=np.array(1), points=points,
            timestamps_ns=stamps, frame_id=np.array(frame),
            reference_frame=np.array('base_link'), sensor_xyz=xyz,
            sensor_quaternion_xyzw=quaternion, sensor_rotation=rotation,
            scene_json=np.array(json.dumps(scene, ensure_ascii=False, sort_keys=True)),
            numpy_version=np.array(np.__version__),
        )
    return points.shape[0]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--scene', required=True, type=Path)
    parser.add_argument('--output', required=True, type=Path)
    parser.add_argument('--frames', type=int, default=30)
    parser.add_argument('--rate', type=float, default=10.0)
    args = parser.parse_args()
    try:
        scene = json.loads(args.scene.read_text(encoding='utf-8'))
        count = export_replay(scene, args.output, args.frames, args.rate)
    except (ValueError, OSError) as exc:
        parser.exit(2, f'export failed: {exc}\n')
    print(f'{args.output}: {args.frames} frames, {count} points/frame')


if __name__ == '__main__':
    main()
