"""ROS-independent synthetic geometry; coordinates use metres and Z-up axes."""

import math

import numpy as np


def sensor_pose(scene):
    """Return translation, xyzw quaternion and R for sensor -> base_link.

    rpy_deg uses fixed-axis roll/pitch/yaw: R = Rz(yaw) Ry(pitch) Rx(roll).
    """
    sensor = scene.get('sensor', {})
    xyz = np.asarray(sensor.get('xyz', [0, 0, 0]), dtype=float)
    rpy = np.asarray(sensor.get('rpy_deg', [0, 0, 0]), dtype=float)
    if xyz.shape != (3,) or rpy.shape != (3,) or not (
            np.isfinite(xyz).all() and np.isfinite(rpy).all()):
        raise ValueError('sensor xyz and rpy_deg must contain three finite values')
    roll, pitch, yaw = np.deg2rad(rpy) / 2
    cr, cp, cy = np.cos([roll, pitch, yaw])
    sr, sp, sy = np.sin([roll, pitch, yaw])
    q = np.array([sr*cp*cy - cr*sp*sy, cr*sp*cy + sr*cp*sy,
                  cr*cp*sy - sr*sp*cy, cr*cp*cy + sr*sp*sy])
    x, y, z, w = q
    rotation = np.array([
        [1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)],
        [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)],
        [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)],
    ])
    return xyz, q, rotation


def world_to_sensor(points, xyz, rotation):
    return (points - xyz) @ rotation


def box_surface_points(center, size, yaw_deg, spacing):
    """生成一个立方体除底面外的表面点（在"地面朝上"的假设下，底面看不到）。"""
    cx, cy, cz = [float(v) for v in center]
    sx, sy, sz = [float(v) for v in size]
    hx, hy, hz = sx / 2.0, sy / 2.0, sz / 2.0

    xs = np.arange(-hx, hx + 1e-9, spacing) if hx > 0 else np.array([0.0])
    ys = np.arange(-hy, hy + 1e-9, spacing) if hy > 0 else np.array([0.0])
    zs = np.arange(-hz, hz + 1e-9, spacing) if hz > 0 else np.array([0.0])
    if xs.size < 1:
        xs = np.array([0.0])
    if ys.size < 1:
        ys = np.array([0.0])
    if zs.size < 1:
        zs = np.array([0.0])

    parts = []
    yy, zz = np.meshgrid(ys, zs)
    for x in (xs[0], xs[-1]):
        parts.append(np.stack([np.full(yy.size, x), yy.ravel(), zz.ravel()], axis=1))
    xx, zz2 = np.meshgrid(xs, zs)
    for y in (ys[0], ys[-1]):
        parts.append(np.stack([xx.ravel(), np.full(xx.size, y), zz2.ravel()], axis=1))
    xx2, yy2 = np.meshgrid(xs, ys)
    parts.append(np.stack([xx2.ravel(), yy2.ravel(), np.full(xx2.size, zs[-1])], axis=1))

    pts = np.concatenate(parts, axis=0)
    th = math.radians(float(yaw_deg))
    c, s = math.cos(th), math.sin(th)
    rot = np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])
    return pts @ rot.T + np.array([cx, cy, cz], dtype=float)


def generate_points(scene, rng):
    parts = []
    ground = scene.get('ground', {})
    if ground.get('enabled', True):
        xs = np.arange(ground['x'][0], ground['x'][1] + 1e-9, ground['spacing'])
        ys = np.arange(ground['y'][0], ground['y'][1] + 1e-9, ground['spacing'])
        xx, yy = np.meshgrid(xs, ys)
        z = np.full(xx.size, float(ground.get('z', 0.0)))
        plane = np.stack([xx.ravel(), yy.ravel(), z], axis=1)
        sigma = float(ground.get('noise_sigma', 0.0))
        if sigma > 0.0:
            plane = plane + rng.normal(0.0, sigma, plane.shape)
        parts.append(plane)

    for key in ('obstacles', 'clutter'):
        for box in scene.get(key, []):
            parts.append(box_surface_points(box['center'], box['size'],
                                            box.get('yaw_deg', 0.0),
                                            float(box.get('spacing', 0.04))))

    pts = np.concatenate(parts, axis=0) if parts else np.zeros((0, 3))

    n_noise = int(scene.get('noise_points', 0))
    if n_noise > 0 and 'ground' in scene:
        g = scene['ground']
        noise = np.stack([
            rng.uniform(g['x'][0], g['x'][1], n_noise),
            rng.uniform(g['y'][0], g['y'][1], n_noise),
            rng.uniform(0.0, 0.15, n_noise),
        ], axis=1)
        pts = np.concatenate([pts, noise], axis=0)
    return pts


