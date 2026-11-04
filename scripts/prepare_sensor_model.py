#!/usr/bin/env python3
"""Derive a small real depth-camera SDF from installed Humble assets.

The installed model is never edited. Camera placement is derived from the
robot_state_publisher URDF, including its rounded optical-frame rotations.
"""
import math
from pathlib import Path
import xml.etree.ElementTree as ET


def multiply(a, b):
    return [[sum(a[i][k] * b[k][j] for k in range(3)) for j in range(3)] for i in range(3)]


def rotation(roll, pitch, yaw):
    cr, sr, cp, sp, cy, sy = math.cos(roll), math.sin(roll), math.cos(pitch), math.sin(pitch), math.cos(yaw), math.sin(yaw)
    return [[cy*cp, cy*sp*sr-sy*cr, cy*sp*cr+sy*sr],
            [sy*cp, sy*sp*sr+cy*cr, sy*sp*cr-cy*sr], [-sp, cp*sr, cp*cr]]


def camera_pose(urdf):
    r, t = rotation(0, 0, 0), [0.0, 0.0, 0.0]
    for name in ('camera_joint', 'camera_depth_joint', 'camera_depth_optical_joint'):
        origin = urdf.find(f"./joint[@name='{name}']/origin")
        if origin is None:
            raise ValueError(f'camera joint missing from installed URDF: {name}')
        xyz = list(map(float, origin.get('xyz', '0 0 0').split()))
        angles = list(map(float, origin.get('rpy', '0 0 0').split()))
        t = [t[i] + sum(r[i][k]*xyz[k] for k in range(3)) for i in range(3)]
        r = multiply(r, rotation(*angles))
    # Gazebo cameras look along +X; their ROS plugin outputs optical Z forward.
    optical = rotation(-math.pi/2, 0, -math.pi/2)
    r = multiply(r, list(map(list, zip(*optical))))
    angles = [math.atan2(r[2][1], r[2][2]),
              math.atan2(-r[2][0], math.hypot(r[0][0], r[1][0])),
              math.atan2(r[1][0], r[0][0])]
    return ' '.join(f'{value:.12g}' for value in (*t, *angles))


def prepare(share, target):
    tree = ET.parse(share / 'worlds/waffle.model')
    root = tree.getroot()
    model = root.find('model')
    if model is None:
        raise ValueError('installed TurtleBot3 SDF has no model')
    for link in model.findall('link'):
        for sensor in list(link.findall('sensor')):
            if sensor.get('type') == 'depth':
                link.remove(sensor)
    base = model.find("link[@name='base_link']")
    if base is None:
        raise ValueError('installed TurtleBot3 SDF has no base_link')
    sensor = ET.SubElement(base, 'sensor', name='navsense_depth', type='depth')
    ET.SubElement(sensor, 'pose').text = camera_pose(ET.parse(share / 'urdf/turtlebot3_waffle.urdf').getroot())
    ET.SubElement(sensor, 'always_on').text = 'true'
    ET.SubElement(sensor, 'update_rate').text = '5'
    ET.SubElement(sensor, 'visualize').text = 'false'
    camera = ET.SubElement(sensor, 'camera', name='navsense_camera')
    ET.SubElement(camera, 'horizontal_fov').text = '1.2'
    image = ET.SubElement(camera, 'image')
    for key, value in (('width', '160'), ('height', '120'), ('format', 'R8G8B8')):
        ET.SubElement(image, key).text = value
    clip = ET.SubElement(camera, 'clip')
    ET.SubElement(clip, 'near').text = '0.1'
    ET.SubElement(clip, 'far').text = '4.5'
    plugin = ET.SubElement(sensor, 'plugin', name='navsense_depth_driver', filename='libgazebo_ros_camera.so')
    ros = ET.SubElement(plugin, 'ros')
    ET.SubElement(ros, 'remapping').text = 'camera/points:=/camera/depth/points'
    for key, value in (('camera_name', 'camera'), ('frame_name', 'camera_depth_optical_frame'),
                       ('min_depth', '0.1'), ('max_depth', '4.5')):
        ET.SubElement(plugin, key).text = value
    target.parent.mkdir(parents=True, exist_ok=True)
    ET.indent(tree)
    # Humble spawn_entity parses a Unicode string with lxml, which rejects an
    # encoding declaration. Keep UTF-8 bytes on disk without that declaration.
    tree.write(target, encoding='utf-8', xml_declaration=False)
    return target


def main():
    from ament_index_python.packages import get_package_share_directory
    target = Path(__file__).resolve().parents[1] / 'output/simulation/waffle_depth.model'
    print(prepare(Path(get_package_share_directory('nav2_bringup')), target))


if __name__ == '__main__':
    main()
