#!/usr/bin/env python3
"""Derive a low-load VM profile from the installed Humble Nav2 defaults."""
from pathlib import Path
import yaml
from ament_index_python.packages import get_package_share_directory


def main():
    source = Path(get_package_share_directory('nav2_bringup')) / 'params/nav2_params.yaml'
    data = yaml.safe_load(source.read_text())
    amcl = data['amcl']['ros__parameters']
    amcl.update(min_particles=300, max_particles=800, max_beams=40,
                set_initial_pose=True, initial_pose={'x': -2.0, 'y': -0.5, 'z': 0.0, 'yaw': 0.0})
    controller = data['controller_server']['ros__parameters']
    controller['controller_frequency'] = 5.0
    controller['FollowPath'].update(vx_samples=10, vy_samples=1, vtheta_samples=12,
                                    debug_trajectory_details=False)
    local = data['local_costmap']['local_costmap']['ros__parameters']
    local.update(update_frequency=2.0, publish_frequency=1.0)
    local['voxel_layer']['publish_voxel_map'] = False
    data['bt_navigator']['ros__parameters'].update(
        bt_loop_duration=100, default_server_timeout=2000, wait_for_service_timeout=3000)
    target = Path(__file__).resolve().parents[1] / 'output/simulation/nav2_vm.yaml'
    target.parent.mkdir(parents=True, exist_ok=True)
    target.write_text(yaml.safe_dump(data, sort_keys=False), encoding='utf-8')
    print(target)


if __name__ == '__main__':
    main()
