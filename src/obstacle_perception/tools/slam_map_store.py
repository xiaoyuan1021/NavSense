#!/usr/bin/env python3
"""Save the live SLAM occupancy grid through Nav2's managed SaveMap service."""
import argparse
from datetime import datetime, timezone
from pathlib import Path
import re
import sys
import tempfile
import time


class SlamMapSaver:
    """Nonblocking service client; its owner spins the ROS node and calls step()."""

    def __init__(self, node, *, directory=None):
        from nav2_msgs.srv import SaveMap

        self._node = node
        self._request_type = SaveMap.Request
        self._client = node.create_client(SaveMap, '/map_saver/save_map')
        maps = directory if directory is not None else Path.home() / '.local/share/navsense/maps'
        self._maps = Path(maps).expanduser().resolve()
        self._future = self._staging = None
        self._deadline = 0.0
        self._state, self._message, self._path = 'idle', '', ''

    def report(self):
        return {'state': self._state, 'path': self._path, 'message': self._message,
                'ready': self._client is not None and self._future is None
                         and self._client.service_is_ready()}

    def start(self, name=''):
        if self._future is not None:
            return False
        self._path = ''
        try:
            label = name.strip() or 'map'
            if not re.fullmatch(r'[\w -]{1,48}', label):
                raise ValueError('名称限 48 个字，只能包含文字、数字、空格、短横线或下划线')
            if not self.report()['ready']:
                raise RuntimeError('建图保存服务尚未就绪')
            self._maps.mkdir(parents=True, exist_ok=True)
            stamp = datetime.now(timezone.utc).strftime('%Y%m%d-%H%M%S')
            self._staging = tempfile.TemporaryDirectory(prefix=f'.saving-{label}-{stamp}-', dir=self._maps)
            request = self._request_type()
            request.map_topic = '/map'
            request.map_url = str(Path(self._staging.name) / 'map')
            request.image_format, request.map_mode = 'pgm', 'trinary'
            request.free_thresh, request.occupied_thresh = 0.25, 0.65
            self._future = self._client.call_async(request)
        except (OSError, ValueError, RuntimeError) as exc:
            self._fail(str(exc))
            return False
        self._deadline = time.monotonic() + 30.0
        self._state, self._message = 'saving', '正在保存地图'
        return True

    def step(self):
        if self._future is None:
            return
        if not self._future.done():
            if time.monotonic() >= self._deadline:
                self._fail('等待地图保存响应超时')
            return
        try:
            if not self._future.result().result:
                raise RuntimeError('服务未能保存 /map，请确认已收到激光地图')
            staging = Path(self._staging.name)
            for filename in ('map.yaml', 'map.pgm'):
                artifact = staging / filename
                if not artifact.is_file() or artifact.stat().st_size == 0:
                    raise RuntimeError('地图文件缺失或为空：' + filename)
            # Both files become visible together. Nav2 writes a relative PGM name in the YAML.
            final = self._maps / staging.name.removeprefix('.saving-')
            if final.exists():
                raise FileExistsError('目标目录已存在')
            staging.rename(final)
        except Exception as exc:
            self._fail(str(exc))
            return
        self._future = None
        self._staging.cleanup()
        self._staging = None
        self._state, self._message, self._path = 'saved', '地图已保存', str(final / 'map.yaml')

    def _fail(self, reason):
        if self._future is not None:
            self._future.cancel()
            self._future = None
        if self._staging is not None:
            self._staging.cleanup()
            self._staging = None
        self._state, self._message, self._path = 'failed', reason, ''

    def close(self):
        if self._future is not None:
            self._fail('已停止等待保存结果')
        if self._client is not None:
            self._node.destroy_client(self._client)
            self._client = None


def main():
    parser = argparse.ArgumentParser(description='Save the running Gazebo SLAM map as YAML and PGM.')
    parser.add_argument('--name', default='', help='Label for the new map directory')
    parser.add_argument('--directory', type=Path, help='Parent directory (default ~/.local/share/navsense/maps)')
    args = parser.parse_args()

    import rclpy

    rclpy.init(args=[])
    node = rclpy.create_node('navsense_save_slam_map')
    saver = SlamMapSaver(node, directory=args.directory)
    try:
        discovery_deadline = time.monotonic() + 10.0
        while rclpy.ok() and not saver.report()['ready'] and time.monotonic() < discovery_deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
        saver.start(args.name)
        while rclpy.ok() and saver.report()['state'] == 'saving':
            rclpy.spin_once(node, timeout_sec=0.1)
            saver.step()
        result = saver.report()
        if result['state'] == 'saved':
            print(result['path'])
            return 0
        print(result['message'], file=sys.stderr)
        return 1
    except KeyboardInterrupt:
        return 130
    finally:
        saver.close()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    sys.exit(main())
