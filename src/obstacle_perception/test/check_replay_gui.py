#!/usr/bin/env python3
"""Opt-in Qt bridge check; requires PyQt5, but no ROS or display server."""
import json
from pathlib import Path
import sys
import tempfile
import time

from PyQt5.QtCore import QCoreApplication

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'tools'))
from gui_change_replay import ReplayController


def main():
    app = QCoreApplication([])
    with tempfile.TemporaryDirectory() as directory:
        controller = ReplayController(Path(__file__).resolve().parents[1] / 'data/observations', directory)
        assert controller.snapshot['index'] == 0
        controller.step()
        assert controller.snapshot['states'][0]['status'] == 'uncertain'
        assert not controller.snapshot['events']
        controller.play()
        controller.pause()
        index = controller.snapshot['index']
        until = time.monotonic() + 0.8
        while time.monotonic() < until:
            app.processEvents()
            time.sleep(0.01)
        assert controller.snapshot['index'] == index, 'Pause advanced the replay'
        while not controller.snapshot['done']:
            controller.step()
        assert any(e['kind'] == 'removed' for e in controller.snapshot['events'])
        controller.exportReport()
        report = json.loads(next(Path(directory).glob('*.json')).read_text())
        assert report['events'] == controller.snapshot['events']
        assert report['playback']['done'] and report['playback']['scene_id'] == 'depth_change_demo'
        controller.reset()
        assert not controller.snapshot['events'] and controller.snapshot['index'] == 0
        controller.exportReport()
        reports = [json.loads(p.read_text()) for p in Path(directory).glob('*.json')]
        assert any(r['playback']['index'] == 0 and not r['playback']['done'] for r in reports)
        controller.select('unchanged')
        while not controller.snapshot['done']:
            controller.step()
        assert not controller.snapshot['events'], 'Unchanged scene emitted false changes'
        controller.select('../../bad')
        assert '失败' in controller.notice and not controller.playing
    print('REPLAY_QT_CHECK passed: evidence, pause, completion, export, reset, unchanged, invalid scene')


if __name__ == '__main__':
    main()
