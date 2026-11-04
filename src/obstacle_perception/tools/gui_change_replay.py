"""Qt adapter for deterministic observation replay; no ROS subscription here."""
import json
from datetime import datetime
from pathlib import Path

from PyQt5.QtCore import QObject, QTimer, pyqtProperty, pyqtSignal, pyqtSlot
from change_replay_session import ChangeReplaySession


LABELS = {
    'chair': '椅子', 'box': '箱子', 'table': '桌子',
    'reference': '参考记录', 'curated_baseline': '已加载基线观测',
    'unchanged': '未变化', 'added': '确认新增', 'moved': '确认移动',
    'removed': '确认消失', 'reappeared': '再次出现', 'uncertain': '不确定',
    'suspected_missing': '疑似消失', 'discarded': '候选已丢弃',
    'matched_reference': '与参考位置匹配', 'occluded': '更近物体遮挡',
    'surface_present': '原位置仍有表面', 'invalid_depth': '深度无效',
    'unknown': '可见性证据不足', 'out_of_view': '未覆盖历史位置',
    'localization_unreliable': '定位不可靠，暂停变化判断',
    'detections_unavailable': '检测不可用', 'ambiguous_association': '关联不唯一',
    'pending_added': '等待连续新增证据', 'pending_moved': '等待连续位移证据',
    'pending_reappeared': '等待再次出现确认', 'pending_clear_misses': '有效空观测尚不足',
    'consecutive_clear_misses': '连续有效空观测已确认',
    'consecutive_observations': '连续观测已确认', 'previously_confirmed': '沿用已确认消失',
    'clear': '历史位置可见且为空',
    'foreground_depth': '检测到更近的遮挡物，不能据此判定消失',
    'surface_near_reference': '历史位置仍有表面，检测缺失不等于物体移走',
    'incomplete_valid_depth': '深度采样无效，暂停累计消失证据',
    'background_beyond_reference': '深度到达历史位置之后，获得有效空观测',
}


class ReplayController(QObject):
    changed = pyqtSignal()

    def __init__(self, observations_dir, output_dir=None):
        super().__init__()
        self.session = ChangeReplaySession(observations_dir)
        self.current = self.session.snapshot()
        self.output_dir = Path(output_dir) if output_dir else Path.home() / '.local/share/navsense/reports'
        self.message = ''
        self.timer = QTimer(self)
        self.timer.setInterval(1400)
        self.timer.timeout.connect(self.step)

    @pyqtProperty('QVariantList', constant=True)
    def scenes(self):
        return self.session.scenes()

    @pyqtProperty('QVariantMap', notify=changed)
    def snapshot(self):
        return self.current

    @pyqtProperty(bool, notify=changed)
    def playing(self):
        return self.timer.isActive()

    @pyqtProperty(str, notify=changed)
    def notice(self):
        return self.message

    @pyqtProperty(str, notify=changed)
    def headline(self):
        states = self.current['states']
        if self.current['index'] == 0:
            return '参考已建立，等待本轮观测'
        if len(states) == 1:
            return self.label(states[0]['status']) + ' · ' + self.label(states[0]['reason'])
        return f"本帧检查 {len(states)} 个目标 · 累计确认 {len(self.current['events'])} 个变化"

    @pyqtProperty('QVariantList', notify=changed)
    def evidenceCards(self):
        cards = []
        for object_id, check in self.current['visibility_checks'].items():
            detail = self.label(check.get('reason', check['status']))
            if 'depth_min_m' in check:
                detail += f"；测得深度 {check['depth_min_m']:.2f}–{check['depth_max_m']:.2f} m"
            if 'camera_position' in check:
                detail += f"，历史位置深度 {check['camera_position'][2]:.2f} m"
            cards.append({'title': object_id + ' · ' + self.label(check['status']), 'detail': detail})
        if not cards:
            cards.append({'title': '观测有效性', 'detail':
                          ('定位可靠' if self.current['localization_ok'] else '定位不可靠') + ' · ' +
                          ('检测有效' if self.current['detections_valid'] else '检测不可用') +
                          '；当前场景使用合成检测与标注证据。'})
        return cards

    @pyqtSlot(int)
    def setPace(self, index):
        if index in (0, 1, 2):
            self.timer.setInterval((2200, 1400, 700)[index])

    @pyqtProperty(str, notify=changed)
    def evidence(self):
        return json.dumps({key: self.current[key] for key in
                           ('timestamp_ns', 'localization_ok', 'detections_valid',
                            'visibility', 'visibility_checks', 'frame_events')},
                          ensure_ascii=False, indent=2)

    @pyqtSlot(str, result=str)
    def label(self, value):
        return LABELS.get(value, value)

    @pyqtSlot(str)
    def select(self, scene_id):
        self.pause()
        try:
            self.current = self.session.select(scene_id)
            self.message = ''
        except (ValueError, OSError, KeyError, TypeError) as exc:
            self.message = f'场景加载失败：{exc}'
        self.changed.emit()

    @pyqtSlot()
    def step(self):
        try:
            self.current = self.session.step()
        except (ValueError, KeyError, TypeError) as exc:
            self.message = f'回放失败：{exc}'
            self.pause()
        if self.current['done']:
            self.timer.stop()
        self.changed.emit()

    @pyqtSlot()
    def play(self):
        if not self.current['done']:
            self.timer.start()
            self.changed.emit()

    @pyqtSlot()
    def pause(self):
        self.timer.stop()
        self.changed.emit()

    @pyqtSlot()
    def reset(self):
        self.pause()
        self.current = self.session.reset()
        self.message = ''
        self.changed.emit()

    @pyqtSlot()
    def exportReport(self):
        try:
            self.output_dir.mkdir(parents=True, exist_ok=True)
            name = f"{self.current['scene_id']}-{datetime.now():%Y%m%d-%H%M%S-%f}.json"
            path = self.output_dir / name
            report = self.session.report()
            report['playback'] = {key: self.current[key] for key in
                                  ('scene_id', 'index', 'total_frames', 'done')}
            with path.open('x', encoding='utf-8') as stream:
                json.dump(report, stream, ensure_ascii=False, indent=2, allow_nan=False)
            self.message = f'已导出当前回放进度：{path}'
        except (OSError, ValueError) as exc:
            self.message = f'导出失败：{exc}'
        self.changed.emit()
