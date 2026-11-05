"""Human-readable workbench events for the QML list and a per-session UTF-8 log."""

from collections import deque
from datetime import datetime, timezone
import json
import os
from pathlib import Path
import re
import sys
import tempfile
from threading import Lock
import time
import uuid
import weakref


_LEVEL_LABELS = {'info': '信息', 'warning': '提醒', 'error': '错误'}
_ANSI_ESCAPE = re.compile(r'\x1b\[[0-?]*[ -/]*[@-~]')
_CONTROL = re.compile(r'[\x00-\x1f\x7f-\x9f]+')


def _single_line(value, limit):
    if not isinstance(value, str):
        raise ValueError('module and message must be strings')
    text = ' '.join(_CONTROL.sub(' ', _ANSI_ESCAPE.sub('', value)).split())
    if not text:
        raise ValueError('module and message must contain text')
    if len(text) > limit:
        text = text[:limit - 1] + '…'
    return text


def default_directory():
    state = os.environ.get('XDG_STATE_HOME')
    if state and Path(state).is_absolute():
        return Path(state) / 'navsense/logs'
    return Path.home() / '.local/state/navsense/logs'


class RuntimeJournal:
    """Keep the latest events in memory and flush each event to local storage.

    The caller records user actions and state transitions. Multiple equal events
    are kept since a repeated attempt can be meaningful. ``recent()`` returns
    independent dictionaries, newest first. Timestamps are local wall time so
    an operator can correlate messages across simulation clock resets.
    """

    def __init__(self, directory=None, capacity=160):
        if type(capacity) is not int or capacity <= 0:
            raise ValueError('capacity must be a positive integer')
        self._lock = Lock()
        self._recent = deque(maxlen=capacity)
        self._attempts = weakref.WeakSet()
        self._directory = None
        self._stream = None
        self.path = ''
        self.storage_error = ''
        try:
            target = default_directory() if directory is None else Path(directory).expanduser().absolute()
            self._directory = target
            target.mkdir(mode=0o700, parents=True, exist_ok=True)
            prefix = 'navsense-' + datetime.now().strftime('%Y%m%d-%H%M%S') + '-'
            # Exclusive creation keeps two workbenches from sharing a session file.
            self._stream = tempfile.NamedTemporaryFile(
                mode='w', encoding='utf-8', errors='backslashreplace', newline='\n',
                dir=target, prefix=prefix, suffix='.log', delete=False)
            self.path = self._stream.name
        except (OSError, RuntimeError) as exc:
            self.storage_error = f'无法创建运行日志，近期消息保留在窗口中。{exc}'

    def append(self, module, message, level='info'):
        """Return the recorded event even if persistent storage becomes unavailable."""
        if level not in _LEVEL_LABELS:
            raise ValueError('level must be info, warning or error')
        module = _single_line(module, 80)
        message = _single_line(message, 2000)
        with self._lock:
            now = datetime.now().astimezone()
            entry = {'timestamp': now.isoformat(timespec='milliseconds'), 'time': now.strftime('%H:%M:%S'),
                     'level': level, 'level_label': _LEVEL_LABELS[level], 'module': module, 'message': message}
            self._recent.appendleft(entry)
            if self._stream is not None:
                try:
                    self._stream.write(f"{entry['timestamp']} [{entry['level_label']}] [{module}] {message}\n")
                    self._stream.flush()
                except OSError as exc:
                    self.storage_error = f'运行日志写入失败，后续消息保留在窗口中。{exc}'
                    self._close_file()
            elif not self.storage_error:
                self.storage_error = '运行日志已关闭，后续消息保留在窗口中。'
            return entry.copy()

    def recent(self):
        with self._lock:
            return [entry.copy() for entry in self._recent]

    def begin_attempt(self, **context):
        """Begin before preflight, so even rejected starts have a diagnostic ID."""
        with self._lock:
            attempt = MappingAttempt(self._directory, self.path, context)
            self._attempts.add(attempt)
        return attempt

    def _close_file(self):
        if self._stream is not None:
            stream, self._stream = self._stream, None
            try:
                stream.close()
            except OSError as exc:
                if not self.storage_error:
                    self.storage_error = f'运行日志关闭失败。{exc}'

    def close(self):
        with self._lock:
            for attempt in list(self._attempts):
                attempt.close()
            self._close_file()


class MappingAttempt:
    """A mapping attempt has one ID, a machine-readable timeline and a raw log.

    All writes are best effort. The writer holds a Linux advisory lock on the
    timeline until finish/close, so a reader can detect an interrupted producer
    without trusting a stale PID or comparing wall-clock timestamps.
    """

    OUTCOMES = ('stopped', 'cancelled', 'rejected', 'failed')

    def __init__(self, directory, workbench_log, context):
        self.session_id = datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%S%fZ-') + uuid.uuid4().hex[:12]
        self.directory = self.raw_log_path = self._file = None
        self.storage_error = ''
        self._lock = Lock()
        self._start = time.monotonic()
        self._last_health = float('-inf')
        self._seq = 0
        self._stage = 'preflight'
        self._closed = False
        try:
            if directory is None:
                raise OSError('无法确定工作台日志目录')
            folder = directory / 'sessions' / self.session_id
            folder.mkdir(mode=0o700, parents=True, exist_ok=False)
            self._file = (folder / 'events.jsonl').open('x', encoding='utf-8', newline='\n', errors='backslashreplace')
            if sys.platform.startswith('linux'):
                import fcntl
                fcntl.flock(self._file.fileno(), fcntl.LOCK_EX)
            self.directory, self.raw_log_path = folder, folder / 'simulation.log'
            self._write('start', '开始检查建图环境。', 'info', dict(context, pid=os.getpid(), workbench_log=workbench_log))
        except (OSError, RuntimeError) as exc:
            self.storage_error = f'无法创建本次建图诊断记录。{exc}'
            self._close_file()

    def _write(self, kind, message, level, fields, outcome=None):
        if self._file is None or self._closed or self.storage_error:
            return
        self._seq += 1
        event = {'schema_version': 1, 'session_id': self.session_id, 'seq': self._seq, 'kind': kind,
                 'timestamp': datetime.now().astimezone().isoformat(timespec='milliseconds'),
                 'elapsed_s': round(time.monotonic() - self._start, 3), 'level': level,
                 'stage': self._stage, 'message': message, 'fields': fields}
        if outcome is not None:
            event['outcome'] = outcome
        try:
            try:
                line = json.dumps(event, ensure_ascii=False, allow_nan=False, default=str)
            except (TypeError, ValueError, RecursionError) as exc:
                # A malformed diagnostic field must not terminate the robot UI.
                event['fields'] = {'serialization_error': str(exc)}
                line = json.dumps(event, ensure_ascii=False, allow_nan=False)
            self._file.write(line + '\n')
            self._file.flush()
        except OSError as exc:
            # Keep the writer lock even when storage fails. A terminal marker
            # must never be inferred just because the last write failed.
            self.storage_error = f'建图诊断记录写入失败。{exc}'

    def record(self, stage, message, level='info', **fields):
        if level not in _LEVEL_LABELS:
            raise ValueError('level must be info, warning or error')
        with self._lock:
            self._stage = _single_line(stage, 80)
            self._write('stage', _single_line(message, 2000), level, fields)

    def health(self, **fields):
        """Emit at most one sample per ten seconds, including during startup."""
        with self._lock:
            now = time.monotonic()
            if now - self._last_health >= 10:
                self._last_health = now
                self._write('health', '连接状态采样', 'info', fields)

    def finish(self, outcome, message, **fields):
        if outcome not in self.OUTCOMES:
            raise ValueError('unknown mapping attempt outcome')
        level = {'failed': 'error', 'rejected': 'warning'}.get(outcome, 'info')
        with self._lock:
            if self._closed:
                return
            self._write('finish', _single_line(message, 2000), level, fields, outcome)
            self._close_file()

    def _close_file(self):
        self._closed = True
        if self._file is not None:
            try:
                self._file.close()
            except OSError as exc:
                self.storage_error = self.storage_error or f'建图诊断记录关闭失败。{exc}'
            self._file = None

    def close(self):
        """Release the writer without asserting any outcome about the robot."""
        with self._lock:
            self._close_file()
