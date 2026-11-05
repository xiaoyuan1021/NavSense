#!/usr/bin/env python3
"""Inspect the latest or a selected NavSense mapping attempt, without ROS/Qt."""
import argparse
import json
from pathlib import Path
import re
import sys

from runtime_journal import MappingAttempt, default_directory


_SESSION_ID = re.compile(r'\d{8}T\d{12}Z-[a-f0-9]{12}')
_RAW_ERROR = re.compile(r'\[(?:fatal|error|err)\]|traceback \(most recent call last\)|'
                        r'process has died|segmentation fault|address already in use|\w+Error:|启动失败', re.I)
_STOP_MARKER = re.compile(r'(?:\d{4}-\d\d-\d\dT\S+ )?已收到停止请求，等待建图仿真退出。')
_ROS_SIGINT_EXIT = re.compile(r'^\[ERROR\]\s+\[[^\]]+\]:\s+process has died '
                              r'\[pid \d+,\s*exit code -2(?:,|\])')
_OUTCOME = {'stopped': '已停止', 'cancelled': '已取消', 'rejected': '启动被拒绝', 'failed': '运行失败'}


def find_latest_session(log_directory=None):
    """Select by attempt creation time in its ID, independent of later writes."""
    try:
        root = default_directory() if log_directory is None else Path(log_directory).expanduser()
        candidates = (p for p in (root / 'sessions').iterdir() if _SESSION_ID.fullmatch(p.name) and p.is_dir())
        return max(candidates, key=lambda p: p.name, default=None)
    except (OSError, RuntimeError):
        return None


def _writer_active(stream):
    if not sys.platform.startswith('linux'):
        return None
    import fcntl
    try:
        fcntl.flock(stream.fileno(), fcntl.LOCK_SH | fcntl.LOCK_NB)
        fcntl.flock(stream.fileno(), fcntl.LOCK_UN)
    except BlockingIOError:
        return True
    except OSError:
        return None
    return False


def _snippet(value, limit=320):
    message = ' '.join(str(value).split())
    return message if len(message) <= limit else message[:limit - 1] + '…'


def _value(value, limit=200):
    if value is None:
        return '未知'
    if isinstance(value, float):
        return str(round(value, 3))
    if isinstance(value, str):
        return _snippet(value, limit)
    return _snippet(json.dumps(value, ensure_ascii=False, sort_keys=True), limit)


def _select_fields(fields, keys):
    return '  '.join(f'{key}={_value(fields[key])}' for key in keys if key in fields)


def _details(fields):
    # Keep conflict and launcher arguments visible even if a full sensor snapshot
    # or a long ROS message is attached to the same record.
    selected = [key for key in ('publishers', 'script', 'process_id', 'returncode', 'exit_code') if key in fields]
    for key, value in fields.items():
        if len(selected) >= 6:
            break
        if key not in selected and key != 'module' and value not in (None, '') and not isinstance(value, (list, dict)):
            selected.append(key)
    details = _select_fields(fields, selected)
    ros = fields.get('ros')
    if isinstance(ros, dict):
        location = _select_fields(ros, ('source', 'file', 'function', 'line', 'count'))
        if location:
            details = '  '.join(filter(None, (details, location)))
    return details


def _health_lines(stamp, fields, label='最近采样'):
    lines = [f'{label}  {stamp} ' + _select_fields(fields, ('state', 'scan_count', 'scan_age_s', 'map_frames', 'grid_versions'))]
    for label, key, keys in (
            ('里程计', 'odom', ('count', 'fresh', 'age_s', 'linear_x', 'angular_z')),
            ('SLAM 位姿', 'slam_pose', ('count', 'fresh', 'age_s'))):
        if isinstance(fields.get(key), dict):
            lines.append(label + '  ' + _select_fields(fields[key], keys))
    if 'tf_error' in fields:
        lines.append('TF 最近错误  ' + (_value(fields['tf_error']) or '无记录'))
    if 'serialization_error' in fields:
        lines.append('采样编码异常  serialization_error=' + _value(fields['serialization_error']))
    return lines


def _startup_timing(milestones):
    spans = []
    for label, start, end in (
            ('点击→启动', 'start', 'launch'),
            ('启动→首帧雷达', 'launch', 'first_scan'),
            ('首帧雷达→可操作', 'first_scan', 'mapping_ready'),
            ('点击→可操作合计', 'start', 'mapping_ready')):
        begin, finish = milestones.get(start), milestones.get(end)
        duration = '未记录'
        if (type(begin) in (float, int) and type(finish) in (float, int)
                and 0 <= begin <= finish <= sys.float_info.max):
            duration = f'{finish - begin:.3f} 秒'
        spans.append(f'{label} {duration}')
    return '启动耗时  ' + ' · '.join(spans)


def _raw_errors(path):
    # A Gazebo log can be very large. Bound both the disk read and the paste.
    try:
        with path.open('rb') as raw:
            size = raw.seek(0, 2)
            raw.seek(max(0, size - 65_536))
            data = raw.read(65_536)
    except FileNotFoundError:
        return []
    except OSError as exc:
        return [f'无法读取原始日志。{exc}']
    lines = data.decode('utf-8', errors='replace').splitlines()
    if size > 65_536:
        lines = lines[1:]
    errors = []
    stopping = False
    for line in lines:
        if _STOP_MARKER.fullmatch(line.strip()):
            stopping = True
        elif _RAW_ERROR.search(line):
            if stopping and _ROS_SIGINT_EXIT.match(line.lstrip()):
                continue
            errors.append(_snippet(line))
    return errors[-3:]


def diagnostic_summary(session_directory):
    """Return a short pasteable report from disk, including partial timelines."""
    folder = Path(session_directory).expanduser().absolute()
    timeline = folder / 'events.jsonl'
    raw_path = folder / 'simulation.log'
    output = [f'建图 session_id  {folder.name}', f'诊断目录  {folder}']
    latest_stage = health = terminal = first = None
    last_warning = last_error = last_problem = None
    milestones = {}
    invalid = 0
    try:
        with timeline.open(encoding='utf-8', errors='replace') as stream:
            writer = _writer_active(stream)
            for line in stream:
                try:
                    entry = json.loads(line)
                    if (not isinstance(entry, dict) or entry.get('schema_version') != 1
                            or entry.get('session_id') != folder.name
                            or entry.get('kind') not in ('start', 'stage', 'health', 'finish')
                            or not isinstance(entry.get('message'), str)
                            or not isinstance(entry.get('stage'), str)
                            or not isinstance(entry.get('timestamp'), str)
                            or not isinstance(entry.get('fields'), dict)):
                        raise ValueError('unexpected log record')
                    kind = entry['kind']
                    if kind == 'start':
                        first = entry
                        latest_stage = entry
                        if terminal is None:
                            milestones.setdefault('start', entry.get('elapsed_s'))
                    elif kind == 'stage':
                        if entry['stage'] != 'rosout':
                            latest_stage = entry
                        if terminal is None and entry['stage'] in ('launch', 'first_scan', 'mapping_ready'):
                            milestones.setdefault(entry['stage'], entry.get('elapsed_s'))
                    elif kind == 'health':
                        health = entry
                    elif entry.get('outcome') in MappingAttempt.OUTCOMES:
                        terminal = entry
                    else:
                        raise ValueError('invalid finish outcome')
                    if kind != 'finish' and entry.get('level') in ('warning', 'error'):
                        last_problem = entry
                        if entry['level'] == 'error':
                            last_error = entry
                        else:
                            last_warning = entry
                except (ValueError, RecursionError):
                    invalid += 1
    except OSError as exc:
        output.extend([f'状态  诊断记录无法读取。{exc}', f'原始日志  {raw_path}'])
        return '\n'.join(output)

    if terminal:
        output.append(f"状态  {_OUTCOME[terminal['outcome']]} · {_snippet(terminal['message'])}")
        details = _details(terminal['fields'])
        if details:
            output.append('退出信息  ' + details)
    elif writer is True:
        output.append('状态  记录中，工作台仍持有本次记录')
    elif writer is False:
        output.append('状态  记录已中断，写入者已释放文件且缺少结束记录，仿真退出状态未知')
    else:
        output.append('状态  缺少结束记录，当前平台无法确认写入者是否仍在运行')
    output.append(_startup_timing(milestones))
    if latest_stage:
        output.append(f"最后阶段  {latest_stage['timestamp']} {latest_stage['stage']} · {_snippet(latest_stage['message'])}")
        if latest_stage is not first and latest_stage is not last_problem:
            details = _details(latest_stage['fields'])
            if details:
                output.append('阶段信息  ' + details)
    final_health = terminal['fields'].get('final_health') if terminal else None
    if isinstance(final_health, dict) and final_health:
        output.extend(_health_lines(terminal['timestamp'], final_health, '退出时采样'))
    elif health:
        output.extend(_health_lines(health['timestamp'], health['fields']))
    for label, entry in (('最近错误', last_error), ('最近提醒', last_warning)):
        if entry:
            output.append(f"{label}  {entry['timestamp']} {entry['stage']} · {_snippet(entry['message'])}")
            details = _details(entry['fields'])
            if details:
                output.append(label + '详情  ' + details)
    if invalid:
        output.append(f'记录完整性  {invalid} 条无法解析，已采用其余可读记录')
    if first and first['fields'].get('workbench_log'):
        output.append('工作台日志  ' + str(first['fields']['workbench_log']))
    if first and first['fields'].get('gui_log'):
        output.append('界面原始日志  ' + str(first['fields']['gui_log']))
    output.append('原始日志  ' + str(raw_path) + ('' if raw_path.is_file() else '（尚未生成）'))
    for message in _raw_errors(raw_path):
        output.append('原始日志线索  ' + message)
    if (folder / 'ros').is_dir():
        output.append('ROS 日志目录  ' + str(folder / 'ros'))
    return '\n'.join(output)


def main(argv=None):
    parser = argparse.ArgumentParser(description='离线查看建图会话、最近阶段、错误与原始日志。')
    choice = parser.add_mutually_exclusive_group()
    choice.add_argument('--latest', action='store_true', help='查看最近一次启动尝试（默认）')
    choice.add_argument('--session', help='指定诊断目录或会话 ID')
    parser.add_argument('--log-directory', type=Path, help='包含 sessions/ 的工作台日志目录')
    args = parser.parse_args(argv)
    if args.session and _SESSION_ID.fullmatch(args.session):
        session = (args.log_directory or default_directory()) / 'sessions' / args.session
    elif args.session:
        session = Path(args.session).expanduser()
    else:
        session = find_latest_session(args.log_directory)
    if session is None or not session.is_dir():
        print('找不到建图诊断目录。请检查会话路径，或从工作台点击“开始建图”。', file=sys.stderr)
        return 2
    print(diagnostic_summary(session))
    return 0


if __name__ == '__main__':
    sys.exit(main())
