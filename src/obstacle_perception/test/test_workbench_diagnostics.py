from contextlib import redirect_stdout, redirect_stderr
from io import StringIO
import json
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest
from unittest.mock import patch

TOOLS = Path(__file__).resolve().parents[1] / 'tools'
sys.path.insert(0, str(TOOLS))
from runtime_journal import RuntimeJournal
from workbench_diagnostics import diagnostic_summary, find_latest_session, main


class WorkbenchDiagnosticsTests(unittest.TestCase):
    def setUp(self):
        temporary = tempfile.TemporaryDirectory()
        self.addCleanup(temporary.cleanup)
        self.root = Path(temporary.name)
        self.journal = RuntimeJournal(self.root)
        self.addCleanup(self.journal.close)

    def test_rejected_attempt_and_later_motion_have_independent_evidence(self):
        rejected = self.journal.begin_attempt()
        rejected.finish('rejected', '已有旧仿真。', publishers={'/map': 1})
        first_summary = diagnostic_summary(rejected.directory)
        self.assertIn('启动被拒绝', first_summary)
        self.assertIn('尚未生成', first_summary)
        attempt = self.journal.begin_attempt(workspace='/home/example/projects/navsense')
        attempt.record('launch', '启动 Gazebo。', wrapper_pid=101)
        attempt.record('tf_lost', '位姿已过期。', 'warning')
        attempt.raw_log_path.write_text('[ERROR] [gazebo] camera plugin crashed\n', encoding='utf-8')
        (attempt.directory / 'ros').mkdir()
        attempt.finish('failed', '仿真提前退出。', exit_code=7)
        attempt.finish('stopped', '重复的迟到回调。')
        self.assertNotEqual(rejected.session_id, attempt.session_id)
        self.assertEqual(find_latest_session(self.root), attempt.directory)
        report = diagnostic_summary(attempt.directory)
        self.assertIn('session_id', report.splitlines()[0])
        for part in (attempt.session_id, '运行失败', 'exit_code=7', 'tf_lost',
                     'camera plugin crashed', 'ROS 日志目录', self.journal.path):
            self.assertIn(part, report)
        self.assertNotIn('迟到', report)
        self.assertNotIn('已有旧仿真', report)
        self.assertEqual(diagnostic_summary(rejected.directory), first_summary)

    def test_health_sampling_is_bounded_and_last_stage_preserved(self):
        attempt = self.journal.begin_attempt()
        attempt.record('await_tf', '等待定位。')
        with patch('runtime_journal.time.monotonic', return_value=attempt._start + 1):
            for _ in range(100):
                attempt.health(scan_age_s=.25)
        with patch('runtime_journal.time.monotonic', return_value=attempt._start + 12):
            attempt.health(scan_age_s=12, pose_ok=False)
        attempt.finish('cancelled', '已取消启动。')
        records = [json.loads(s) for s in (attempt.directory / 'events.jsonl').read_text(encoding='utf-8').splitlines()]
        self.assertEqual([r['kind'] for r in records], ['start', 'stage', 'health', 'health', 'finish'])
        self.assertEqual([r['seq'] for r in records], list(range(1, 6)))
        self.assertTrue(all(r['session_id'] == attempt.session_id for r in records))
        report = diagnostic_summary(attempt.directory)
        self.assertIn('await_tf', report)
        self.assertIn('scan_age_s=12', report)
        self.assertIn('已取消', report)

    def test_startup_intervals_use_first_monotonic_milestones(self):
        with patch('runtime_journal.time.monotonic', side_effect=(100, 100.25, 101.5, 102, 106.25, 108, 110.5, 120)):
            attempt = self.journal.begin_attempt()
            attempt.record('launch', '启动。')
            attempt.record('launch', '重复通知。')
            attempt.record('first_scan', '收到首帧雷达。')
            attempt.record('first_scan', '重复通知。')
            attempt.record('mapping_ready', '可操作。')
            attempt.finish('failed', '稍后仿真退出。')
        self.assertIn('点击→启动 1.250 秒 · 启动→首帧雷达 4.750 秒 · 首帧雷达→可操作 4.250 秒 · 点击→可操作合计 10.250 秒',
                      diagnostic_summary(attempt.directory))

    def test_partial_start_reports_only_measured_intervals(self):
        with patch('runtime_journal.time.monotonic', side_effect=(100, 100.25, 102, 112)):
            attempt = self.journal.begin_attempt()
            attempt.record('launch', '启动。')
            attempt.finish('failed', '未收到雷达。')
        self.assertIn('点击→启动 1.750 秒 · 启动→首帧雷达 未记录 · 首帧雷达→可操作 未记录 · 点击→可操作合计 未记录',
                      diagnostic_summary(attempt.directory))
        rejected = self.journal.begin_attempt()
        rejected.finish('rejected', '已有旧仿真。')
        self.assertIn('点击→启动 未记录', diagnostic_summary(rejected.directory))

    def test_legacy_or_corrupt_stage_times_preserve_independently_measured_total(self):
        with patch('runtime_journal.time.monotonic', side_effect=(100, 101, 102, 104, 106, 110)):
            attempt = self.journal.begin_attempt()
            for stage in ('launch', 'first_scan', 'mapping_ready'):
                attempt.record(stage, '阶段变化。')
            attempt.finish('stopped', '已退出。')
        path = attempt.directory / 'events.jsonl'
        records = [json.loads(line) for line in path.read_text(encoding='utf-8').splitlines()]
        del records[1]['elapsed_s']
        records[2]['elapsed_s'] = 99  # Later than the recorded mapping_ready time.
        path.write_text(''.join(json.dumps(record) + '\n' for record in records), encoding='utf-8')
        self.assertIn('点击→启动 未记录 · 启动→首帧雷达 未记录 · 首帧雷达→可操作 未记录 · 点击→可操作合计 5.000 秒',
                      diagnostic_summary(attempt.directory))

    def test_summary_prioritizes_health_metrics_and_actionable_failure_fields(self):
        attempt = self.journal.begin_attempt()
        attempt.record('launch_failed', '启动失败。', 'error', script='/srv/scripts/mapping_session.py')
        attempt.record('preflight_conflict', '已有仿真。', 'warning', publishers={'/map': ['slam_toolbox']})
        attempt.finish('failed', '进程退出。', returncode=2, final_health={
            'state': 'error', 'scan_count': 42, 'map_frames': 8, 'grid_versions': 3,
            'odom': {'fresh': False, 'linear_x': .12, 'angular_z': -.1},
            'slam_pose': {'count': 4}, 'tf_error': 'map->base_link timeout',
            'rosout': {'warnings': [{'message': 'long repeated warning' * 500}]}})
        summary = diagnostic_summary(attempt.directory)
        for clue in ('returncode=2', 'scan_count=42', 'map_frames=8', 'grid_versions=3', 'fresh=false',
                     'linear_x=0.12', 'angular_z=-0.1', 'SLAM 位姿  count=4', 'map->base_link timeout',
                     'script=/srv/scripts/mapping_session.py', 'publishers=', '/map', 'slam_toolbox'):
            self.assertIn(clue, summary)
        self.assertNotIn('long repeated warning', summary)

    def test_missing_or_truncated_tail_keeps_last_confirmed_stage(self):
        attempt = self.journal.begin_attempt()
        attempt.record('save_pending', '等待地图保存响应。')
        attempt.close()
        with (attempt.directory / 'events.jsonl').open('a', encoding='utf-8') as stream:
            stream.write('{"warning"')
        report = diagnostic_summary(attempt.directory)
        self.assertIn('save_pending', report)
        self.assertIn('缺少结束记录', report)
        self.assertIn('1 条无法解析', report)
        self.assertNotIn('已停止', report)
        self.assertIn('无法读取', diagnostic_summary(self.root))

    def test_only_sigint_after_explicit_shutdown_is_omitted_from_hints(self):
        attempt = self.journal.begin_attempt()
        line = '[ERROR] [map_saver_server-5]: process has died [pid 31678, exit code {}, cmd /srv/{}]'
        raw = '\n'.join((line.format(-2, 'before-stop'),
                         '2026-11-05T10:15:09+00:00 已收到停止请求，等待建图仿真退出。',
                         line.format(-2, 'expected-sigint'), line.format(-20, 'other-signal'),
                         '[ERROR] save map failed while handling exit code -2'))
        attempt.raw_log_path.write_text(raw, encoding='utf-8')
        attempt.finish('stopped', '仿真已停止。', final_health={'odom': {'fresh': False}})
        summary = diagnostic_summary(attempt.directory)
        self.assertIn('before-stop', summary)
        self.assertNotIn('expected-sigint', summary)
        self.assertIn('other-signal', summary)
        self.assertIn('save map failed', summary)
        self.assertIn('退出时采样', summary)
        self.assertEqual(attempt.raw_log_path.read_text(encoding='utf-8'), raw)

    def test_disk_failure_and_invalid_health_fields_do_not_interrupt_work(self):
        attempt = self.journal.begin_attempt()
        attempt.health(scan_age=float('inf'))
        self.assertIn('serialization_error', diagnostic_summary(attempt.directory))
        with patch.object(attempt._file, 'write', side_effect=OSError('disk full')):
            attempt.record('mapping', '正在建图。')
        attempt.finish('stopped', '已停止。')
        self.assertIn('disk full', attempt.storage_error)
        self.assertIn('缺少结束记录', diagnostic_summary(attempt.directory))
        self.journal.append('工作台', '仍可显示近期消息。')
        self.assertEqual(self.journal.recent()[0]['module'], '工作台')

    def test_cannot_create_session_leaves_caller_safe(self):
        (self.root / 'sessions').touch()
        attempt = self.journal.begin_attempt()
        self.assertIsNone(attempt.directory)
        self.assertIsNone(attempt.raw_log_path)
        self.assertTrue(attempt.storage_error)
        attempt.record('preflight', '检查环境。')
        attempt.finish('rejected', '仿真正在运行。')
        self.assertIsNone(find_latest_session(self.root))

    def test_cli_selects_latest_id_or_explicit_directory(self):
        with redirect_stderr(StringIO()):
            self.assertEqual(main(['--log-directory', str(self.root)]), 2)
        attempt = self.journal.begin_attempt()
        attempt.finish('stopped', '测试已结束。')
        for arguments in ([], ['--latest'], ['--session', attempt.session_id], ['--session', str(attempt.directory)]):
            with self.subTest(arguments=arguments), redirect_stdout(StringIO()) as output:
                self.assertEqual(main(['--log-directory', str(self.root), *arguments]), 0)
                self.assertIn(attempt.session_id, output.getvalue())
                self.assertIn('测试已结束。', output.getvalue())

    @unittest.skipUnless(sys.platform.startswith('linux'), 'Linux advisory lock inspects a live/crashed writer')
    def test_exit_without_finally_is_distinct_from_live_and_confirmed_failure(self):
        script = ('import os,sys;sys.path.insert(0,sys.argv[1]);from runtime_journal import RuntimeJournal;'
                  'j=RuntimeJournal(sys.argv[2]);s=j.begin_attempt();s.record("await_scan","Waiting");'
                  'print(s.directory,flush=True);sys.stdin.readline();os._exit(9)')
        with subprocess.Popen([sys.executable, '-c', script, str(TOOLS), str(self.root)],
                              stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True) as proc:
            try:
                directory = Path(proc.stdout.readline().strip())
                self.assertIn('记录中', diagnostic_summary(directory))
                proc.stdin.write('\n')
                proc.stdin.flush()
                self.assertEqual(proc.wait(timeout=5), 9)
                report = diagnostic_summary(directory)
                self.assertIn('记录已中断', report)
                self.assertIn('await_scan', report)
                self.assertNotIn('已停止', report)
            finally:
                if proc.poll() is None:
                    proc.kill()


if __name__ == '__main__':
    unittest.main()
