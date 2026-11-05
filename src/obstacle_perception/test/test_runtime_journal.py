from concurrent.futures import ThreadPoolExecutor
from datetime import datetime
import os
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'tools'))
from runtime_journal import RuntimeJournal


class RuntimeJournalTests(unittest.TestCase):
    def setUp(self):
        temporary = tempfile.TemporaryDirectory()
        self.addCleanup(temporary.cleanup)
        self.directory = Path(temporary.name)

    def journal(self, *args, **kwargs):
        journal = RuntimeJournal(*args, **kwargs)
        self.addCleanup(journal.close)
        return journal

    def test_recent_window_and_complete_session_file(self):
        journal = self.journal(self.directory, capacity=2)
        journal.append('定位', '已收到地图位姿')
        journal.append('导航', '仍在等待导航响应', 'warning')
        latest = journal.append('巡视', '无法到达第二个观察点', 'error')
        self.assertIsNotNone(datetime.fromisoformat(latest['timestamp']).utcoffset())
        self.assertEqual(latest['timestamp'][11:19], latest['time'])
        self.assertEqual([item['level_label'] for item in journal.recent()], ['错误', '提醒'])
        lines = Path(journal.path).read_text(encoding='utf-8').splitlines()
        self.assertEqual(len(lines), 3)
        self.assertIn('[信息] [定位] 已收到地图位姿', lines[0])
        self.assertEqual(lines[-1], latest['timestamp'] + ' [错误] [巡视] 无法到达第二个观察点')
        latest['message'] = '改写返回值'
        journal.recent()[0]['message'] = '改写快照'
        self.assertEqual(journal.recent()[0]['message'], '无法到达第二个观察点')

    def test_sessions_created_under_xdg_state_do_not_overwrite(self):
        with patch.dict(os.environ, XDG_STATE_HOME=str(self.directory)):
            first, second = self.journal(), self.journal()
        first.append('系统', '首次启动')
        second.append('系统', '再次启动')
        self.assertNotEqual(first.path, second.path)
        self.assertEqual(Path(first.path).parent, self.directory / 'navsense/logs')
        self.assertNotIn('再次启动', Path(first.path).read_text(encoding='utf-8'))

    def test_readable_single_line_for_multiline_colored_diagnostics(self):
        journal = self.journal(self.directory)
        event = journal.append('巡视', '\x1b[31m点位不可达\x1b[0m\r\n目标\tA\x00')
        self.assertEqual(event['message'], '点位不可达 目标 A')
        self.assertEqual(len(Path(journal.path).read_text(encoding='utf-8').splitlines()), 1)

    def test_unwritable_destination_keeps_memory_available(self):
        invalid = self.directory / 'ordinary-file'
        invalid.touch()
        journal = self.journal(invalid / 'logs')
        self.assertEqual(journal.path, '')
        self.assertIn('无法创建', journal.storage_error)
        journal.append('地图', '地图数据已到达')
        self.assertEqual(journal.recent()[0]['message'], '地图数据已到达')

    def test_io_failure_preserves_events_and_existing_log_path(self):
        journal = self.journal(self.directory)
        journal.append('系统', '启动完成')
        with patch.object(journal._stream, 'write', side_effect=OSError('disk full')):
            journal.append('导航', '开始导航')
        journal.append('导航', '到达点位')
        self.assertIn('disk full', journal.storage_error)
        self.assertEqual([entry['message'] for entry in journal.recent()], ['到达点位', '开始导航', '启动完成'])
        self.assertIn('启动完成', Path(journal.path).read_text(encoding='utf-8'))
        journal.close()
        journal.close()

    def test_concurrent_events_have_matching_memory_and_disk_order(self):
        journal = self.journal(self.directory)
        with ThreadPoolExecutor(max_workers=4) as threads:
            list(threads.map(lambda n: journal.append('现场', f'观察点 {n}'), range(40)))
        expected = [event['message'] for event in reversed(journal.recent())]
        actual = [line.split('[现场] ', 1)[1] for line in Path(journal.path).read_text(encoding='utf-8').splitlines()]
        self.assertEqual(len(set(actual)), 40)
        self.assertEqual(actual, expected)


if __name__ == '__main__':
    unittest.main()
