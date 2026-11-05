"""Exercise the Nav2 response/file boundary without a ROS installation."""
from concurrent.futures import Future
from pathlib import Path
import sys
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'tools'))
from slam_map_store import SlamMapSaver


class MapSaveTests(unittest.TestCase):
    def setUp(self):
        self.root = Path(self.enter_tempdir())
        self.node = Mock()
        self.client = self.node.create_client.return_value
        self.client.service_is_ready.return_value = True
        self.client.call_async.side_effect = lambda request: Future()
        module = SimpleNamespace(SaveMap=SimpleNamespace(Request=SimpleNamespace))
        with patch.dict(sys.modules, {'nav2_msgs.srv': module}):
            self.saver = SlamMapSaver(self.node, directory=self.root)
        self.addCleanup(self.saver.close)

    def enter_tempdir(self):
        directory = tempfile.TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        return directory.name

    def server_write(self, *, pgm=True):
        request = self.client.call_async.call_args.args[0]
        prefix = Path(request.map_url)
        prefix.with_suffix('.yaml').write_text('image: map.pgm\n', encoding='utf-8')
        if pgm:
            prefix.with_suffix('.pgm').write_bytes(b'P5\n1 1\n255\n\xff')
        return prefix

    def published(self):
        return [item for item in self.root.iterdir() if not item.name.startswith('.')]

    def test_success_requires_server_confirmation_and_publishes_the_pair_together(self):
        self.assertTrue(self.saver.start('实验室'))
        self.assertFalse(self.saver.start('第二次'))
        self.assertFalse(self.saver.report()['ready'])
        self.assertEqual(self.client.call_async.call_args.args[0].map_topic, '/map')
        self.server_write()
        self.saver.step()
        self.assertEqual(self.saver.report()['state'], 'saving')
        self.assertEqual(self.published(), [])
        self.saver._future.set_result(SimpleNamespace(result=True))
        self.saver.step()
        report = self.saver.report()
        self.assertEqual(report['state'], 'saved')
        path = Path(report['path'])
        self.assertTrue(path.parent.name.startswith('实验室-'))
        self.assertTrue(path.is_file() and path.with_suffix('.pgm').is_file())
        self.assertTrue(self.saver.start('实验室'))
        self.server_write()
        self.saver._future.set_result(SimpleNamespace(result=True))
        self.saver.step()
        self.assertNotEqual(path, Path(self.saver.report()['path']))
        self.assertEqual(len(self.published()), 2)

    def test_partial_or_rejected_service_write_is_never_published(self):
        for pgm, accepted in ((False, True), (True, False)):
            with self.subTest(pgm=pgm, accepted=accepted):
                self.assertTrue(self.saver.start())
                self.server_write(pgm=pgm)
                self.saver._future.set_result(SimpleNamespace(result=accepted))
                self.saver.step()
                self.assertEqual(self.saver.report()['state'], 'failed')
                self.assertEqual(self.saver.report()['path'], '')
                self.assertEqual(list(self.root.iterdir()), [])

    def test_timeout_or_close_discards_unconfirmed_request_and_staging(self):
        for action in ('timeout', 'close'):
            with self.subTest(action=action):
                with patch('slam_map_store.time.monotonic', return_value=1):
                    self.assertTrue(self.saver.start())
                original = self.saver._future
                self.server_write()
                if action == 'timeout':
                    with patch('slam_map_store.time.monotonic', return_value=100):
                        self.saver.step()
                else:
                    self.saver.close()
                self.assertTrue(original.cancelled())
                self.assertEqual(self.saver.report()['state'], 'failed')
                self.assertEqual(list(self.root.iterdir()), [])
        self.assertFalse(self.saver.start())
        self.saver.close()
        self.node.destroy_client.assert_called_once()

    def test_unsafe_names_and_missing_service_do_not_create_files_or_send_requests(self):
        for name in ('../room', '/tmp/map', r'..\room', '室' * 49):
            with self.subTest(name=name):
                self.assertFalse(self.saver.start(name))
        self.client.service_is_ready.return_value = False
        self.assertFalse(self.saver.start())
        self.client.call_async.assert_not_called()
        self.assertEqual(list(self.root.iterdir()), [])

    def test_transport_failure_can_be_retried_with_a_new_destination(self):
        self.saver.start()
        previous = Path(self.client.call_async.call_args.args[0].map_url)
        self.saver._future.set_exception(RuntimeError('transport'))
        self.saver.step()
        self.assertEqual(self.saver.report()['state'], 'failed')
        self.assertTrue(self.saver.start())
        self.assertNotEqual(str(previous), self.client.call_async.call_args.args[0].map_url)


if __name__ == '__main__':
    unittest.main()
