import contextlib
import io
import os
from pathlib import Path
import shutil
import signal
import subprocess
import sys
import tempfile
import time
import unittest
from unittest.mock import Mock

SCRIPTS = Path(__file__).resolve().parents[3] / 'scripts'
sys.path.insert(0, str(SCRIPTS))
from mapping_session import MappingSession
from system_supervisor import workspace_lock


class MappingSessionTests(unittest.TestCase):
    def test_closed_workbench_never_starts_simulation(self):
        spawn = Mock()
        session = MappingSession('.', '.', group_factory=spawn)
        with contextlib.redirect_stdout(io.StringIO()):
            self.assertEqual(session.run(lambda timeout: True), 0)
        spawn.assert_not_called()

    def test_spawn_error_reaches_same_output_with_failure_status(self):
        session = MappingSession('.', '.', group_factory=Mock(side_effect=OSError('cannot spawn')))
        with contextlib.redirect_stdout(io.StringIO()) as log:
            self.assertEqual(session.run(lambda timeout: False), 1)
        self.assertIn('cannot spawn', log.getvalue())


@unittest.skipUnless(sys.platform.startswith('linux'), 'Linux process groups, /proc and flock')
class MappingSessionProcessTests(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.root = Path(temp.name)
        self.scripts = self.root / 'scripts'
        self.scripts.mkdir()
        for name in ('mapping_session.py', 'system_supervisor.py'):
            shutil.copyfile(SCRIPTS / name, self.scripts / name)
        (self.scripts / 'run_simulation.sh').write_text(
            'exec python3 scripts/test_sim.py "$@"\n', encoding='utf-8')
        (self.scripts / 'test_sim.py').write_text(
            'import os,signal,sys,subprocess,time\n'
            'from pathlib import Path\n'
            'assert sys.argv[1:] == ["slam:=True"]\n'
            'def stop(sig, frame): sys.exit(0)\n'
            'signal.signal(signal.SIGINT, stop)\n'
            'print("raw stderr from mapping",file=sys.stderr,flush=True)\n'
            'child=subprocess.Popen([sys.executable,"-c","import time; time.sleep(45)"])\n'
            'Path("ready").write_text(str(child.pid))\n'
            'if os.environ.get("TEST_MAPPING_EXIT"): sys.exit(7)\n'
            'while True: time.sleep(.1)\n', encoding='utf-8')

    def spawn(self, **env):
        logfile = self.root / 'test.log'
        with logfile.open('ab') as output:
            proc = subprocess.Popen([sys.executable, str(self.scripts / 'mapping_session.py')],
                                    stdin=subprocess.PIPE, stdout=output, stderr=subprocess.STDOUT,
                                    cwd=self.root, env=dict(os.environ, **env), start_new_session=True)

        def cleanup():
            proc.stdin.close()
            if proc.poll() is None:
                proc.wait(timeout=25)

        self.addCleanup(cleanup)
        return proc

    def ready_child(self, proc):
        ready = self.root / 'ready'
        deadline = time.monotonic()+5
        while time.monotonic() < deadline:
            if ready.is_file() and ready.read_text().strip():
                return int(ready.read_text())
            if proc.poll() is not None:
                break
            time.sleep(.02)
        self.fail((self.root / 'test.log').read_text())

    def assert_child_gone(self, pid):
        stat = Path('/proc') / str(pid) / 'stat'
        try:
            state = stat.read_text().rsplit(')', 1)[1].split()[0]
        except FileNotFoundError:
            return
        self.assertIn(state, ('Z', 'X'))

    def test_gui_pipe_eof_releases_lock_after_entire_group_stops(self):
        proc = self.spawn()
        child = self.ready_child(proc)
        with self.assertRaises(RuntimeError), workspace_lock(self.root / 'output/system'):
            self.fail('duplicate workspace owner')
        proc.stdin.close()
        self.assertEqual(proc.wait(timeout=25), 0)
        self.assert_child_gone(child)
        self.assertIn('raw stderr from mapping', (self.root / 'test.log').read_text())
        with workspace_lock(self.root / 'output/system'):
            pass

    def test_termination_signal_stops_simulation_with_input_still_open(self):
        proc = self.spawn()
        child = self.ready_child(proc)
        proc.send_signal(signal.SIGTERM)
        self.assertEqual(proc.wait(timeout=25), 0)
        self.assert_child_gone(child)

    def test_launcher_crash_cleans_remaining_descendant_and_reports_failure(self):
        proc = self.spawn(TEST_MAPPING_EXIT='1')
        child = self.ready_child(proc)
        self.assertEqual(proc.wait(timeout=25), 1)
        self.assert_child_gone(child)
        self.assertIn('退出码 7', (self.root / 'test.log').read_text())

    def test_existing_system_lock_rejects_mapping_before_spawn(self):
        with workspace_lock(self.root / 'output/system'):
            proc = self.spawn()
            self.assertEqual(proc.wait(timeout=5), 2)
        self.assertFalse((self.root / 'ready').exists())


if __name__ == '__main__':
    unittest.main()
