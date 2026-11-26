import contextlib
import io
import json
import os
from pathlib import Path
import signal
import sys
import tempfile
import time
from types import SimpleNamespace
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[3] / 'scripts'))
import system_supervisor as launcher


# The policy tests also run on the Windows development host; no process starts.
SIGNALS = SimpleNamespace(SIGHUP=1, SIGINT=2, SIGTERM=15, SIGKILL=9,
                          Signals=lambda value: SimpleNamespace(name={1:'SIGHUP',2:'SIGINT',15:'SIGTERM',9:'SIGKILL'}[value]))


class Scenario:
    def __init__(self, kind):
        self.kind, self.now = kind, 0.
        self.events, self.groups = [], {}
        self.supervisor = None

    def sleep(self, seconds):
        self.now += seconds
        if self.kind in {'interrupt', 'hung_gui', 'delayed_kill'} and self.now >= .2:
            self.supervisor.request_stop(2)
        elif self.kind == 'hangup' and self.now >= .2:
            self.supervisor.request_stop(1)

    def group(self, name, command, workspace, stream, environment):
        if name == 'gui' and self.kind == 'gui_spawn_error':
            raise OSError('cannot launch GUI')
        if name == 'gui' and command[-1] != '--system':
            raise AssertionError('supervised GUI must use the window without detached Console children')
        group = FakeGroup(self, name)
        self.groups[name] = group
        if name == 'simulation' and self.kind == 'startup_interrupt':
            self.supervisor.request_stop(2)
        return group


class FakeGroup:
    def __init__(self, scenario, name):
        self.scenario, self.name = scenario, name
        self.pgid = 100 if name == 'simulation' else 200
        self.alive, self.returncode, self.stop_at, self.kills = True, None, None, 0

    def stopped(self, code):
        self.alive = False
        self.returncode = code
        self.scenario.events.append((self.name, 'stopped', self.scenario.now))

    def poll(self):
        now, kind = self.scenario.now, self.scenario.kind
        if self.alive and self.stop_at is not None and now >= self.stop_at:
            self.stopped(0)
        if self.returncode is None and now >= .2:
            if self.name == 'gui' and kind == 'normal':
                self.stopped(0)
            elif self.name == 'gui' and kind == 'gui_crash':
                self.returncode = 7  # An orphan child still exists in this group.
            elif self.name == 'simulation' and kind == 'simulation_exit':
                self.returncode = 1  # Nav2 descendants must still be stopped.
        return self.returncode

    def running(self):
        self.poll()
        return self.alive

    def send(self, signum):
        self._send(signum, 'group')

    def send_leader(self, signum):
        if self.poll() is not None:
            return False
        self._send(signum, 'leader')
        return True

    def _send(self, signum, target):
        self.scenario.events.append((self.name, signum, self.scenario.now, target))
        if self.name == 'simulation':
            if self.scenario.kind in {'hung_gui', 'delayed_kill'}:
                if signum == 9:
                    self.kills += 1
                    if self.scenario.kind != 'delayed_kill' or self.kills >= 2:
                        self.stopped(-9)
            else:
                self.stopped(-signum)
        elif self.scenario.kind in {'hung_gui', 'delayed_kill'}:
            if signum == 9:
                self.stopped(-9)
        else:
            # This represents the GUI waiting on a real navigation callback.
            self.stop_at = self.scenario.now + .3


class SupervisorTests(unittest.TestCase):
    def run_scenario(self, kind):
        scenario = Scenario(kind)
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            supervisor = launcher.Supervisor(root, root / 'logs', gui_grace_seconds=.5,
                stop_grace_seconds=.3, group_factory=scenario.group,
                clock=lambda: scenario.now, sleep=scenario.sleep)
            scenario.supervisor = supervisor
            with patch.object(launcher, 'signal', SIGNALS), contextlib.redirect_stdout(io.StringIO()):
                code = supervisor.run()
            result = json.loads((root/'logs/result.json').read_text(encoding='utf-8'))
            self.assertTrue((root/'logs/supervisor.log').is_file())
            self.assertTrue((root/'logs/simulation.log').is_file())
            self.assertTrue(result['simulation_stopped'] and result['gui_stopped'])
            self.assertTrue(all(not group.alive for group in scenario.groups.values()))
            self.assertEqual(result['exit_code'], code)
        return code, result, scenario.events

    def test_normal_gui_close_stops_simulator_and_writes_success(self):
        code, result, events = self.run_scenario('normal')
        self.assertEqual((code, result['reason']), (0, 'gui_closed'))
        self.assertFalse(result['forced_groups'])
        self.assertLess(next(i for i,e in enumerate(events) if e[:2] == ('gui','stopped')),
                        next(i for i,e in enumerate(events) if e[:2] == ('simulation',2)))

    def test_interrupt_allows_gui_cancellation_before_stopping_simulator(self):
        code, result, events = self.run_scenario('interrupt')
        self.assertEqual(code, 130)
        self.assertFalse(result['gui_wait_expired'])
        gui_stop = next(i for i,e in enumerate(events) if e[:2] == ('gui','stopped'))
        sim_signal = next(i for i,e in enumerate(events) if e[:2] == ('simulation',2))
        self.assertLess(gui_stop, sim_signal)
        self.assertEqual(events[sim_signal][3], 'leader')
        self.assertEqual(next(e[3] for e in events if e[:2] == ('gui', 2)), 'group')

    def test_hung_gui_is_forced_only_after_simulator_is_confirmed_stopped(self):
        for kind in ('hung_gui', 'delayed_kill'):
            with self.subTest(kind=kind):
                code, result, events = self.run_scenario(kind)
                self.assertEqual(code, 1)
                self.assertTrue(result['gui_wait_expired'])
                self.assertEqual(result['forced_groups'], ['simulation', 'gui'])
                sim_stop = next(i for i,e in enumerate(events) if e[:2] == ('simulation','stopped'))
                gui_force = next(i for i,e in enumerate(events) if e[:2] == ('gui',9))
                self.assertLess(sim_stop, gui_force)
                self.assertFalse(any(e[0]=='gui' and e[1] in (15,9) for e in events[:sim_stop]))

    def test_terminal_hangup_uses_the_same_cooperative_shutdown(self):
        code, result, events = self.run_scenario('hangup')
        self.assertEqual((code, result['reason']), (129, 'SIGHUP'))
        self.assertFalse(result['gui_wait_expired'])
        gui_stop = next(i for i,e in enumerate(events) if e[:2] == ('gui','stopped'))
        sim_signal = next(i for i,e in enumerate(events) if e[:2] == ('simulation',2))
        self.assertLess(gui_stop, sim_signal)

    def test_simulator_or_gui_launcher_failure_cleans_orphan_groups_and_fails(self):
        for kind, reason in (('simulation_exit','simulation_exited'),
                             ('gui_crash','gui_failed_or_orphaned')):
            with self.subTest(kind=kind):
                code, result, events = self.run_scenario(kind)
                self.assertEqual((code, result['reason']), (1, reason))
                sim_stop = next(i for i,e in enumerate(events) if e[:2] == ('simulation','stopped'))
                gui_signal = next(i for i,e in enumerate(events) if e[:2] == ('gui',15))
                self.assertLess(sim_stop, gui_signal)

    def test_partial_startup_failure_still_stops_the_simulation(self):
        code, result, events = self.run_scenario('gui_spawn_error')
        self.assertEqual((code, result['reason']), (1, 'launcher_error'))
        self.assertIn('simulation', [event[0] for event in events])

    def test_interrupt_between_launches_does_not_start_gui(self):
        code, result, events = self.run_scenario('startup_interrupt')
        self.assertEqual(code, 130)
        self.assertIsNone(result['gui_returncode'])
        self.assertFalse(any(event[0]=='gui' for event in events))

    def test_missing_display_or_install_never_starts_processes(self):
        with patch.object(launcher.sys, 'platform', 'linux'), patch.object(launcher.subprocess, 'Popen') as popen:
            with patch.dict(os.environ, {'DISPLAY':''}), contextlib.redirect_stderr(io.StringIO()):
                self.assertEqual(launcher.main([]), 2)
            with patch.dict(os.environ, {'DISPLAY':':0'}), patch.object(launcher.Path, 'is_file', return_value=False), contextlib.redirect_stderr(io.StringIO()):
                self.assertEqual(launcher.main([]), 2)
            popen.assert_not_called()

    def test_signal_handler_only_records_first_request(self):
        supervisor = launcher.Supervisor('.', '.')
        supervisor.request_stop(2)
        supervisor.request_stop(15)
        self.assertEqual(supervisor.stop_signal, 2)


@unittest.skipUnless(sys.platform.startswith('linux'), 'requires Linux process groups and flock')
class LinuxOwnershipTests(unittest.TestCase):
    def test_workspace_lock_prevents_duplicates_and_can_be_reacquired(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory)
            with launcher.workspace_lock(path):
                with self.assertRaises(RuntimeError):
                    with launcher.workspace_lock(path):
                        pass
            with launcher.workspace_lock(path):
                self.assertTrue((path/'.launcher.lock').is_file())

    def test_launcher_exit_does_not_hide_a_live_child_in_its_group(self):
        with tempfile.TemporaryDirectory() as directory:
            with (Path(directory)/'child.log').open('w') as stream:
                script = ('import subprocess,sys; '
                          'subprocess.Popen([sys.executable,"-c","import time;time.sleep(60)"])')
                group = launcher.ProcessGroup('owned-test', [sys.executable, '-c', script],
                                              directory, stream, os.environ.copy())
                try:
                    deadline = time.monotonic()+5
                    while group.poll() is None and time.monotonic() < deadline:
                        time.sleep(.02)
                    self.assertEqual(group.poll(), 0)
                    self.assertTrue(group.running())
                    group.send(signal.SIGTERM)
                    deadline = time.monotonic()+5
                    while group.running() and time.monotonic() < deadline:
                        time.sleep(.02)
                    self.assertFalse(group.running())
                finally:
                    if group.running():
                        group.send(signal.SIGKILL)


@unittest.skipUnless(sys.platform.startswith('linux'), 'requires Linux signal forwarding and /proc')
class LinuxLaunchShutdownTests(unittest.TestCase):
    """Real subprocesses model a launcher forwarding INT to its child."""
    def setUp(self):
        temporary = tempfile.TemporaryDirectory()
        self.addCleanup(temporary.cleanup)
        self.root = Path(temporary.name)
        (self.root / 'child.py').write_text('''
import signal, sys, time
from pathlib import Path
mode = sys.argv[1]
stop_at = None
interrupts = 0
def received(signum, frame):
    global stop_at, interrupts
    with Path('child-signals').open('a') as stream:
        stream.write(str(signum) + '\\n')
    if signum == signal.SIGINT:
        interrupts += 1
    if mode != 'ignore':
        stop_at = time.monotonic() + .15
signal.signal(signal.SIGINT, received)
signal.signal(signal.SIGTERM, received)
Path('child-ready').write_text('ready')
while stop_at is None or time.monotonic() < stop_at:
    time.sleep(.01)
sys.exit(0 if interrupts <= 1 else 33)
''', encoding='utf-8')
        (self.root / 'leader.py').write_text('''
import signal, subprocess, sys, time
from pathlib import Path
mode = sys.argv[1]
child = subprocess.Popen([sys.executable, 'child.py', mode])
def received(signum, frame):
    with Path('leader-signals').open('a') as stream:
        stream.write(str(signum) + '\\n')
    if signum == signal.SIGINT:
        child.send_signal(signum)
signal.signal(signal.SIGINT, received)
signal.signal(signal.SIGTERM, received)
while not Path('child-ready').exists():
    time.sleep(.01)
Path('leader-ready').write_text('ready')
if mode == 'early_exit':
    sys.exit(7)
while child.poll() is None:
    time.sleep(.01)
sys.exit(child.returncode)
''', encoding='utf-8')

    def wait_for(self, predicate, seconds=5):
        deadline = time.monotonic() + seconds
        while not predicate() and time.monotonic() < deadline:
            time.sleep(.01)
        self.assertTrue(predicate(), (self.root / 'process.log').read_text())

    def start(self, mode):
        stream = (self.root / 'process.log').open('w')
        self.addCleanup(stream.close)
        group = launcher.ProcessGroup('launch-stub', [sys.executable, 'leader.py', mode],
                                      self.root, stream, os.environ.copy())

        def cleanup():
            if group.running():
                group.send(signal.SIGKILL)
                self.wait_for(lambda: not group.running())

        self.addCleanup(cleanup)
        self.wait_for(lambda: (self.root / 'leader-ready').is_file())
        return group

    def stop(self, group, grace=1):
        supervisor = launcher.Supervisor(self.root, self.root, stop_grace_seconds=grace)
        with contextlib.redirect_stdout(io.StringIO()):
            supervisor._stop_group(group, leader_first=True)
        self.assertFalse(group.running())
        return supervisor

    def test_forwarding_launcher_delivers_exactly_one_interrupt_to_child(self):
        group = self.start('forward')
        supervisor = self.stop(group)
        self.assertEqual(group.poll(), 0)
        self.assertEqual((self.root / 'child-signals').read_text().splitlines(), ['2'])
        self.assertEqual((self.root / 'leader-signals').read_text().splitlines(), ['2'])
        self.assertFalse(supervisor.escalations)

    def test_exited_leader_skips_interrupt_and_terminates_orphan(self):
        group = self.start('early_exit')
        self.wait_for(lambda: group.poll() is not None)
        self.assertEqual(group.poll(), 7)
        self.assertTrue(group.running())
        supervisor = self.stop(group)
        self.assertEqual((self.root / 'child-signals').read_text().splitlines(), ['15'])
        self.assertFalse((self.root / 'leader-signals').exists())
        self.assertFalse(supervisor.escalations)

    def test_ignored_signals_escalate_to_owned_group_kill(self):
        group = self.start('ignore')
        supervisor = self.stop(group, grace=.3)
        self.assertEqual(group.poll(), -signal.SIGKILL)
        self.assertEqual(supervisor.escalations, ['launch-stub'])
        self.assertEqual((self.root / 'child-signals').read_text().splitlines(), ['2', '15'])
        self.assertEqual((self.root / 'leader-signals').read_text().splitlines(), ['2', '15'])


if __name__ == '__main__':
    unittest.main()
