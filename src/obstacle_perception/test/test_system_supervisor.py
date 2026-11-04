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
        self.scenario.events.append((self.name, signum, self.scenario.now))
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


if __name__ == '__main__':
    unittest.main()
