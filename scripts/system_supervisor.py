#!/usr/bin/env python3
"""Foreground desktop launcher; no daemon, ROS imports or extra Python packages.

Each launch script owns a private process group. A GUI cancellation timeout is
never reported as a successful navigation stop: stop the simulator group first,
confirm no live members remain, and only then force the GUI to exit.
"""
import argparse
from contextlib import contextmanager
from datetime import datetime, timezone
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import sys
import time
import uuid


def positive_seconds(value):
    number = float(value)
    if not math.isfinite(number) or not 0 < number <= 120:
        raise argparse.ArgumentTypeError('timeout must be greater than 0 and at most 120 seconds')
    return number


@contextmanager
def workspace_lock(directory):
    import fcntl  # This launcher deliberately targets Linux desktop sessions.
    directory.mkdir(parents=True, exist_ok=True)
    # Keep this inode after unlocking; unlinking creates a duplicate-lock race.
    with (directory / '.launcher.lock').open('a+', encoding='utf-8') as lock:
        try:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            raise RuntimeError('本工程已经有一套系统正在运行，请先关闭原来的窗口。') from None
        lock.seek(0)
        lock.truncate()
        lock.write(str(os.getpid()) + '\n')
        lock.flush()
        try:
            yield
        finally:
            fcntl.flock(lock, fcntl.LOCK_UN)


class ProcessGroup:
    """Only signal the private group created by this Popen invocation."""
    def __init__(self, name, command, workspace, logfile, environment):
        self.name = name
        self.process = subprocess.Popen(command, cwd=workspace, env=environment,
            stdin=subprocess.DEVNULL, stdout=logfile, stderr=subprocess.STDOUT,
            start_new_session=True)
        self.pgid = self.process.pid

    def poll(self):
        return self.process.poll()

    def running(self):
        self.poll()  # Reap our direct child even while its descendants remain.
        try:
            os.killpg(self.pgid, 0)
        except ProcessLookupError:
            return False
        # A dead orphan awaiting init's reap cannot execute or drive Gazebo.
        # /proc also avoids mistaking launcher exit for the whole group exiting.
        for directory in Path('/proc').iterdir():
            if not directory.name.isdigit():
                continue
            try:
                stat = (directory / 'stat').read_text()
            except (FileNotFoundError, ProcessLookupError):
                continue
            fields = stat.rsplit(')', 1)[1].split()
            if int(fields[2]) == self.pgid and fields[0] not in {'Z', 'X'}:
                return True
        return False

    def send(self, signum):
        if self.running():
            try:
                os.killpg(self.pgid, signum)
            except ProcessLookupError:
                pass

    def send_leader(self, signum):
        """Notify our direct child; a ROS launch leader forwards SIGINT itself."""
        if self.poll() is not None:
            return False
        try:
            self.process.send_signal(signum)
        except ProcessLookupError:
            return False
        return True


class Supervisor:
    def __init__(self, workspace, log_directory, *, gui_grace_seconds=20,
                 stop_grace_seconds=8, group_factory=ProcessGroup,
                 clock=time.monotonic, sleep=time.sleep):
        self.workspace, self.log_directory = Path(workspace), Path(log_directory)
        self.gui_grace, self.stop_grace = gui_grace_seconds, stop_grace_seconds
        self.group_factory, self.clock, self.sleep = group_factory, clock, sleep
        self.simulation = self.gui = None
        self.stop_signal = None
        self.reason = 'starting'
        self.escalations = []
        self.gui_wait_expired = False
        self._logs = []
        self._supervisor_log = None

    def request_stop(self, signum, frame=None):
        # Signal handlers never reenter process creation or cleanup.
        if self.stop_signal is None:
            self.stop_signal = signum

    def log(self, message):
        line = datetime.now(timezone.utc).isoformat(timespec='seconds') + ' ' + message
        try:
            print(line, flush=True)
        except OSError:
            pass  # A closed terminal/pipe must not interrupt process cleanup.
        if self._supervisor_log is not None:
            try:
                self._supervisor_log.write(line + '\n')
                self._supervisor_log.flush()
            except OSError:
                pass

    def _start(self, name, script, arguments=()):
        stream = (self.log_directory / (name + '.log')).open('w', encoding='utf-8')
        self._logs.append(stream)
        environment = os.environ.copy()
        environment.update(PYTHONUNBUFFERED='1', ROS_LOG_DIR=str(self.log_directory / 'ros'))
        group = self.group_factory(name, ['bash', str(self.workspace / 'scripts' / script), *arguments],
                                   self.workspace, stream, environment)
        setattr(self, name, group)  # Retain ownership before any logging can fail.
        self.log(f'启动 {name}，进程组 {group.pgid}')
        return group

    def _wait(self, group, seconds):
        deadline = self.clock() + seconds
        while group is not None and group.running():
            if self.clock() >= deadline:
                return False
            self.sleep(min(.1, max(0, deadline-self.clock())))
        return True

    def _stop_group(self, group, first_signal=signal.SIGINT, *, leader_first=False):
        if group is None or not group.running():
            return
        signals = (first_signal,) + (() if first_signal == signal.SIGTERM else (signal.SIGTERM,))
        for signum in signals + (signal.SIGKILL,):
            if not group.running():
                return
            leader_only = leader_first and signum == signal.SIGINT
            target = '启动进程' if leader_only else '进程组'
            self.log(f'停止 {group.name}：{signal.Signals(signum).name} → {target}')
            if signum == signal.SIGKILL:
                self.escalations.append(group.name)
            if leader_only:
                # killpg(SIGINT) would hit launch and its children, then launch
                # would send each child a second SIGINT during its cleanup.
                if not group.send_leader(signum):
                    continue  # The leader is gone; clean remaining orphans now.
            else:
                group.send(signum)
            if self._wait(group, self.stop_grace):
                return
        # SIGKILL can still wait on an uninterruptible kernel operation. Keep
        # the lock and GUI alive; never claim the simulator stopped or kill the
        # GUI first. This branch does not detach into a background daemon.
        while group.running():
            self.log(f'{group.name} 停止尚未确认；继续等待，保持启动锁。')
            group.send(signal.SIGKILL)
            self._wait(group, 10)

    def _shutdown(self, cooperative):
        if cooperative and self.gui is not None and self.gui.running():
            self.log('请求界面取消导航并退出，等待真实导航终态。')
            self.gui.send(signal.SIGINT)
            if not self._wait(self.gui, self.gui_grace):
                self.gui_wait_expired = True
                self.log('界面取消/退出未确认；先停止仿真，随后才能强制关闭界面。')
        self._stop_group(self.simulation, leader_first=True)
        # Strict ordering: _stop_group returns only after the entire simulator
        # group has no live members, including orphaned Gazebo/Nav2 children.
        if self.gui is not None and self.gui.running():
            self._stop_group(self.gui, signal.SIGTERM)

    def run(self):
        self.log_directory.mkdir(parents=True, exist_ok=False)
        self._supervisor_log = (self.log_directory / 'supervisor.log').open('w', encoding='utf-8')
        exit_code = 1
        try:
            self.log(f'日志目录：{self.log_directory}')
            self.simulation = self._start('simulation', 'run_simulation.sh')
            if self.stop_signal is None:
                # The dedicated system window creates no detached Console/RViz
                # children, so every process stays in its managed group.
                self.gui = self._start('gui', 'run_gui.sh', ('--system',))
            while self.stop_signal is None:
                if self.simulation.poll() is not None:
                    self.reason = 'simulation_exited'
                    break
                if self.gui.poll() is not None:
                    self.reason = ('gui_closed' if self.gui.poll() == 0 and not self.gui.running()
                                   else 'gui_failed_or_orphaned')
                    break
                self.sleep(.1)
            if self.stop_signal is not None:
                self.reason = signal.Signals(self.stop_signal).name
            cooperative = self.stop_signal is not None
            self._shutdown(cooperative)
            if self.gui_wait_expired or self.escalations:
                exit_code = 1
            elif self.stop_signal is not None:
                exit_code = 128 + self.stop_signal
            elif self.reason == 'gui_closed':
                exit_code = 0
        except Exception as exc:
            self.reason = 'launcher_error'
            self.log(f'启动或运行异常：{exc}')
            self._shutdown(False)
        finally:
            result = {'reason': self.reason, 'exit_code': exit_code,
                      'gui_wait_expired': self.gui_wait_expired,
                      'forced_groups': self.escalations,
                      'simulation_returncode': self.simulation.poll() if self.simulation else None,
                      'gui_returncode': self.gui.poll() if self.gui else None,
                      'simulation_stopped': self.simulation is None or not self.simulation.running(),
                      'gui_stopped': self.gui is None or not self.gui.running()}
            (self.log_directory / 'result.json').write_text(
                json.dumps(result, ensure_ascii=False, indent=2) + '\n', encoding='utf-8')
            self.log(f'本次运行结束：{self.reason}，退出码 {exit_code}')
            for stream in self._logs:
                stream.close()
            self._supervisor_log.close()
        return exit_code


def main(argv=None):
    parser = argparse.ArgumentParser(description='在 Ubuntu 桌面同时启动 NavSense 仿真和界面。')
    parser.add_argument('--gui-grace-seconds', type=positive_seconds, default=20,
                        help='中止时等待界面取消导航的秒数，默认 20')
    parser.add_argument('--stop-grace-seconds', type=positive_seconds, default=8,
                        help='停止进程组时每次升级信号的等待秒数，默认 8')
    args = parser.parse_args(argv)
    workspace = Path(__file__).resolve().parents[1]
    if not sys.platform.startswith('linux'):
        print('请在 Ubuntu 桌面终端运行此入口。', file=sys.stderr)
        return 2
    if not os.environ.get('DISPLAY', '').strip():
        print('没有 DISPLAY，请从 Ubuntu 桌面终端运行。', file=sys.stderr)
        return 2
    required = ['install/setup.bash', 'scripts/run_simulation.sh', 'scripts/run_gui.sh']
    if any(not (workspace / path).is_file() for path in required):
        print('工作区尚未完整编译，请先运行 colcon build。', file=sys.stderr)
        return 2
    directory = workspace / 'output' / 'system'
    try:
        with workspace_lock(directory):
            run_id = datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%SZ') + '-' + uuid.uuid4().hex[:8]
            supervisor = Supervisor(workspace, directory / run_id,
                gui_grace_seconds=args.gui_grace_seconds, stop_grace_seconds=args.stop_grace_seconds)
            previous = {sig: signal.getsignal(sig)
                        for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP)}
            for sig in previous:
                signal.signal(sig, supervisor.request_stop)
            try:
                return supervisor.run()
            finally:
                for sig, handler in previous.items():
                    signal.signal(sig, handler)
    except (OSError, RuntimeError) as exc:
        print(str(exc), file=sys.stderr)
        return 2


if __name__ == '__main__':
    sys.exit(main())
