#!/usr/bin/env python3
"""Run the mapping process group for the lifetime of the workbench's stdin pipe."""
import os
from pathlib import Path
import select
import signal
import sys

from system_supervisor import Supervisor, workspace_lock


def owner_closed(timeout):
    """Only EOF means stop. The workbench retains the write end while running."""
    fd = sys.stdin.fileno()
    readable, _, _ = select.select([fd], [], [], timeout)
    return bool(readable) and not os.read(fd, 4096)


class MappingSession(Supervisor):
    def run(self, pipe_closed=owner_closed):
        requested = False
        try:
            if self.stop_signal is not None or pipe_closed(0):
                self.log('工作台已请求停止，取消启动建图。')
                return 0
            self.simulation = self.group_factory(
                '建图仿真', ['bash', str(self.workspace / 'scripts/run_simulation.sh'), 'slam:=True'],
                self.workspace, sys.stdout, dict(os.environ, PYTHONUNBUFFERED='1'))
            self.log(f'启动建图仿真，进程组 {self.simulation.pgid}')
            while self.stop_signal is None:
                code = self.simulation.poll()
                if code is not None:
                    self.log(f'建图仿真提前退出，启动程序退出码 {code}。')
                    break
                if pipe_closed(0.2):
                    requested = True
                    break
            if self.stop_signal is not None:
                requested = True
            if requested:
                self.log('已收到停止请求，等待建图仿真退出。')
        except (OSError, RuntimeError, ValueError) as exc:
            self.log(f'建图仿真运行失败：{exc}')
        finally:
            # Includes descendants that outlive ros2 launch. The workspace lock
            # remains held throughout graceful shutdown and any escalation.
            self._stop_group(self.simulation, leader_first=True)
        if requested and not self.escalations:
            self.log('建图仿真已停止。')
            return 0
        self.log('建图仿真异常结束，所属进程组已清理。')
        return 1


def main():
    if not sys.platform.startswith('linux'):
        print('请在 Ubuntu 工作台中启动建图。', flush=True)
        return 2
    root = Path(__file__).resolve().parents[1]
    directory = root / 'output/system'
    session = MappingSession(root, directory)
    previous = {}
    try:
        for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
            previous[sig] = signal.signal(sig, session.request_stop)
        with workspace_lock(directory):
            return session.run()
    except (RuntimeError, OSError) as exc:
        session.log(f'无法运行建图会话：{exc}')
        return 2
    finally:
        for sig, handler in previous.items():
            signal.signal(sig, handler)


if __name__ == '__main__':
    sys.exit(main())
