#!/usr/bin/env python3
"""One-off sensor validation in an already sourced, isolated ROS workspace."""
import argparse
from contextlib import ExitStack
from datetime import datetime, timezone
import json
import os
from pathlib import Path
import re
import signal
import shutil
import socket
import subprocess
import sys
import time
import uuid


def utc_now():
    return datetime.now(timezone.utc).isoformat(timespec="seconds")


def emit(record):
    try:
        print(json.dumps(record), flush=True)
    except OSError:
        pass  # A closed SSH output pipe must never prevent owned-group cleanup.


def wait_first_depth(simulation, stop, timeout=90):
    import rclpy
    from rclpy.context import Context
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.qos import qos_profile_sensor_data
    from rclpy.signals import SignalHandlerOptions
    from sensor_msgs.msg import Image

    context = Context()
    rclpy.init(args=[], context=context, signal_handler_options=SignalHandlerOptions.NO)
    node = executor = None
    received = []
    started = time.monotonic()
    try:
        node = rclpy.create_node("navsense_sensor_ready_" + uuid.uuid4().hex[:8], context=context)
        executor = SingleThreadedExecutor(context=context)
        executor.add_node(node)

        def receive(message):
            if not received:
                received.append({"topic": "/camera/depth/image_raw",
                                 "width": message.width, "height": message.height,
                                 "encoding": message.encoding, "step": message.step,
                                 "data_bytes": len(message.data),
                                 "is_bigendian": message.is_bigendian,
                                 "frame_id": message.header.frame_id,
                                 "stamp_ns": message.header.stamp.sec * 1_000_000_000 +
                                             message.header.stamp.nanosec})

        node.create_subscription(Image, "/camera/depth/image_raw", receive, qos_profile_sensor_data)
        deadline = started + timeout
        while not received:
            if stop[0] is not None:
                raise RuntimeError("stop requested while waiting for depth")
            if simulation.poll() is not None:
                raise RuntimeError("simulation launcher exited before the first depth frame")
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                raise TimeoutError("no depth frame within 90 wall seconds")
            executor.spin_once(timeout_sec=min(0.2, remaining))
        received[0]["wait_wall_s"] = time.monotonic() - started
        return received[0]
    finally:
        if executor is not None:
            executor.shutdown(timeout_sec=2)
        if node is not None:
            node.destroy_node()
        context.try_shutdown()


def owned_members(group):
    """Read only processes in our private group, for shutdown evidence."""
    members = []
    for directory in Path("/proc").iterdir():
        if not directory.name.isdecimal():
            continue
        try:
            fields = (directory / "stat").read_text().rsplit(")", 1)[1].split()
            if int(fields[2]) != group.pgid or fields[0] in {"Z", "X"}:
                continue
            member = {"pid": int(directory.name), "ppid": int(fields[1]),
                      "pgid": int(fields[2]), "state": fields[0]}
            member["command"] = (directory / "cmdline").read_bytes().replace(b"\0", b" ").decode("utf-8", errors="replace")
            member["signal_masks"] = {line.split(":", 1)[0]: line.split(":", 1)[1].strip()
                for line in (directory / "status").read_text().splitlines()
                if line.startswith(("SigBlk:", "SigIgn:", "SigCgt:"))}
            members.append(member)
        except (OSError, ValueError, IndexError):
            continue  # Processes may disappear between /proc reads.
    return members


def launch_shutdown_evidence(path):
    """Audit launch's own children, not just the signals this harness sent."""
    result = {"log": str(path), "ok": False, "issues": [],
              "started_children": [], "clean_children": []}
    try:
        lines = path.read_text(encoding="utf-8", errors="replace").splitlines()
    except OSError as error:
        result["issues"].append({"kind": "unreadable_log", "text": str(error)})
        return result
    started = {}
    completed = set()
    clean = set()
    for number, raw_line in enumerate(lines, 1):
        line = re.sub(r"\x1b\[[0-9;]*m", "", raw_line)
        start = re.search(r"\[([^\]]+)\]: process started with pid", line)
        if start:
            started[start[1]] = number
        finished = re.search(r"\[([^\]]+)\]: process has finished cleanly", line)
        if finished:
            clean.add(finished[1])
            completed.add(finished[1])
        died = re.search(r"\[([^\]]+)\]: process has died .*exit code (-?\d+)", line)
        if died:
            completed.add(died[1])
            result["issues"].append({"kind": "child_exit", "child": died[1],
                                     "returncode": int(died[2]), "line": number, "text": raw_line})
        if re.search(r"failed to terminate|escalating to SIG(?:TERM|KILL)|sending signal ['\"]SIG(?:TERM|KILL)", line):
            result["issues"].append({"kind": "internal_escalation", "line": number, "text": raw_line})
    for name in sorted(started.keys() - completed):
        result["issues"].append({"kind": "unconfirmed_child_exit", "child": name,
                                 "line": started[name], "text": lines[started[name] - 1]})
    if not started:
        result["issues"].append({"kind": "missing_child_records", "text": "no launch child startup records"})
    result["started_children"] = sorted(started)
    result["clean_children"] = sorted(clean)
    result["ok"] = not result["issues"]
    return result


def stop_group(group):
    result = {"name": group.name, "pgid": group.pgid, "signals": [], "stopped": False}
    try:
        for signum, grace in ((signal.SIGINT, 10), (signal.SIGTERM, 10), (signal.SIGKILL, 5)):
            if not group.running():
                break
            stage = {"signal": signal.Signals(signum).name, "grace_s": grace, "at": utc_now()}
            leader_only = group.name == "simulation" and signum == signal.SIGINT
            stage["target"] = "launch_leader" if leader_only else "owned_process_group"
            stage["members_before"] = owned_members(group)
            result["signals"].append(stage)
            emit({"event": "stop_group", "name": group.name,
                  "signal": stage["signal"], "target": stage["target"], "at": stage["at"]})
            if leader_only:
                # ROS launch forwards SIGINT itself. killpg(SIGINT) gave each
                # node one direct SIGINT and a second forwarded SIGINT, killing
                # nodes during cleanup in the sensor-audit-network evidence.
                if group.poll() is not None:
                    stage["leader_already_exited"] = True
                    stage["stopped_within_grace"] = False
                    stage["members_after"] = owned_members(group)
                    continue  # Remaining orphans still get bounded TERM/KILL.
                group.process.send_signal(signum)
            else:
                group.send(signum)
            deadline = time.monotonic() + grace
            while group.running() and time.monotonic() < deadline:
                time.sleep(0.1)
            stage["stopped_within_grace"] = not group.running()
            stage["members_after"] = owned_members(group)
        result["stopped"] = not group.running()
        result["returncode"] = group.poll()
        result["graceful"] = (result["stopped"] and len(result["signals"]) <= 1
                              and result["returncode"] == 0)
    except Exception as error:
        result["error"] = type(error).__name__ + ": " + str(error)
        result["graceful"] = False
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--workspace", type=Path, default=Path(__file__).resolve().parents[1])
    parser.add_argument("--report-dir", type=Path)
    args = parser.parse_args()
    workspace = args.workspace.resolve(strict=True)
    if sys.platform != "linux":
        parser.error("run this one-off check in the Ubuntu VM")
    sys.path.insert(0, str(workspace / "scripts"))
    from system_supervisor import ProcessGroup

    run_id = datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%SZ") + "-" + uuid.uuid4().hex[:8]
    directory = args.report_dir or workspace / "output" / ("sensor-probe-" + run_id)
    if not directory.is_absolute():
        directory = workspace / directory
    directory = directory.resolve()
    directory.mkdir(parents=True, exist_ok=False)
    emit({"event": "run_directory", "path": str(directory)})
    lifecycle = {"run_id": run_id, "workspace": str(workspace), "started_at": utc_now(),
                 "stage": "preflight", "probe_ok": False, "groups": [], "exit_code": 1}
    owned = []
    stop = [None]

    def request_stop(signum, _frame):
        if stop[0] is None:
            stop[0] = signum

    previous = {signum: signal.getsignal(signum)
                for signum in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP)}
    for signum in previous:
        signal.signal(signum, request_stop)

    with ExitStack() as streams:
        try:
            from ament_index_python.packages import get_package_share_directory
            if not os.environ.get("DISPLAY"):
                raise RuntimeError("the real graphical session DISPLAY must be supplied")
            xauthority = Path(os.environ.get("XAUTHORITY", ""))
            if not xauthority.is_file() or not os.access(xauthority, os.R_OK):
                raise RuntimeError("a readable graphical session XAUTHORITY file must be supplied")
            domain = os.environ.get("ROS_DOMAIN_ID")
            if domain is None or not domain.isdecimal() or not 0 <= int(domain) <= 232:
                raise RuntimeError("an explicit isolated ROS_DOMAIN_ID must be supplied")
            perception_share = Path(get_package_share_directory("obstacle_perception")).resolve()
            perception_share.relative_to(workspace)
            tb3_share = Path(get_package_share_directory("turtlebot3_gazebo"))
            get_package_share_directory("nav2_bringup")
            get_package_share_directory("gazebo_ros")
            # Refuse an occupied master port; never attach to or stop another simulator.
            with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as port_check:
                port_check.bind(("127.0.0.1", 11347))
            # Respect the per-run parent setting: forcing loopback-only with
            # Cyclone can exhaust participant discovery indices in this launch.
            environment = dict(os.environ, TURTLEBOT3_MODEL="waffle",
                               ROS_LOCALHOST_ONLY=os.environ.get("ROS_LOCALHOST_ONLY", "0"),
                               GAZEBO_MASTER_URI="http://127.0.0.1:11347",
                               ROS_LOG_DIR=str(directory / "ros-logs"), PYTHONUNBUFFERED="1")
            environment["GAZEBO_MODEL_PATH"] = str(tb3_share / "models") + os.pathsep + environment.get("GAZEBO_MODEL_PATH", "")
            # The readiness subscriber lives in this process; match the owned children.
            os.environ.update({key: environment[key] for key in
                               ("ROS_LOCALHOST_ONLY", "ROS_LOG_DIR")})
            lifecycle["environment"] = {key: environment.get(key) for key in
                ("ROS_DOMAIN_ID", "ROS_LOCALHOST_ONLY", "DISPLAY", "XAUTHORITY", "TURTLEBOT3_MODEL",
                 "GAZEBO_MASTER_URI", "GAZEBO_MODEL_PATH", "RMW_IMPLEMENTATION")}
            lifecycle["perception_share"] = str(perception_share)
            lifecycle["stage"] = "prepare"
            preparation_log = streams.enter_context((directory / "prepare.log").open("x", encoding="utf-8"))

            def prepare(script):
                completed = subprocess.run([sys.executable, str(workspace / "scripts" / script)],
                    cwd=workspace, env=environment, capture_output=True, text=True,
                    timeout=30, check=False)
                preparation_log.write(script + "\n" + completed.stdout + completed.stderr + "\n")
                preparation_log.flush()
                if completed.returncode:
                    raise RuntimeError(script + " failed; see prepare.log")
                if stop[0] is not None:
                    raise RuntimeError("stop requested while preparing simulation")
                generated = Path(completed.stdout.strip().splitlines()[-1]).resolve(strict=True)
                generated.relative_to(workspace)
                return generated

            parameters = prepare("prepare_simulation.py")
            robot_sdf = prepare("prepare_sensor_model.py")
            shutil.copyfile(parameters, directory / "nav2_vm.yaml")
            shutil.copyfile(robot_sdf, directory / "waffle_depth.model")
            parameters = directory / "nav2_vm.yaml"
            robot_sdf = directory / "waffle_depth.model"
            command = ["ros2", "launch", str(workspace / "src/obstacle_perception/launch/system_simulation.launch.py"),
                       "params_file:=" + str(parameters), "robot_sdf:=" + str(robot_sdf),
                       "slam:=False", "headless:=True", "use_rviz:=False"]
            lifecycle.update(launch_command=command, parameters=str(parameters), robot_sdf=str(robot_sdf))
            lifecycle["stage"] = "launch"
            simulation_log = streams.enter_context((directory / "simulation.log").open("x", encoding="utf-8"))
            simulation = ProcessGroup("simulation", command, workspace, simulation_log, environment)
            owned.append(simulation)
            lifecycle["simulation_pgid"] = simulation.pgid
            emit({"event": "simulation_started", "pgid": simulation.pgid})
            lifecycle["stage"] = "wait_first_depth"
            lifecycle["first_depth"] = wait_first_depth(simulation, stop)
            emit({"event": "first_depth", **lifecycle["first_depth"]})
            lifecycle["stage"] = "probe"
            probe_output = directory / "sensor-report.json"
            probe_command = [sys.executable, str(workspace / "src/obstacle_perception/test/check_simulation_perception.py"),
                             "--duration", "60", "--output", str(probe_output)]
            lifecycle["probe_command"] = probe_command
            probe_log = streams.enter_context((directory / "probe.log").open("x", encoding="utf-8"))
            probe = ProcessGroup("probe", probe_command, workspace, probe_log, environment)
            owned.append(probe)
            lifecycle["probe_pgid"] = probe.pgid
            deadline = time.monotonic() + 75
            while probe.poll() is None:
                if stop[0] is not None:
                    raise RuntimeError("stop requested while sampling")
                if simulation.poll() is not None:
                    raise RuntimeError("simulation launcher exited while sampling")
                if time.monotonic() >= deadline:
                    raise TimeoutError("sensor probe exceeded 75 wall seconds")
                time.sleep(0.1)
            lifecycle["probe_returncode"] = probe.poll()
            if probe.poll() != 0:
                raise RuntimeError("sensor probe failed; see probe.log and sensor-report.json if present")
            report = json.loads(probe_output.read_text(encoding="utf-8"))
            if report.get("ok") is not True:
                raise RuntimeError("sensor report did not confirm synchronized nonempty observations")
            if simulation.poll() is not None:
                raise RuntimeError("simulation launcher exited before cleanup")
            lifecycle["probe_ok"] = True
            lifecycle["stage"] = "sampled"
        except Exception as error:
            lifecycle["error"] = type(error).__name__ + ": " + str(error)
            emit({"event": "failed", "stage": lifecycle["stage"], "error": lifecycle["error"]})
        finally:
            lifecycle["groups"] = [stop_group(group) for group in reversed(owned)]
            if any(group.name == "simulation" for group in owned):
                evidence = launch_shutdown_evidence(directory / "simulation.log")
                lifecycle["launch_shutdown_evidence"] = evidence
                for group in lifecycle["groups"]:
                    if group["name"] == "simulation":
                        group["graceful"] = group["graceful"] and evidence["ok"]
            lifecycle["all_owned_groups_stopped"] = all(group["stopped"] for group in lifecycle["groups"])
            lifecycle["graceful_shutdown"] = all(group["graceful"] for group in lifecycle["groups"])
            lifecycle["stop_signal"] = stop[0]
            lifecycle["finished_at"] = utc_now()
            lifecycle["exit_code"] = (0 if lifecycle["probe_ok"] and
                lifecycle["all_owned_groups_stopped"] and lifecycle["graceful_shutdown"] and
                stop[0] is None and "error" not in lifecycle else 1)
            with (directory / "lifecycle.json").open("x", encoding="utf-8") as stream:
                json.dump(lifecycle, stream, ensure_ascii=False, allow_nan=False, indent=2)
                stream.write("\n")
            for signum, handler in previous.items():
                signal.signal(signum, handler)
            emit({"event": "finished", "exit_code": lifecycle["exit_code"],
                  "all_owned_groups_stopped": lifecycle["all_owned_groups_stopped"],
                  "report_dir": str(directory)})
    return lifecycle["exit_code"]


if __name__ == "__main__":
    raise SystemExit(main())
