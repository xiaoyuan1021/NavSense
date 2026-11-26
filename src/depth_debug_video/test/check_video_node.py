#!/usr/bin/env python3
"""Exercise a real ROS depth-video node, HTTP stream, stale state and recovery.

Run in Ubuntu after sourcing ROS and the workspace. Publishes synthetic depth
and obstacle messages; this is not a Gazebo-camera or navigation acceptance.
"""
import argparse
import array
import http.client
import json
import os
from pathlib import Path
import signal
import socket
import struct
import subprocess
import sys
import time


def require(condition, message):
    if not condition:
        raise RuntimeError(message)


def status(port, deadline):
    connection = http.client.HTTPConnection("127.0.0.1", port,
                                           timeout=max(.01, min(1, deadline - time.monotonic())))
    try:
        connection.request("GET", "/status.json")
        response = connection.getresponse()
        require(response.status == 200, f"status endpoint returned {response.status}")
        body = response.read(16385)
        require(len(body) <= 16384, "status response exceeded 16 KiB")
        return json.loads(body)
    finally:
        connection.close()


def read_jpeg(port, path, deadline):
    """Parse the HTTP and multipart headers with an absolute receive deadline."""
    deadline = min(deadline, time.monotonic() + 10)
    pending = bytearray()
    with socket.create_connection(("127.0.0.1", port), timeout=2) as connection:
        connection.sendall(b"GET /stream.mjpg HTTP/1.1\r\nHost: localhost\r\nConnection: close\r\n\r\n")

        def receive():
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                raise TimeoutError("HTTP JPEG deadline exceeded")
            connection.settimeout(min(2, remaining))
            block = connection.recv(65536)
            require(bool(block), "HTTP connection ended before the complete JPEG")
            pending.extend(block)

        def header(limit=4096):
            while True:
                end = pending.find(b"\r\n\r\n")
                if end >= 0:
                    require(end + 4 <= limit, "HTTP header budget exceeded")
                    result = bytes(pending[:end]).decode("ascii").split("\r\n")
                    del pending[:end + 4]
                    return result
                require(len(pending) < limit, "unterminated HTTP header")
                receive()

        outer = header()
        require(outer[0].startswith("HTTP/1.1 200 "), "stream endpoint was not HTTP 200")
        outer_fields = dict(line.split(":", 1) for line in outer[1:])
        content_type = outer_fields.get("Content-Type", "").strip()
        require(content_type.startswith("multipart/x-mixed-replace; boundary="), "missing MJPEG boundary")
        boundary = content_type.split("boundary=", 1)[1].strip().strip('"')
        part = header()
        require(part[0] == "--" + boundary, "multipart boundary mismatch")
        fields = {key.lower(): value.strip() for key, value in
                  (line.split(":", 1) for line in part[1:])}
        require(fields.get("content-type") == "image/jpeg", "part is not image/jpeg")
        length = int(fields["content-length"])
        require(0 < length <= 4 * 1024 * 1024, "JPEG length exceeds budget")
        while len(pending) < length + 2:
            receive()
        require(pending[length:length + 2] == b"\r\n", "missing multipart JPEG trailer")
        path.write_bytes(pending[:length])
        return {"file": path.name, "bytes": length, "sequence": int(fields["x-sequence"]),
                "http_headers": outer, "part_headers": fields}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--executable", required=True, type=Path)
    parser.add_argument("--output-dir", required=True, type=Path)
    parser.add_argument("--port", type=int, default=18180)
    parser.add_argument("--domain-id", type=int, default=91)
    args = parser.parse_args()
    if sys.platform != "linux":
        parser.error("run this integration check in the Ubuntu VM")
    if not args.executable.is_absolute() or not args.executable.is_file():
        parser.error("--executable must be an existing absolute node path")
    if not 1024 <= args.port <= 65535 or not 0 <= args.domain_id <= 232:
        parser.error("port must be 1024..65535 and domain-id 0..232")
    directory = args.output_dir.resolve()
    directory.mkdir(parents=True, exist_ok=False)
    started = time.monotonic()
    deadline = started + 100  # Reserve up to 17 seconds for owned-process cleanup.
    report = {"ok": False, "scope": "synthetic_ros_http_integration", "checks": {},
              "snapshots": {}, "port": args.port, "domain_id": args.domain_id}
    process = context = executor = node = None
    previous_handlers = {}
    node_log = None
    try:
        for signum in (signal.SIGINT, signal.SIGTERM):
            previous_handlers[signum] = signal.getsignal(signum)
            signal.signal(signum, lambda sig, frame: (_ for _ in ()).throw(KeyboardInterrupt(f"signal {sig}")))
        # Refuse an occupied port; never connect to an unrelated existing server.
        with socket.socket() as check:
            check.bind(("127.0.0.1", args.port))
        os.environ["ROS_DOMAIN_ID"] = str(args.domain_id)
        os.environ["ROS_LOCALHOST_ONLY"] = "0"
        import rclpy
        from rclpy.context import Context
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.qos import qos_profile_sensor_data
        from rclpy.signals import SignalHandlerOptions
        from sensor_msgs.msg import Image
        from obstacle_perception_interfaces.msg import Obstacle, ObstacleArray

        command = [str(args.executable), "--ros-args"]
        for parameter in ("image_topic:=/navsense_video_test/depth",
                          "obstacle_topic:=/navsense_video_test/obstacles", f"port:={args.port}",
                          "stale_after_ms:=1000", "use_sim_time:=true"):
            command.extend(("-p", parameter))
        report["command"] = command
        environment = dict(os.environ, ROS_LOG_DIR=str(directory / "ros-logs"), RCUTILS_COLORIZED_OUTPUT="0")
        node_log = (directory / "node.log").open("x", encoding="utf-8")
        process = subprocess.Popen(command, stdin=subprocess.DEVNULL, stdout=node_log,
                                   stderr=subprocess.STDOUT, env=environment, start_new_session=True)
        report["node_pid"] = process.pid
        context = Context()
        rclpy.init(args=[], context=context, domain_id=args.domain_id,
                   signal_handler_options=SignalHandlerOptions.NO)
        node = rclpy.create_node(f"depth_video_probe_{os.getpid()}", context=context)
        executor = SingleThreadedExecutor(context=context)
        executor.add_node(node)
        image_publisher = node.create_publisher(Image, "/navsense_video_test/depth", qos_profile_sensor_data)
        obstacle_publisher = node.create_publisher(ObstacleArray, "/navsense_video_test/obstacles", 1)
        image = Image()
        image.header.frame_id = "camera_depth_optical_frame"
        image.height, image.width, image.step = 120, 160, 640
        image.encoding, image.is_bigendian = "32FC1", 0
        distances = [0.2, 1.2, 2.3, 3.4, 4.5, float("nan")]
        values = [distances[min(5, x * 6 // 160)] for _ in range(120) for x in range(160)]
        image.data = array.array("B", struct.pack("<" + "f" * len(values), *values))
        obstacles = ObstacleArray()
        obstacles.header.frame_id = "base_link"
        obstacle = Obstacle()
        obstacle.distance = 1.25
        obstacles.obstacles = [obstacle]
        obstacles.total_clusters = 1

        def publish(seconds=100, encoding="32FC1"):
            image.header.stamp.sec = obstacles.header.stamp.sec = seconds
            image.header.stamp.nanosec = obstacles.header.stamp.nanosec = 0
            image.encoding = encoding
            image_publisher.publish(image)
            obstacle_publisher.publish(obstacles)

        def wait_status(label, predicate, publisher=None, seconds=20):
            stop = min(deadline, time.monotonic() + seconds)
            last = None
            while time.monotonic() < stop:
                require(process.poll() is None, f"node exited early: {process.returncode}")
                if publisher:
                    publisher()
                executor.spin_once(timeout_sec=.02)
                try:
                    last = status(args.port, stop)
                    if predicate(last):
                        report["snapshots"][label] = last
                        report["checks"][label] = True
                        return last
                except (OSError, http.client.HTTPException):
                    pass  # Startup/discovery is polled within the same deadline.
                time.sleep(.05)
            raise TimeoutError(f"{label} deadline exceeded; last status={last}")

        def decode(record):
            log = directory / (Path(record["file"]).stem + "-decode.log")
            with log.open("x", encoding="utf-8") as stream:
                result = subprocess.run(["gst-launch-1.0", "-q", "filesrc", "location=" + record["file"],
                    "!", "jpegdec", "!", "video/x-raw,format=I420", "!", "videoconvert", "!",
                    "video/x-raw,format=BGR", "!", "fakesink"], cwd=directory,
                    stdout=stream, stderr=subprocess.STDOUT, timeout=max(.01, min(10, deadline-time.monotonic())))
            record["decode_exit"] = result.returncode
            require(result.returncode == 0, f"JPEG decode failed; see {log.name}")

        wait_status("no_input", lambda value: value["state"] == "no_input")
        live = wait_status("live", lambda value: value["state"] == "live" and
            int(value["source_stamp_ns"] or -1) == 100_000_000_000 and
            value["obstacles"]["synchronized"] and value["obstacles"]["age_ms"] < 200, publish)
        require(live["width"] == 160 and live["height"] == 120, "unexpected image dimensions")
        require(live["obstacles"]["count"] == 1 and
                abs(live["obstacles"]["nearest_horizontal_m"] - 1.25) < 1e-6, "obstacle summary mismatch")

        def small_rollback_image_only():
            image.header.stamp.sec, image.header.stamp.nanosec = 99, 950_000_000
            image.encoding = "32FC1"
            image_publisher.publish(image)  # Deliberately retain the previous-generation obstacle.

        small_rollback = wait_status("small_rollback_rejects_old_obstacle", lambda value:
            value["state"] == "live" and value["generation"] > live["generation"] and
            int(value["source_stamp_ns"] or -1) == 99_950_000_000, small_rollback_image_only)
        old_obstacle = small_rollback["obstacles"]
        require(int(old_obstacle["stamp_ns"]) == 100_000_000_000 and old_obstacle["age_ms"] < 1000,
                "small rollback did not retain a fresh previous-generation obstacle")
        require(abs(old_obstacle["image_delta_ms"] + 50) < 1e-6 and not old_obstacle["synchronized"],
                "a 50ms rollback incorrectly reused a previous-generation obstacle")
        first = read_jpeg(args.port, directory / "frame.jpg", deadline)
        report["first_frame"] = first
        decode(first)
        wait_status("stale", lambda value: value["state"] == "stale" and
                    value["source_age_ms"] >= 1000 and not value["obstacles"]["synchronized"], seconds=10)
        recovered = wait_status("rollback_recovery", lambda value: value["state"] == "live" and
            value["generation"] > small_rollback["generation"] and int(value["source_stamp_ns"] or -1) == 10_000_000_000
            and value["obstacles"]["synchronized"], lambda: publish(10))
        second = read_jpeg(args.port, directory / "reconnected.jpg", deadline)
        report["reconnected_frame"] = second
        require(second["sequence"] > first["sequence"], "reconnected stream did not deliver a newer frame")
        decode(second)
        wait_status("invalid_encoding_rejected", lambda value: value["invalid_images"] > recovered["invalid_images"],
                    lambda: publish(10, "unsupported_encoding"))
        report["checks"]["http_reconnect_and_actual_jpeg_decode"] = True
        report["ok"] = True
    except BaseException as error:
        report["error"] = type(error).__name__ + ": " + str(error)
    finally:
        # Prevent a repeated interrupt from abandoning cleanup of our child.
        for signum in previous_handlers:
            signal.signal(signum, signal.SIG_IGN)
        if process is not None:
            report["stop_signals"] = []
            for signum, seconds in ((signal.SIGINT, 10), (signal.SIGTERM, 5), (signal.SIGKILL, 2)):
                if process.poll() is not None:
                    break
                report["stop_signals"].append(signal.Signals(signum).name)
                try:
                    if signum == signal.SIGINT:
                        process.send_signal(signum)
                    else:
                        os.killpg(process.pid, signum)
                    process.wait(timeout=seconds)
                except subprocess.TimeoutExpired:
                    continue
                except ProcessLookupError:
                    pass
            report["node_exit"] = process.poll()
            if process.poll() != 0 or report["stop_signals"] != ["SIGINT"]:
                report["ok"] = False
                report["shutdown_error"] = "node did not exit normally after its first SIGINT"
        try:
            if executor is not None:
                executor.shutdown(timeout_sec=1)
            if node is not None:
                node.destroy_node()
            if context is not None and context.ok():
                context.shutdown()
        except Exception as error:
            report["ok"] = False
            report["cleanup_error"] = str(error)
        if node_log is not None:
            node_log.close()
        for signum, handler in previous_handlers.items():
            signal.signal(signum, handler)
        report["wall_seconds"] = time.monotonic() - started
        (directory / "report.json").write_text(json.dumps(report, indent=2, allow_nan=False) + "\n", encoding="utf-8")
    print(json.dumps({"ok": report["ok"], "output_dir": str(directory), "checks": report["checks"],
                      "node_exit": report.get("node_exit"), "error": report.get("error")}))
    return 0 if report["ok"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
