#!/usr/bin/env python3
"""Check parameter failures and lifecycle against a real ROS node executable.

Source ROS and the built workspace first. The default checks use only Python's
standard library. --check-read-only additionally uses the installed rclpy.
"""
import argparse
import importlib.util
import os
from pathlib import Path
import signal
import subprocess
import tempfile
import time
import unittest
import uuid


INVALID_CASES = (
    ("short_roi_min", "roi_min", "[0.0, 1.0]"),
    ("short_roi_max", "roi_max", "[1.0, 2.0]"),
    ("reversed_roi", "roi_min", "[7.0, -1.5, -0.3]"),
    ("negative_cluster_radius", "cluster_tolerance", "-0.1"),
    ("negative_ground_distance", "ground_distance_threshold", "-0.1"),
    ("unsupported_ground_method", "ground_method", "unknown"),
    ("unsupported_cluster_method", "cluster_method", "unknown"),
    ("unsupported_input_mode", "input_mode", "depth"),
    ("unsupported_thread_count", "thread_count", "2"),
    ("negative_seed", "random_seed", "-1"),
    ("seed_above_uint32", "random_seed", "4294967296"),
    ("iterations_above_int32", "ground_max_iterations", "2147483648"),
    ("cluster_min_above_int32", "cluster_min_points", "2147483648"),
    ("cluster_max_above_int32", "cluster_max_points", "2147483648"),
    ("obstacle_limit_above_int32", "max_obstacles", "2147483648"),
    ("obstacle_limit_below_int32", "max_obstacles", "-2147483649"),
)


class NodeParameters(unittest.TestCase):
    executable = None
    domain_id = None
    check_read_only = False
    startup_timeout = 15.0

    def setUp(self):
        self.temporary = tempfile.TemporaryDirectory(prefix="navsense-node-parameters-")
        self.addCleanup(self.temporary.cleanup)
        self.directory = Path(self.temporary.name)
        self.namespace = f"/navsense_parameter_check_{os.getpid()}_{uuid.uuid4().hex[:8]}"
        self.node_name = "parameter_subject"
        self.environment = dict(os.environ, ROS_DOMAIN_ID=str(self.domain_id),
                                ROS_LOCALHOST_ONLY="1", RCUTILS_COLORIZED_OUTPUT="0",
                                ROS_LOG_DIR=str(self.directory / "ros-logs"))

    def command(self, *parameters):
        command = [str(self.executable), "--ros-args", "-r", f"__ns:={self.namespace}",
                   "-r", f"__node:={self.node_name}"]
        for parameter in parameters:
            command.extend(("-p", parameter))
        return command

    def assert_normal_exit(self, returncode, output, *, success):
        if success:
            self.assertEqual(returncode, 0, output)
        else:
            # Popen returns negative POSIX signal numbers directly; shells can
            # encode them as 128+signal. Large Windows exception codes also fail.
            self.assertGreater(returncode, 0, output)
            self.assertLess(returncode, 128, output)
        self.assertNotRegex(output.lower(),
                            r"segmentation fault|core dumped|terminate called|\baborted\b")

    def reject(self, field, value):
        try:
            result = subprocess.run(self.command(f"{field}:={value}"),
                                    env=self.environment, stdout=subprocess.PIPE,
                                    stderr=subprocess.STDOUT, text=True, errors="replace",
                                    timeout=self.startup_timeout, check=False)
        except subprocess.TimeoutExpired as error:
            self.fail(f"invalid {field} did not exit within {self.startup_timeout}s: {error.output!r}")
        self.assert_normal_exit(result.returncode, result.stdout, success=False)
        self.assertIn(field, result.stdout, result.stdout)
        self.assertNotIn("obstacle_perception started.", result.stdout)

    @staticmethod
    def cleanup_process(process):
        if process.poll() is None:
            process.send_signal(signal.SIGINT)
            try:
                process.wait(timeout=5)
            except subprocess.TimeoutExpired:
                process.kill()
                process.wait(timeout=5)

    def start_valid(self):
        log = self.directory / "node.log"
        # Read through a separate file descriptor so polling cannot change the
        # child's write offset, and use a file to avoid a full stdout pipe.
        with log.open("wb") as stream:
            process = subprocess.Popen(self.command(), env=self.environment,
                                       stdout=stream, stderr=subprocess.STDOUT)
        self.addCleanup(self.cleanup_process, process)
        deadline = time.monotonic() + self.startup_timeout
        while time.monotonic() < deadline:
            output = log.read_text(encoding="utf-8", errors="replace")
            self.assertIsNone(process.poll(), f"valid node exited during startup:\n{output}")
            if "obstacle_perception started." in output:
                return process, log
            time.sleep(0.05)
        self.fail(f"valid node did not become ready:\n{log.read_text(errors='replace')}")

    def stop_valid(self, process, log):
        self.assertIsNone(process.poll(), log.read_text(errors="replace"))
        process.send_signal(signal.SIGINT)
        try:
            returncode = process.wait(timeout=5)
        except subprocess.TimeoutExpired:
            self.fail(f"node did not exit after SIGINT:\n{log.read_text(errors='replace')}")
        self.assert_normal_exit(returncode, log.read_text(errors="replace"), success=True)

    def test_default_parameters_start_and_sigint_exit(self):
        process, log = self.start_valid()
        self.stop_valid(process, log)

    def test_runtime_parameter_is_read_only(self):
        if not self.check_read_only:
            self.skipTest("enable --check-read-only for the optional real rclpy service check")
        if importlib.util.find_spec("rclpy") is None:
            self.skipTest("rclpy is not installed or the ROS environment was not sourced")
        import rclpy
        from rclpy.context import Context
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.parameter import Parameter
        from rcl_interfaces.srv import DescribeParameters, GetParameters, SetParameters

        process, log = self.start_valid()
        context = Context()
        # rclpy reads these environment variables at initialization. Restore
        # them during cleanup; spawned subjects use the explicit env above.
        original = {key: os.environ.get(key) for key in
                    ("ROS_DOMAIN_ID", "ROS_LOCALHOST_ONLY", "ROS_LOG_DIR")}
        for key in original:
            os.environ[key] = self.environment[key]

        def restore_environment():
            for key, value in original.items():
                if value is None:
                    os.environ.pop(key, None)
                else:
                    os.environ[key] = value

        self.addCleanup(restore_environment)
        rclpy.init(args=[], context=context)
        self.addCleanup(context.try_shutdown)
        probe = rclpy.create_node("parameter_probe", namespace=self.namespace, context=context)
        self.addCleanup(probe.destroy_node)
        executor = SingleThreadedExecutor(context=context)
        self.addCleanup(executor.shutdown, timeout_sec=5)
        prefix = f"{self.namespace}/{self.node_name}"

        def call(service_type, suffix, request):
            client = probe.create_client(service_type, prefix + "/" + suffix)
            try:
                self.assertTrue(client.wait_for_service(timeout_sec=self.startup_timeout),
                                f"service unavailable: {suffix}\n{log.read_text(errors='replace')}")
                future = client.call_async(request)
                rclpy.spin_until_future_complete(probe, future, executor=executor,
                                                timeout_sec=self.startup_timeout)
                self.assertTrue(future.done(), f"service timed out: {suffix}")
                if future.exception() is not None:
                    raise future.exception()
                self.assertIsNotNone(future.result(), f"empty service result: {suffix}")
                return future.result()
            finally:
                probe.destroy_client(client)

        field = "cluster_tolerance"
        descriptor = call(DescribeParameters, "describe_parameters",
                          DescribeParameters.Request(names=[field]))
        self.assertEqual(len(descriptor.descriptors), 1)
        self.assertTrue(descriptor.descriptors[0].read_only)
        before = call(GetParameters, "get_parameters", GetParameters.Request(names=[field]))
        self.assertEqual(len(before.values), 1)
        self.assertAlmostEqual(before.values[0].double_value, 0.15)
        update = call(SetParameters, "set_parameters", SetParameters.Request(parameters=[
            Parameter(field, value=0.25).to_parameter_msg()]))
        self.assertEqual(len(update.results), 1)
        self.assertFalse(update.results[0].successful)
        self.assertRegex(update.results[0].reason.lower(), r"read.?only")
        after = call(GetParameters, "get_parameters", GetParameters.Request(names=[field]))
        self.assertEqual(after.values, before.values)
        self.stop_valid(process, log)


def rejection_test(field, value):
    def check(self):
        self.reject(field, value)
    return check


for case_name, case_field, case_value in INVALID_CASES:
    setattr(NodeParameters, "test_reject_" + case_name, rejection_test(case_field, case_value))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--executable", required=True, type=Path)
    parser.add_argument("--domain-id", type=int, choices=range(102),
                        default=80 + os.getpid() % 20)
    parser.add_argument("--check-read-only", action="store_true")
    args = parser.parse_args()
    if os.name != "posix":
        parser.error("this real ROS/SIGINT check targets Linux (run in the Ubuntu environment)")
    try:
        NodeParameters.executable = args.executable.resolve(strict=True)
    except OSError as error:
        parser.error(str(error))
    if not NodeParameters.executable.is_file() or not os.access(NodeParameters.executable, os.X_OK):
        parser.error("--executable must name an executable file")
    NodeParameters.domain_id = args.domain_id
    NodeParameters.check_read_only = args.check_read_only
    print(f"Real node parameter check: ROS_DOMAIN_ID={args.domain_id}, localhost only", flush=True)
    unittest.main(argv=[__file__], verbosity=2)
