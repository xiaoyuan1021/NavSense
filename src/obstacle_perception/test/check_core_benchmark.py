#!/usr/bin/env python3
"""Exercise the real benchmark CLI and independently verify its report files."""
import argparse
import csv
import json
import math
from pathlib import Path
import statistics
import subprocess
import tempfile
import unittest


class BenchmarkCLI(unittest.TestCase):
    executable = None

    def setUp(self):
        self.temporary = tempfile.TemporaryDirectory(prefix="navsense-benchmark-")
        self.addCleanup(self.temporary.cleanup)
        self.root = Path(self.temporary.name)

    def run_cli(self, *arguments):
        return subprocess.run(
            [str(self.executable), *map(str, arguments)],
            capture_output=True, text=True, timeout=120, check=False,
        )

    def report(self, name, samples, seed=42):
        directory = self.root / name
        result = self.run_cli("--output-dir", directory, "--samples", samples,
                              "--warmup", 0, "--seed", seed)
        self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
        summary = json.loads((directory / "summary.json").read_text(encoding="utf-8"))
        with (directory / "frames.csv").open(newline="", encoding="utf-8") as stream:
            rows = list(csv.DictReader(stream))
        self.assertIs(summary["complete"], True)
        self.assertEqual(summary["scope"], "synthetic_core_only")
        self.assertEqual(summary["samples_per_implementation"], samples)
        self.assertEqual(summary["seed"], seed)
        self.assertEqual(len(rows), 2 * samples)
        self.assertEqual({run["implementation"] for run in summary["runs"]}, {"hand", "pcl"})
        for run in summary["runs"]:
            frames = [row for row in rows if row["implementation"] == run["implementation"]]
            self.assertEqual(len(frames), samples)
            self.assertEqual([int(row["sample"]) for row in frames], list(range(samples)))
            for row in frames:
                self.assertEqual(int(row["points_in"]), summary["scene"]["points"])
                self.assertEqual(int(row["points_after_filter"]), summary["scene"]["points"])
                self.assertEqual(int(row["points_ground"]), summary["scene"]["ground_points"])
                self.assertEqual(int(row["obstacles"]), 2)
                self.assertEqual(int(row["clusters"]), 2)
                self.assertGreaterEqual(float(row["call_ms"]), float(row["total_ms"]))
                stages = sum(float(row[field]) for field in
                             ("filter_ms", "ground_ms", "cluster_ms", "features_ms"))
                self.assertGreaterEqual(float(row["total_ms"]) + 1e-9, stages)
            self.assertEqual(set(run["timing_statistics"]),
                             {"tf_ms", "filter_ms", "ground_ms", "cluster_ms",
                              "features_ms", "total_ms", "call_ms"})
            for field, reported in run["timing_statistics"].items():
                values = sorted(float(row[field]) for row in frames)
                self.assertTrue(all(math.isfinite(value) and value >= 0 for value in values))
                expected = {"median": statistics.median(values),
                            "p95": values[math.ceil(0.95 * samples) - 1], "max": max(values)}
                for name, value in expected.items():
                    self.assertAlmostEqual(reported[name], value, delta=1e-9 * max(1, value))
        self.assertFalse((directory / "summary.json.tmp").exists())
        return directory, summary

    def test_reports_recompute_from_raw_samples(self):
        self.report("single", 1)
        # With 22 samples nearest-rank P95 is the second-largest value,
        # and the median averages two values. Tiny samples only check P95=max.
        self.report("multiple", 22)

    def test_seed_reproduces_input_and_changes_geometry(self):
        _, first = self.report("first", 1, seed=42)
        _, repeat = self.report("repeat", 1, seed=42)
        _, changed = self.report("changed", 1, seed=43)
        key = "fingerprint_fnv1a64_xyz_float32"
        self.assertEqual(first["scene"][key], repeat["scene"][key])
        self.assertNotEqual(first["scene"][key], changed["scene"][key])

    def test_existing_output_is_preserved(self):
        directory, _ = self.report("existing", 1)
        original = {path.name: path.read_bytes() for path in directory.iterdir()}
        result = self.run_cli("--output-dir", directory, "--samples", 1, "--warmup", 0)
        self.assertNotEqual(result.returncode, 0)
        self.assertIn("overwrite", result.stderr)
        self.assertEqual({path.name: path.read_bytes() for path in directory.iterdir()}, original)

    def test_invalid_arguments_do_not_create_output(self):
        cases = [("--samples", "0"), ("--samples", "-1"), ("--samples", "10001"),
                 ("--samples", "1.5"), ("--warmup", "1001"), ("--seed", "4294967296"),
                 ("--unknown", "1"), ("--seed",)]
        for index, arguments in enumerate(cases):
            with self.subTest(arguments=arguments):
                directory = self.root / f"invalid-{index}"
                result = self.run_cli("--output-dir", directory, *arguments)
                self.assertNotEqual(result.returncode, 0)
                self.assertFalse(directory.exists())


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--executable", required=True, type=Path)
    args = parser.parse_args()
    BenchmarkCLI.executable = args.executable.resolve(strict=True)
    unittest.main(argv=[__file__], verbosity=2)
