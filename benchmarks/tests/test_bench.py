#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
# License-Filename: LICENSE
"""Tests of benchmarks/bench.py: statistics, and every case in which it must refuse to give a number (ADR-0017).

    python3 benchmarks/tests/test_bench.py                       the logic alone
    AETHERION_BENCH_BUILD=build/bench python3 ...test_bench.py   also short runs of the real programs
"""
import array
import copy
import json
import os
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path
from unittest import mock

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import bench  # noqa: E402

BUILD = os.environ.get("AETHERION_BENCH_BUILD")
MANIFEST = {"schema": 1, "kind": "steps", "workload": {"name": "w", "step_s": 0.01, "steps": 4, "parameters": {}},
            "commit": "c", "uncommitted_changes": False, "build_type": "Release", "flags": "-O3", "compiler": "g++ 13",
            "tracy": False, "cpu": "X", "cpus_allowed": [0, 1], "governor": None, "system": "Linux 6",
            "fmu": {"parameters": {"solver.abs_tol": 1e-12}, "outputs": ["alt", "roll"]}}


def sample(step, wall_ms, cpu_ms=None, status=0):
    return {"step": step, "wall_ns": int(wall_ms * 1e6), "cpu_ns": int((wall_ms if cpu_ms is None else cpu_ms) * 1e6),
            "status": status}


def record(folder, samples, outputs, manifest=None, requested=None):
    """A run directory as run_steps() leaves it."""
    folder = Path(folder)
    folder.mkdir(parents=True)
    bench.write_json(folder / "manifest.json", manifest or MANIFEST)
    with open(folder / "run.steps.csv", "w", encoding="utf-8") as f:
        f.write("step,wall_ns,cpu_ns,status\n")
        f.writelines(f"{s['step']},{s['wall_ns']},{s['cpu_ns']},{s['status']}\n" for s in samples)
    (folder / "run.outputs.f64").write_bytes(array.array("d", outputs).tobytes())
    result = bench.summarise(samples, 0.01)
    result["host"] = {"steps_requested": requested or len(samples), "steps_done": len(samples)}
    bench.write_json(folder / "result.json", result)
    return folder


class Statistics(unittest.TestCase):
    def test_quantiles_are_samples(self):
        ordered = list(range(1, 101))
        self.assertEqual(bench.quantile(ordered, 0.95), 95)
        self.assertEqual(bench.quantile(ordered, 0.99), 99)
        self.assertEqual(bench.quantile([7], 0.99), 7)

    def test_an_outlier_stays_visible(self):
        r = bench.summarise([sample(k, 2.0) for k in range(999)] + [sample(999, 50.0, 2.0)], 0.01)
        self.assertEqual(r["wall_ns"]["median"], 2e6)
        self.assertEqual(r["wall_ns"]["max"], 50e6)
        self.assertEqual(r["over_interval"], 1)
        self.assertEqual(r["slowest"][0]["step"], 999)
        self.assertEqual(r["cpu_ns"]["max"], 2e6)  # it waited; it did not compute


    def test_waiting_does_not_lower_the_real_time_factor(self):
        r = bench.summarise([sample(k, 5.0, 0.05) for k in range(9)], 0.01)
        self.assertAlmostEqual(bench.real_time_factor(r, 0.01), 200.0)


class Comparison(unittest.TestCase):
    def setUp(self):
        self.dir = tempfile.TemporaryDirectory()
        self.addCleanup(self.dir.cleanup)
        self.root = Path(self.dir.name)
        self.outputs = [3052.0, 0.0, 3052.5, 0.01, 3053.0, 0.02, 3052.0, 0.0]
        self.a = record(self.root / "a", [sample(k, 4.0) for k in range(4)], self.outputs)

    def candidate(self, outputs=None, samples=None, requested=None, **changes):
        return record(self.root / "b", samples or [sample(k, 2.0) for k in range(4)], outputs or self.outputs,
                      {**copy.deepcopy(MANIFEST), **changes}, requested)

    def refused(self, b, why, **options):
        with self.assertRaisesRegex(bench.BenchError, why):
            bench.compare(self.a, b, **options)

    def test_equal_results_give_ratios(self):
        text = "\n".join(bench.compare(self.a, self.candidate()))
        self.assertIn("identical bit for bit", text)
        self.assertRegex(text, r"CPU median +4\.000 +2\.000 +0\.500")
        self.assertIn("median 0.500", text)

    def test_a_faster_wrong_answer_is_no_speedup(self):
        wrong = list(self.outputs)
        wrong[2] += 1e-9
        b = self.candidate(outputs=wrong)
        self.refused(b, "'alt'.*no speedup")
        self.refused(b, "tolerance 1e-15", tolerance=1e-15)
        self.assertIn("within", "\n".join(bench.compare(self.a, b, tolerance=1e-9)))

    def test_a_result_that_is_not_a_number_is_refused(self):
        self.refused(self.candidate(outputs=[float("nan")] + self.outputs[1:]), "'alt' by inf", tolerance=1.0)

    def test_failed_steps_are_refused(self):
        self.refused(self.candidate(samples=[sample(0, 1.0), sample(1, 1.0), sample(2, 1.0), sample(3, 0.1, status=3)]),
                     "candidate has a failed step")

    def test_a_run_that_stopped_early_is_refused(self):
        self.refused(self.candidate(requested=5), "candidate has a failed step")

    def test_incompatible_runs_are_refused(self):
        for change in ({"cpu": "Y"}, {"compiler": "g++ 14"}, {"flags": "-O2"}, {"build_type": "Debug"},
                       {"cpus_allowed": [0]}, {"workload": {**MANIFEST["workload"], "step_s": 0.004}}):
            with self.subTest(change=change):
                b = self.candidate(**change)
                self.refused(b, "not comparable.*" + next(iter(change)))
                for f in b.iterdir():
                    f.unlink()
                b.rmdir()

    def test_other_solver_settings_are_refused(self):
        self.refused(self.candidate(fmu={"parameters": {"solver.abs_tol": 1e-6}, "outputs": ["alt", "roll"]}),
                     "different parameters")

    def test_traced_builds_are_not_timed(self):
        self.a = record(self.root / "traced", [sample(0, 1.0)], self.outputs, {**MANIFEST, "tracy": True})
        self.refused(self.candidate(tracy=True), "trace zones")


class Perf(unittest.TestCase):
    VALID = ("# started on Wed\n\n2800000,,cycles:u,1000000,100.00,,\n5600000,,instructions:u,1000000,100.00,2.00,insn per cycle\n"
             "700000,,branches:u,1000000,100.00,,\n7000,,branch-misses:u,1000000,100.00,1.00,of all branches\n")

    def test_counts_per_step(self):
        r = bench.perf_report(bench.parse_perf(self.VALID), 100)
        self.assertEqual(r["per_step"]["cycles"], 28000)
        self.assertEqual(r["instructions_per_cycle"], 2.0)
        self.assertEqual(r["branch_miss_ratio"], 0.01)
        self.assertEqual(r["missing"], {})

    def test_an_unavailable_counter_is_missing_and_never_zero(self):
        text = ("<not supported>,,cycles:u,0,100.00,,\n5600000,,instructions:u,1000000,100.00,,\n"
                "<not counted>,,branches:u,0,0.00,,\n0,,branch-misses:u,0,0.00,,\n")
        r = bench.perf_report(bench.parse_perf(text), 100)
        self.assertEqual(r["per_step"], {"instructions": 56000})
        self.assertEqual(r["missing"], {"cycles": "not supported", "branches": "not counted", "branch-misses": "never scheduled"})
        self.assertNotIn("instructions_per_cycle", r)
        self.assertNotIn("branch_miss_ratio", r)

    def test_a_true_zero_is_a_count(self):
        r = bench.perf_report(bench.parse_perf(self.VALID.replace("7000,,branch", "0,,branch")), 100)
        self.assertEqual(r["per_step"]["branch-misses"], 0)

    def test_shared_counters_are_named(self):
        r = bench.perf_report(bench.parse_perf(self.VALID.replace("1000000,100.00,,\n5600000", "500000,50.00,,\n5600000")), 100)
        self.assertEqual(r["multiplexed"], ["cycles"])

    def test_no_perf_is_an_error_and_not_a_report(self):
        with mock.patch("shutil.which", return_value=None), self.assertRaisesRegex(bench.BenchError, "not installed"):
            bench.perf_wrapper(".", 1)

    @unittest.skipIf(os.name == "nt", "perf is a Linux tool")
    def test_denied_access_is_an_error_and_not_a_report(self):
        with tempfile.TemporaryDirectory() as t:
            fake = Path(t) / "perf"
            fake.write_text("#!/bin/sh\necho 'Access to performance monitoring is limited' >&2\nexit 255\n")
            fake.chmod(0o755)
            with mock.patch("shutil.which", return_value=str(fake)), self.assertRaisesRegex(bench.BenchError, "status 255"):
                bench.perf_wrapper(t, 1)(["true"])


class Kernels(unittest.TestCase):
    def test_every_repetition_is_kept_and_errors_are_not_times(self):
        document = {"benchmarks": [
            {"run_name": "a", "run_type": "iteration", "cpu_time": 640.0, "time_unit": "ns", "items_per_second": 1e8},
            {"run_name": "a", "run_type": "iteration", "cpu_time": 704.0, "time_unit": "ns", "items_per_second": 5e7},
            {"run_name": "a", "run_type": "aggregate", "cpu_time": 1.0, "time_unit": "ns"},
            {"run_name": "b", "run_type": "iteration", "cpu_time": 2.0, "time_unit": "us"},
            {"run_name": "c", "run_type": "iteration", "error_occurred": True, "error_message": "wrong"}]}
        times, errors = bench.kernel_times(document)
        self.assertEqual(times, {"a": [10.0, 20.0], "b": [2000.0]})
        self.assertEqual(errors, {"c": "wrong"})


@unittest.skipUnless(BUILD, "AETHERION_BENCH_BUILD is not set")
class RealRuns(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.dir = tempfile.TemporaryDirectory()
        cls.addClassCleanup(cls.dir.cleanup)
        cls.root = Path(cls.dir.name)
        cls.first = bench.run_steps(BUILD, cls.root / "first", "case11-w20-8-10ms", 100)

    def test_a_repeated_run_has_the_same_results(self):
        bench.run_steps(BUILD, self.root / "again", "case11-w20-8-10ms", 100)
        self.assertIn("identical bit for bit", "\n".join(bench.compare(self.root / "first", self.root / "again")))
        self.assertEqual(self.first["steps"], 100)

    def test_an_injected_delay_shows_as_waiting(self):
        r = bench.run_steps(BUILD, self.root / "delay", "case11-w20-8-10ms", 100, delay=(42, 0.15))
        self.assertEqual(r["slowest"][0]["step"], 42)
        self.assertGreater(r["wall_ns"]["max"], 150e6)
        self.assertLess(r["slowest"][0]["cpu_ns"], 100e6)
        self.assertGreaterEqual(r["over_interval"], 1)

    def test_a_step_that_is_too_slow_fails(self):
        for required, status in ((1, 0), (1e9, 1)):
            arguments = ["steps", "--build", BUILD, "--out", str(self.root / f"rtf{required:g}"), "--steps", "100"]
            self.assertEqual(bench.main([*arguments, "--min-real-time-factor", str(required)]), status)

    def test_calm_and_turbulent_air_are_not_comparable(self):
        bench.run_steps(BUILD, self.root / "calm", "case11-calm-10ms", 100)
        with self.assertRaisesRegex(bench.BenchError, "workload"):
            bench.compare(self.root / "first", self.root / "calm")

    def test_kernels_return_their_reference_values(self):
        times = bench.run_kernels(BUILD, self.root / "kernels", {"benchmark_repetitions": 1, "benchmark_min_warmup_time": 0,
                                                                 "benchmark_min_time": "1x"})
        self.assertIn("stage_residual/retained_tape", times)
        self.assertEqual(json.loads((self.root / "kernels/manifest.json").read_text())["kind"], "kernels")

    def test_the_host_refuses_an_unknown_option(self):
        r = subprocess.run([bench.program(BUILD, "aetherion_step_host"), "--nonsense", "1"], capture_output=True, text=True)
        self.assertNotEqual(r.returncode, 0)
        self.assertIn("--nonsense", r.stderr)


if __name__ == "__main__":
    unittest.main()
