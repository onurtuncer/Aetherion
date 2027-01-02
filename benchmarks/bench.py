#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
# License-Filename: LICENSE
"""Run, record and compare Aetherion's benchmarks (ADR-0017).

    bench.py kernels --build build/bench --out runs/a          Google Benchmark kernels
    bench.py steps   --build build/bench --out runs/a          every fmi2DoStep of the F-16 plant
    bench.py perf    --build build/bench --out runs/a          the same steps under `perf stat`
    bench.py compare runs/a runs/b                             two recorded runs
    bench.py ab --baseline build/a --candidate build/b --out runs   alternating runs of two builds

Every run directory holds a manifest: what was run, on what, with what. `compare` refuses runs that differ in it, runs
with a failed step, and runs whose results differ. Python 3.9 or later, no packages. See doc/howto/measure_performance.rst.
"""
import argparse
import csv
import hashlib
import json
import math
import os
import platform
import re
import shutil
import statistics
import subprocess
import sys
import tempfile
import xml.etree.ElementTree as ElementTree
import zipfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
SCHEMA = 1

# Dryden turbulence for W20 = 8 m/s above 1000 ft: DrydenLowAltitudeParameters() at its upper limit of 1000 ft, where
# all three intensities are 0.1 W20 and all three lengths 1000 ft.
TURBULENCE = {**{f"turb.sigma_{k}_mps": 0.8 for k in "uvw"}, **{f"turb.L_{k}_m": 304.8 for k in "uvw"}, "turb.seed": 1.0}
# F16Plant's defaults are case 11: trimmed level flight. The controls stay at trim.
WORKLOADS = {
    "case11-calm-10ms": {"step_s": 0.01, "steps": 20000, "parameters": {}},
    "case11-w20-8-10ms": {"step_s": 0.01, "steps": 20000, "parameters": TURBULENCE},
    "case11-calm-4ms": {"step_s": 0.004, "steps": 50000, "parameters": {}},
    "case11-w20-8-4ms": {"step_s": 0.004, "steps": 50000, "parameters": TURBULENCE},
    "rocket-10ms": {"fmu": "TwoStageRocket", "step_s": 0.01, "steps": 20000, "parameters": {}},
}
KERNEL_FLAGS = {"benchmark_repetitions": 10, "benchmark_min_warmup_time": 0.2, "benchmark_min_time": "0.2s",
                "benchmark_enable_random_interleaving": "true"}
# Runs that differ in one of these measure different things.
COMPARABLE = ("kind", "workload", "cpu", "cpus_allowed", "governor", "system", "compiler", "flags", "build_type", "tracy")
EVENTS = ("cycles", "instructions", "branches", "branch-misses")


class BenchError(RuntimeError):
    """A run or a comparison that must not produce a number."""


# --- what a run was made with -----------------------------------------------------------------------------------------


def output_of(*command):
    try:
        return subprocess.run(command, capture_output=True, text=True, check=True, cwd=ROOT).stdout.strip()
    except (OSError, subprocess.CalledProcessError):
        return None


def sha256(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def read(path):
    try:
        return Path(path).read_text(encoding="utf-8").strip()
    except OSError:
        return None


def cpu_model():
    text = read("/proc/cpuinfo")
    match = re.search(r"^model name\s*:\s*(.+)$", text, re.MULTILINE) if text else None
    return match.group(1) if match else platform.processor() or platform.machine()


def cmake_cache(build):
    text = read(Path(build) / "CMakeCache.txt")
    if text is None:
        raise BenchError(f"{build} is not a CMake build directory")
    return dict(re.findall(r"^([A-Za-z0-9_.-]+):[A-Z]+=(.*)$", text, re.MULTILINE))


def manifest(kind, build, workload, invocation):
    cache = cmake_cache(build)
    build_type = cache.get("CMAKE_BUILD_TYPE", "")
    compiler = cache.get("CMAKE_CXX_COMPILER", "")
    version = output_of(compiler, "--version") if compiler else None
    return {
        "schema": SCHEMA,
        "kind": kind,
        "workload": workload,
        "commit": output_of("git", "rev-parse", "HEAD"),
        "uncommitted_changes": bool(output_of("git", "status", "--porcelain", "--untracked-files=no")),
        "build": str(Path(build).resolve()),
        "build_type": build_type,
        "flags": " ".join(filter(None, (cache.get("CMAKE_CXX_FLAGS"), cache.get(f"CMAKE_CXX_FLAGS_{build_type.upper()}")))),
        "compiler": version.splitlines()[0] if version else compiler,
        "tracy": cache.get("AETHERION_ENABLE_TRACY", "OFF") == "ON",
        "cpu": cpu_model(),
        "cpus_allowed": sorted(os.sched_getaffinity(0)) if hasattr(os, "sched_getaffinity") else None,
        "governor": read("/sys/devices/system/cpu/cpu0/cpufreq/scaling_governor"),
        "system": f"{platform.system()} {platform.release()}",
        "load_before": os.getloadavg() if hasattr(os, "getloadavg") else None,
        "invocation": invocation,
        "python": platform.python_version(),
    }


def program(build, name):
    for directory in (Path(build) / "benchmarks", Path(build) / "benchmarks" / "Release"):
        for candidate in (directory / name, directory / f"{name}.exe"):
            if candidate.is_file():
                return candidate
    raise BenchError(f"{name} is not built in {build}: configure with -DAETHERION_BUILD_BENCHMARKS=ON")


def write_json(path, value):
    Path(path).write_text(json.dumps(value, indent=2) + "\n", encoding="utf-8")


def read_json(path):
    try:
        return json.loads(Path(path).read_text(encoding="utf-8"))
    except OSError as e:
        raise BenchError(f"no recorded run: {e}") from e


# --- steps of an FMU --------------------------------------------------------------------------------------------------


class Fmu:
    """An unpacked FMU: what the step host needs to know of its modelDescription.xml."""

    def __init__(self, archive, directory):
        self.archive = Path(archive)
        if not self.archive.is_file():
            raise BenchError(f"{archive} is not built")
        with zipfile.ZipFile(archive) as z:
            z.extractall(directory)
        self.directory = Path(directory)
        root = ElementTree.parse(self.directory / "modelDescription.xml").getroot()
        self.guid = root.get("guid")
        self.version = root.get("version")
        self.identifier = root.find("CoSimulation").get("modelIdentifier")
        self.references, self.outputs, self.start = {}, [], {}
        for v in root.find("ModelVariables"):
            real = v.find("Real")
            if real is None:
                continue
            self.references[v.get("name")] = v.get("valueReference")
            if v.get("causality") == "output":
                self.outputs.append(v.get("name"))
            if v.get("causality") == "parameter" and real.get("start") is not None:
                self.start[v.get("name")] = float(real.get("start"))

    def library(self):
        system = {"Linux": ("linux64", ".so"), "Windows": ("win64", ".dll"), "Darwin": ("darwin64", ".dylib")}
        folder, suffix = system[platform.system()]
        return self.directory / "binaries" / folder / (self.identifier + suffix)

    def host_arguments(self, workload, steps, prefix):
        unknown = workload["parameters"].keys() - self.references.keys()
        if unknown:
            raise BenchError(f"the FMU has no parameter {sorted(unknown)}")
        arguments = ["--library", self.library(), "--guid", self.guid, "--resources",
                     (self.directory / "resources").resolve().as_uri(), "--prefix", prefix, "--step", workload["step_s"],
                     "--steps", steps]
        for name, value in workload["parameters"].items():
            arguments += ["--set", f"{self.references[name]}={value!r}"]
        for name in self.outputs:
            arguments += ["--output", self.references[name]]
        return [str(a) for a in arguments]


def quantile(ordered, q):
    """The smallest sample that at least a fraction q of all samples does not exceed (no interpolation)."""
    return ordered[max(0, math.ceil(q * len(ordered)) - 1)]


def summarise(samples, step_s):
    """Statistics of the wall and CPU times [ns] of all steps, outliers included."""
    result = {"steps": len(samples), "failed_steps": [s["step"] for s in samples if s["status"] not in (0, 1)]}
    interval = step_s * 1e9
    for key in ("wall_ns", "cpu_ns"):
        ordered = sorted(s[key] for s in samples)
        result[key] = {"median": statistics.median(ordered), "p95": quantile(ordered, 0.95), "p99": quantile(ordered, 0.99),
                       "max": ordered[-1], "mean": statistics.fmean(ordered)}
    result["over_interval"] = sum(s["wall_ns"] > interval for s in samples)
    slowest = sorted(samples, key=lambda s: -s["wall_ns"])[:5]
    result["slowest"] = [{k: s[k] for k in ("step", "wall_ns", "cpu_ns")} for s in slowest]
    return result


def read_samples(path):
    with open(path, encoding="utf-8") as f:
        return [{k: int(v) for k, v in row.items()} for row in csv.DictReader(f)]


def run_steps(build, out, workload_name, steps=None, delay=None, pause=0.0, wrap=None, kind="steps"):
    """Runs the step host into the directory `out`. `wrap(command)` may run it inside another program."""
    workload = dict(WORKLOADS[workload_name])
    model = workload.get("fmu", "F16Plant")
    count = steps or workload["steps"]
    out = Path(out)
    out.mkdir(parents=True, exist_ok=True)
    archive = Path(build) / "models" / "fmi2" / model / f"{model}.fmu"
    host = program(build, "aetherion_step_host")
    with tempfile.TemporaryDirectory(prefix="aetherion_bench_", ignore_cleanup_errors=True) as directory:
        fmu = Fmu(archive, directory)
        command = [str(host), *fmu.host_arguments(workload, count, out / "run")]
        if delay:
            command += ["--delay-step", str(delay[0]), "--delay", str(delay[1])]
        if pause:
            command += ["--pause", str(pause)]
        m = manifest(kind, build, {"name": workload_name, "step_s": workload["step_s"], "steps": count,
                                   "parameters": workload["parameters"]}, command)
        # The parameters as they were, defaults included: solver tolerances, seed, step limits.
        m["fmu"] = {"sha256": sha256(archive), "version": fmu.version, "outputs": fmu.outputs,
                    "parameters": {**fmu.start, **workload["parameters"]}}
        write_json(out / "manifest.json", m)
        extra = wrap(command) if wrap else None
        if not wrap:
            subprocess.run(command, check=True)
    samples = read_samples(out / "run.steps.csv")
    result = summarise(samples, workload["step_s"])
    result["host"] = read_json(out / "run.run.json")
    result["outputs_sha256"] = sha256(out / "run.outputs.f64")
    if extra is not None:
        result["perf"] = extra
    write_json(out / "result.json", result)
    return result


def real_time_factor(result, step_s):
    """Simulated time over computing time of the median step. CPU time: a busy computer must not fail a check."""
    return step_s * 1e9 / result["cpu_ns"]["median"]


def print_steps(result):
    print(f"{'':10}{'median':>9}{'p95':>9}{'p99':>9}{'max':>9}{'mean':>9}  [ms]")
    for key, name in (("wall_ns", "wall"), ("cpu_ns", "CPU")):
        print(f"{name:10}" + "".join(f"{result[key][q] / 1e6:9.3f}" for q in ("median", "p95", "p99", "max", "mean")))
    host = result["host"]
    print(f"{result['steps']} steps, {result['over_interval']} longer than the communication interval, "
          f"{len(result['failed_steps'])} failed; initialisation {host['initialisation_ns'] / 1e6:.0f} ms, apart")
    print(f"context switches {host['voluntary_switches']} voluntary, {host['involuntary_switches']} involuntary; "
          f"{host['cpu_migrations']} CPU migrations (-1: not available)")


# --- perf stat --------------------------------------------------------------------------------------------------------


def parse_perf(text):
    """`perf stat -x,` output. An event without a valid count has the value None and says why: never zero."""
    events = {}
    for line in text.splitlines():
        fields = line.split(",")
        if line.startswith("#") or len(fields) < 5:
            continue
        value, _, name, run_time, share = fields[:5]
        name = re.sub(r":[a-zA-Z]+$", "", name)
        if value.startswith("<"):
            events[name] = {"value": None, "reason": value.strip("<>")}
        else:
            events[name] = {"value": float(value), "time_running_ns": int(float(run_time)), "running_percent": float(share)}
            if float(share) <= 0.0:
                events[name] = {"value": None, "reason": "never scheduled"}
    return events


def perf_report(events, steps):
    """Counts per step, and ratios of counts that both exist. Missing stays missing."""
    def value(name):
        return events.get(name, {}).get("value")

    missing = {n: events.get(n, {}).get("reason", "not reported") for n in EVENTS if value(n) is None}
    report = {"events": events, "missing": missing, "steps": steps,
              "per_step": {n: value(n) / steps for n in EVENTS if value(n) is not None},
              "multiplexed": sorted(n for n, e in events.items() if e.get("running_percent", 100.0) < 99.9)}
    if value("cycles") and value("instructions") is not None:
        report["instructions_per_cycle"] = value("instructions") / value("cycles")
    if value("branches") and value("branch-misses") is not None:
        report["branch_miss_ratio"] = value("branch-misses") / value("branches")
    return report


def perf_wrapper(out, steps):
    """Counts the step loop only: perf starts disabled, and the host switches it on and off."""
    perf = shutil.which("perf")
    if perf is None:
        raise BenchError("perf is not installed; no hardware counts were taken")

    def run(command):
        control, ack = os.pipe(), os.pipe()
        text = Path(out) / "perf.csv"
        try:
            for fd in (control[0], ack[1], control[1], ack[0]):
                os.set_inheritable(fd, True)
            subprocess.run([perf, "stat", "-x", ",", "-o", str(text), "-e", ",".join(e + ":u" for e in EVENTS), "--delay=-1",
                            "--control", f"fd:{control[0]},{ack[1]}", "--", *command, "--perf-control", str(control[1]),
                            "--perf-ack", str(ack[0])], check=True, close_fds=False)
        except subprocess.CalledProcessError as e:
            raise BenchError(f"perf stat failed (status {e.returncode}); no hardware counts were taken") from e
        finally:
            for fd in (*control, *ack):
                os.close(fd)
        report = perf_report(parse_perf(text.read_text(encoding="utf-8")), steps)
        report["scope"] = "user mode, step loop only"
        report["perf_event_paranoid"] = read("/proc/sys/kernel/perf_event_paranoid")
        report["perf_version"] = output_of(perf, "--version")
        return report

    return run


def print_perf(report):
    for name in EVENTS:
        if name in report["per_step"]:
            print(f"{name:16}{report['per_step'][name]:14.0f} per step")
        else:
            print(f"{name:16}{'missing':>14} ({report['missing'][name]})")
    for key, name in (("instructions_per_cycle", "instructions per cycle"), ("branch_miss_ratio", "branch misses per branch")):
        if key in report:
            print(f"{name}: {report[key]:.4f}")
    if report["multiplexed"]:
        print("scaled estimates, because the counters were shared: " + ", ".join(report["multiplexed"]))


# --- kernels ----------------------------------------------------------------------------------------------------------


def run_kernels(build, out, flags=None, select=None):
    out = Path(out)
    out.mkdir(parents=True, exist_ok=True)
    flags = {**KERNEL_FLAGS, **(flags or {})}
    command = [str(program(build, "aetherion_kernels")), f"--benchmark_out={out / 'kernels.json'}", "--benchmark_out_format=json",
               *(f"--{k}={v}" for k, v in flags.items())]
    if select:
        command.append(f"--benchmark_filter={select}")
    write_json(out / "manifest.json", manifest("kernels", build, {"name": "kernels", "flags": flags, "filter": select}, command))
    subprocess.run(command, check=True, stdout=subprocess.DEVNULL)
    times, errors = kernel_times(read_json(out / "kernels.json"))
    if errors:
        raise BenchError("kernels returned wrong results: " + "; ".join(f"{k}: {v}" for k, v in errors.items()))
    return times


def kernel_times(document):
    """Name -> CPU time per item [ns] of every repetition, and name -> error."""
    scale = {"ns": 1.0, "us": 1e3, "ms": 1e6, "s": 1e9}
    times, errors = {}, {}
    for b in document["benchmarks"]:
        if b.get("error_occurred"):
            errors[b["run_name"]] = b.get("error_message", "")
        elif b["run_type"] == "iteration":
            # items_per_second is measured on CPU time
            per_item = 1e9 / b["items_per_second"] if b.get("items_per_second") else b["cpu_time"] * scale[b["time_unit"]]
            times.setdefault(b["run_name"], []).append(per_item)
    return times, errors


def spread(values):
    """Median and median absolute deviation."""
    m = statistics.median(values)
    return m, statistics.median(abs(v - m) for v in values)


def print_kernels(times):
    print(f"{'kernel':36}{'median':>12}{'MAD':>10}  [ns CPU time per item], repetitions")
    for name, values in times.items():
        m, d = spread(values)
        print(f"{name:36}{m:12.1f}{d:10.1f}  {len(values)}")


# --- comparison -------------------------------------------------------------------------------------------------------


def check_comparable(a, b):
    different = [k for k in COMPARABLE if a.get(k) != b.get(k)]
    if different:
        raise BenchError("the runs are not comparable, they differ in: "
                         + "; ".join(f"{k} ({a.get(k)!r} and {b.get(k)!r})" for k in different))
    if a.get("tracy"):
        raise BenchError("the runs were made with trace zones compiled in; measure times in a build without them")


def check_outputs(a, b, names, tolerance):
    """Equal trajectories, bit for bit, or within a stated relative tolerance of each output's largest value."""
    x, y = Path(a).read_bytes(), Path(b).read_bytes()
    if x == y:
        return "identical bit for bit"
    if len(x) != len(y):
        raise BenchError("the runs have a different number of results; the times say nothing")
    width = len(names)
    u, v = memoryview(x).cast("d"), memoryview(y).cast("d")
    worst, where = 0.0, None
    for i, name in enumerate(names):
        p, q = u[i::width], v[i::width]
        size = max(max(map(abs, p)), 1e-300)
        difference = max(math.inf if math.isnan(s - t) else abs(s - t) for s, t in zip(p, q)) / size
        if difference > worst:
            worst, where = difference, name
    if tolerance is None or worst > tolerance:
        raise BenchError(f"the results differ, most in '{where}' by {worst:.3g} of its largest value; a faster wrong answer is "
                         "no speedup" + ("" if tolerance is None else f" (tolerance {tolerance:g})"))
    return f"within {worst:.3g} of each output's largest value"


def compare(a, b, tolerance=None):
    """The candidate `b` against the baseline `a`, as printable lines."""
    a, b = Path(a), Path(b)
    ma, mb = read_json(a / "manifest.json"), read_json(b / "manifest.json")
    check_comparable(ma, mb)
    lines = [f"baseline {ma['commit']}{'+' if ma['uncommitted_changes'] else ''}, "
             f"candidate {mb['commit']}{'+' if mb['uncommitted_changes'] else ''}"]
    if ma["kind"] == "kernels":
        ta, ea = kernel_times(read_json(a / "kernels.json"))
        tb, eb = kernel_times(read_json(b / "kernels.json"))
        if ea or eb:
            raise BenchError("a kernel returned wrong results")
        lines.append(f"{'kernel':36}{'baseline':>12}{'candidate':>12}{'ratio':>8}{'noise':>8}")
        for name in ta.keys() & tb.keys() if set(ta) != set(tb) else ta:
            (x, dx), (y, dy) = spread(ta[name]), spread(tb[name])
            lines.append(f"{name:36}{x:12.1f}{y:12.1f}{y / x:8.3f}{(dx / x + dy / y):8.3f}")
        for name in sorted(set(ta) ^ set(tb)):
            lines.append(f"{name:36}only in one run")
        return lines
    ra, rb = read_json(a / "result.json"), read_json(b / "result.json")
    for name, r in (("baseline", ra), ("candidate", rb)):
        if r["failed_steps"] or r["host"]["steps_done"] != r["host"]["steps_requested"]:
            raise BenchError(f"the {name} has a failed step ({r['failed_steps'][:3]}); its times say nothing")
    if ma["fmu"]["parameters"] != mb["fmu"]["parameters"]:
        raise BenchError("the runs used different parameters (solver settings, seed or start point)")
    if ma["fmu"]["outputs"] != mb["fmu"]["outputs"]:
        raise BenchError("the FMUs have different outputs; their results cannot be compared")
    lines.append("results: " + check_outputs(a / "run.outputs.f64", b / "run.outputs.f64", ma["fmu"]["outputs"], tolerance))
    if ma["kind"] == "perf":
        lines.append(f"{'per step':16}{'baseline':>14}{'candidate':>14}{'ratio':>8}")
        for name in EVENTS:
            x, y = ra["perf"]["per_step"].get(name), rb["perf"]["per_step"].get(name)
            if x and y:
                lines.append(f"{name:16}{x:14.0f}{y:14.0f}{y / x:8.3f}")
            else:
                lines.append(f"{name:16}{'missing in one or both runs':>28}")
        return lines
    lines.append(f"{'[ms]':14}{'baseline':>10}{'candidate':>10}{'ratio':>8}")
    for key, clock in (("wall_ns", "wall"), ("cpu_ns", "CPU")):
        for q in ("median", "p95", "p99", "max"):
            x, y = ra[key][q], rb[key][q]
            lines.append(f"{clock + ' ' + q:14}{x / 1e6:10.3f}{y / 1e6:10.3f}{y / x if x else math.nan:8.3f}")
    lines.append(f"{'over interval':14}{ra['over_interval']:10}{rb['over_interval']:10}")
    # The same step does the same work in both runs: pairing takes the variation between steps out.
    sa, sb = read_samples(a / "run.steps.csv"), read_samples(b / "run.steps.csv")
    paired = sorted(y["cpu_ns"] / x["cpu_ns"] for x, y in zip(sa, sb) if x["cpu_ns"] > 0)
    if paired:
        lines.append(f"CPU time of the same step, candidate over baseline: median {statistics.median(paired):.3f}, "
                     f"middle half {quantile(paired, 0.25):.3f} to {quantile(paired, 0.75):.3f}")
    return lines


def alternate(baseline, candidate, out, workload, steps, rounds, tolerance=None):
    """Baseline and candidate in turn after one discarded run of each, so that a drift of the machine hits both."""
    out = Path(out)
    ratios = {"median": [], "p99": []}
    text = []
    for name, build in (("baseline", baseline), ("candidate", candidate)):
        run_steps(build, out / "warmup" / name, workload, steps)
    for r in range(rounds):
        order = (("baseline", baseline), ("candidate", candidate))
        pair = {name: run_steps(build, out / f"round{r}" / name, workload, steps) for name, build in order[:: 1 if r % 2 == 0 else -1]}
        text = compare(out / f"round{r}" / "baseline", out / f"round{r}" / "candidate", tolerance)  # refuses what it must
        for q in ratios:
            ratios[q].append(pair["candidate"]["cpu_ns"][q] / pair["baseline"]["cpu_ns"][q])
    lines = [text[1], f"{rounds} rounds, candidate over baseline, CPU time per step:"]
    for q, values in ratios.items():
        lines.append(f"  {q}: {statistics.median(values):.3f} (rounds {min(values):.3f} to {max(values):.3f})")
    write_json(out / "ratios.json", ratios)
    return lines


# --- command line -----------------------------------------------------------------------------------------------------


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    commands = ap.add_subparsers(dest="command", required=True)

    def common(name, help_text):
        p = commands.add_parser(name, help=help_text)
        p.add_argument("--build", required=True, help="build directory")
        p.add_argument("--out", required=True, help="directory for the run")
        return p

    kernels = common("kernels", "Google Benchmark kernels")
    kernels.add_argument("--filter", help="regular expression for the kernels")
    kernels.add_argument("--quick", action="store_true", help="one repetition of one iteration: a smoke test, not a measurement")
    for name, help_text in (("steps", "every fmi2DoStep of a plant FMU"), ("perf", "the same steps under perf stat")):
        p = common(name, help_text)
        p.add_argument("--workload", choices=WORKLOADS, default="case11-w20-8-10ms")
        p.add_argument("--steps", type=int, help="fewer steps than the workload has")
        if name == "steps":
            p.add_argument("--pause", type=float, default=0.0, help="wait before the first step [s], to connect a viewer")
            p.add_argument("--min-real-time-factor", type=float, help="exit status 1 if the median step is slower than this many times real time")
    p = commands.add_parser("compare", help="two recorded runs")
    p.add_argument("baseline")
    p.add_argument("candidate")
    p.add_argument("--tolerance", type=float, help="accept results that differ by this fraction (default: identical)")
    p = commands.add_parser("ab", help="alternating runs of two builds")
    p.add_argument("--baseline", required=True)
    p.add_argument("--candidate", required=True)
    p.add_argument("--out", required=True)
    p.add_argument("--workload", choices=WORKLOADS, default="case11-w20-8-10ms")
    p.add_argument("--steps", type=int)
    p.add_argument("--rounds", type=int, default=5)
    p.add_argument("--tolerance", type=float)
    a = ap.parse_args(argv)
    try:
        if a.command == "kernels":
            quick = {"benchmark_repetitions": 1, "benchmark_min_warmup_time": 0, "benchmark_min_time": "1x"} if a.quick else None
            print_kernels(run_kernels(a.build, a.out, quick, a.filter))
        elif a.command == "steps":
            result = run_steps(a.build, a.out, a.workload, a.steps, pause=a.pause)
            print_steps(result)
            factor = real_time_factor(result, WORKLOADS[a.workload]["step_s"])
            print(f"{factor:.0f} times real time (median CPU time)")
            if a.min_real_time_factor and factor < a.min_real_time_factor:
                print(f"too slow: at least {a.min_real_time_factor:g} times real time is required (ADR-0025)", file=sys.stderr)
                return 1
            return 1 if result["failed_steps"] else 0
        elif a.command == "perf":
            steps = a.steps or WORKLOADS[a.workload]["steps"]
            result = run_steps(a.build, a.out, a.workload, steps, wrap=perf_wrapper(a.out, steps), kind="perf")
            print_perf(result["perf"])
        elif a.command == "compare":
            print("\n".join(compare(a.baseline, a.candidate, a.tolerance)))
        else:
            print("\n".join(alternate(a.baseline, a.candidate, a.out, a.workload, a.steps, a.rounds, a.tolerance)))
    except (BenchError, subprocess.CalledProcessError) as e:
        print(f"bench.py: {e}", file=sys.stderr)
        return 2
    return 0


if __name__ == "__main__":
    sys.exit(main())
