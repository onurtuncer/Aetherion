.. SPDX-License-Identifier: MIT
.. _adr-0017:

ADR-0017: Performance measurement and profiling
===============================================

:Status: Accepted, implemented except hardware counts and regression thresholds (see :ref:`adr-0017-status`)
:Date: 2026-12-29
:Depends on: :ref:`adr-0001`, :ref:`adr-0005`, :ref:`adr-0006`

Context
-------

The F16Plant investigation in ``TODO.md`` found large changes in the
cost of a step after reducing Jacobian evaluations and reusing CppAD
tapes. The same measurements included long host stalls. A faster kernel
can coexist with missed deadlines, and a slow step can reflect extra
Newton iterations, a tape rebuild or time off the CPU.

For example, if the 99th percentile rises after a DAVE-ML change, first
reproduce the increase on an uninstrumented plant. Trace the slow steps
to locate the phase responsible. If table evaluation dominates, isolate
that kernel and compare the work it performs on identical inputs.

Decision
--------

Adopt three complementary tools at P0. Each answers a different question
about the same versioned workloads.

.. list-table::
   :header-rows: 1

   * - Tool
     - Priority
     - Question
     - Evidence
   * - Google Benchmark
     - P0
     - How much time does a repeatable kernel operation take?
     - JSON with repetition results and work counts
   * - Tracy
     - P0
     - Where did a particular simulation step spend its time?
     - Trace with nested zones and step identifiers
   * - Linux perf
     - P0
     - How much processor work does the workload require?
     - Event counts, measurement coverage and work units

Build and ownership
~~~~~~~~~~~~~~~~~~~

Declare ``AETHERION_BUILD_BENCHMARKS`` and ``AETHERION_ENABLE_TRACY``
in ``cmake/AetherionOptions.cmake``. Both default to OFF and can be
selected independently. Pin Google Benchmark and Tracy as optional
development dependencies. Keep perf external to CMake. Do not require
these tools in installed packages, ordinary FMUs or estimator-only builds.

Place benchmark drivers and fixtures under ``benchmarks/``. Keep the
correctness tests and paper CSV generation independent of timing runs.
Use a separate instrumented build with a consistent Tracy configuration
across translation units that instantiate the same templates. Keep client
ownership explicit at the executable or FMU boundary. Disabled zones must
compile away without evaluating their arguments.

Google Benchmark
~~~~~~~~~~~~~~~~

Start with SE(3) Exp and Log, DAVE-ML evaluation, the product Radau IIA
stage residual and its Jacobian. Measure recording a fresh tape separately
from reusing a valid tape. Separate XML load and model binding from warm
evaluation. Measure adapter overhead separately when evaluating the
indexed model proposed in :ref:`adr-0015`.

Prepare deterministic inputs outside the timed loop. Vary them over a
declared corpus, consume results with ``benchmark::DoNotOptimize`` and
check reference outputs outside timing. Reset mutable state between
repetitions. Specify the time basis, warm-up, minimum run time, repetition
count and operations per iteration. Retain individual results so the
spread remains visible. A percentile of repetition averages cannot
establish a per-step latency percentile.

Tracy
~~~~~

Use a frame or outer zone for each communication step. Nest zones for
plant propagation, aerodynamic evaluation, residual evaluation, Jacobian
construction, factorization, linear solve and output packing where those
operations occur. Attach the step index and record Newton iterations,
residual evaluations, Jacobian evaluations and tape recordings per step.

Start with coarse zones. Add inner zones only for a focused investigation.
Measure capture overhead on the same workload with tracing disabled,
enabled without capture and actively capturing. Use the uninstrumented
build for timing decisions. Keep trace collection opt-in and exclude raw
model data and telemetry from zone labels.

Linux perf
~~~~~~~~~~

Run ``perf stat`` on a release build with Tracy disabled. Start with
cycles, instructions, branches and branch misses. Collect cache events
separately where supported. Record CPU model, core type, affinity,
event definitions, privilege scope and time enabled versus time running.
Split event groups if multiplexing compromises comparisons.

Use a fixed amount of work, including a declared number of completed
steps. Count only the intended interval or explicitly label whole-process
counts including setup. Report instructions and cycles per completed
operation and instructions per cycle. Record context switches and CPU
migrations when investigating outliers. Use ``perf record`` with symbols
for follow-up sampling on a reproducible hotspot.

Report denied access, unavailable events and invalid counts as missing
evidence. Never substitute zero or relax host permissions in CI. Compare
hardware events only on compatible processors and event configurations.

Reference workload and regression policy
----------------------------------------

Use F16Plant case 11 at trim for 200 simulated seconds. Reproduce the
historical 10 ms communication interval in calm air and with low-altitude
Dryden turbulence at W20 = 8 m/s, seed 1. A 4 ms interval at 250 Hz is
a separate workload with its own baseline. Record the actual FMU step
size independently of the sensor sample rate.

#. Capture elapsed time around every ``fmi2DoStep`` call using a monotonic
   clock in an uninstrumented host. Buffer samples and write them after
   the run. Report initialization separately. Retain all 20,000 or 50,000
   step samples, including outliers. Report median, p95, p99, maximum and
   the number above the communication interval. Identify failed steps.
   A plant-only measurement cannot establish the whole loop's deadline.
#. Save the commit, model and input hashes, seeds, solver tolerances,
   build flags, floating-point policy, dependency and tool versions,
   CPU, OS, power settings, affinity and exact invocation with each run.
   Reject comparisons across incompatible configurations.
#. Verify matching trajectories, solver outcomes and required derivatives
   under ADR-0005 and ADR-0006 before crediting a speedup. A solver failure
   invalidates the timing comparison. Investigate changed work counts.
#. On pull requests, build and smoke-test the harness with small fixtures.
   On a controlled runner alternate baseline and candidate runs after
   warm-up. Report paired changes and dispersion. Calibrate per-workload
   thresholds with repeated unchanged builds before making a regression
   blocking. Shared-runner timing remains advisory, except for the coarse limit of :ref:`adr-0025`.

Alternatives and consequences
-----------------------------

Timing Catch2 tests mixes setup, assertions and computation. Tracing every
operation can perturb short kernels. Hardware counters alone cannot locate
a slow simulation step. Three tools add maintenance and artifact storage,
but the same fixtures support all three investigations.

Acceptance evidence required
----------------------------

* Build all four combinations of the two options. Verify the default
  installed consumer and estimator-only build without profiling packages.
* Reproduce a kernel comparison from its saved manifest and JSON. Include
  fresh and retained tapes and check their numerical agreement.
* Capture a trace in which a known branch change triggers retaping.
  Identify the affected step and reconcile its counters with solver
  diagnostics. Publish the measured tracing overhead.
* Collect a valid normalized perf report on a supported Linux host and
  exercise the unavailable-counter path. Demonstrate that a denied
  counter cannot appear as zero in a comparison.
* Replay the reference cases against the same build to quantify noise.
  Inject a delay in a test driver to exercise tail reporting. Reject a
  faster fixture with deliberately incorrect numerical output.

Tool references
---------------

* `Google Benchmark user guide <https://google.github.io/benchmark/user_guide.html>`_
* `Tracy profiler <https://github.com/wolfpld/tracy>`_
* `Linux perf stat manual <https://man7.org/linux/man-pages/man1/perf-stat.1.html>`_

.. _adr-0017-status:

Implementation status
---------------------

2026-12-30 (:doc:`../benchmarks`, :doc:`../howto/measure_performance`):

* Both options, the kernels, the step host, the runner with manifests and
  comparisons, the trace zones and a pull-request job are in place. The job never
  fails on a time.
* The host records the CPU time of each step beside its wall time, which separates
  a slow step from a stalled computer.
* The library has no SE(3) logarithm, so the kernel is that of SE\ :sub:`2`\ (3).
  The adapter overhead of :ref:`adr-0015` cannot be measured before that ADR is
  implemented.

Reference case on Linux, for the first time: GCC 13 Release, two virtual Xeon
processors at 2.8 GHz, one run each.

.. list-table::
   :header-rows: 1
   :widths: 36 13 13 13 13 12

   * - Wall time of a step [ms]
     - Median
     - p95
     - p99
     - Maximum
     - Over interval
   * - ``case11-w20-8-10ms``
     - 1.30
     - 1.84
     - 2.15
     - 7.7
     - 0 of 20 000
   * - ``case11-calm-10ms``
     - 0.76
     - 1.19
     - 1.27
     - 8.1
     - 0 of 20 000
   * - ``case11-w20-8-4ms``
     - 1.22
     - 1.93
     - 2.08
     - 6.6
     - 8 of 50 000

Acceptance evidence:

* *Repeatability.* The same build twice: identical results, median within 0.1 %,
  but p95 and p99 25 to 35 % apart. Two kernel runs differed by up to 60 %. Small
  differences cannot be shown on this machine.
* *Trace.* In 3 000 turbulent steps the trace has 190 tape recordings, 5 997
  Jacobians and 8 903 residuals. The solver's counters give the same numbers, and
  no single step differs. A step with a recording takes 1.72 ms, one without
  1.33 ms (medians, while tracing).
* *Tracing overhead,* median CPU time of a step, three runs each: 1.27 to 1.30 ms
  without zones, 1.32 to 1.35 ms while recording. With zones and no viewer 1.32
  and 1.37 ms, and one run at 1.98 ms that the machine disturbed.
* *Unchanged results.* All FMU outputs are bit-identical with and without zones,
  and to the FMU before this change, calm and in turbulence.
* *Refusals.* The tests cover incompatible runs, failed and missing steps, wrong
  results, other solver settings, unavailable counters and an injected delay.

Not done:

* No valid ``perf`` report: the machine had neither ``perf`` nor the right to
  install it. The parser is tested on recorded formats only.
* No thresholds for small changes: they need a machine of its own. :ref:`adr-0025` holds a coarse one.
