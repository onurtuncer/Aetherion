.. ------------------------------------------------------------------------------
.. Project: Aetherion
.. Copyright (c) 2026, Onur Tuncer, PhD, Istanbul Technical University
..
.. SPDX-License-Identifier: MIT
.. License-Filename: LICENSE
.. ------------------------------------------------------------------------------
.. _benchmarks:

Benchmark reference
===================

The programs and scripts under ``benchmarks/``. For their use see
:doc:`howto/measure_performance`; :ref:`adr-0017` has the reasons.

Build options
-------------

.. list-table::
   :header-rows: 1
   :widths: 38 62

   * - Option (default ``OFF``)
     - Effect
   * - ``AETHERION_BUILD_BENCHMARKS``
     - Builds ``aetherion_kernels`` and ``aetherion_step_host``. Downloads Google
       Benchmark 1.9.5.
   * - ``AETHERION_ENABLE_TRACY``
     - Compiles trace zones into the library and the FMUs. Downloads Tracy 0.11.1.
       Refused together with ``AETHERION_INSTALL``.

``bench.py``
------------

.. list-table::
   :header-rows: 1
   :widths: 24 76

   * - Command
     - Does
   * - ``kernels``
     - Runs the kernels: 0.2 s warm-up, 10 repetitions of at least 0.2 s in random
       order. ``--filter`` selects, ``--quick`` runs each once as a smoke test.
   * - ``steps``
     - Times every ``fmi2DoStep`` of a plant FMU. ``--workload``, ``--steps``,
       ``--pause``. ``--min-real-time-factor`` sets how many times faster than real time
       the median step must be.
   * - ``perf``
     - The same steps under ``perf stat``: user-mode cycles, instructions, branches
       and branch misses of the step loop alone.
   * - ``compare A B``
     - Baseline A and candidate B. ``--tolerance`` allows results to differ.
   * - ``ab``
     - Runs two builds in turn, after one discarded run of each. ``--rounds``
       (default 5).

Exit status: 0; 1 if a step failed or the median step is slower than ``--min-real-time-factor``; 2 if a run or a comparison was refused.

Workloads
---------

F16Plant's default start, NASA case 11: trimmed level flight at 10 013 ft and
565.7 ft/s, controls held at trim, 200 s.

.. list-table::
   :header-rows: 1
   :widths: 34 22 44

   * - Name
     - Step
     - Air
   * - ``case11-calm-10ms``
     - 20 000 × 10 ms
     - Calm
   * - ``case11-w20-8-10ms`` (default)
     - 20 000 × 10 ms
     - Dryden, W20 = 8 m/s, seed 1
   * - ``case11-calm-4ms``
     - 50 000 × 4 ms
     - Calm
   * - ``case11-w20-8-4ms``
     - 50 000 × 4 ms
     - Dryden, W20 = 8 m/s, seed 1
   * - ``rocket-10ms``
     - 20 000 × 10 ms
     - ``TwoStageRocket`` with its defaults, from the launch pad; calm

Kernels
-------

Times are CPU time per item. Each kernel checks its results outside the timing
and reports an error instead of a time if they are wrong.

.. list-table::
   :header-rows: 1
   :widths: 40 60

   * - Kernel
     - One item
   * - ``SE3/Exp``, ``SE23/Log``
     - One exponential on SE(3); one logarithm on SE\ :sub:`2`\ (3). There is no
       SE(3) logarithm in the library.
   * - ``DAVEML/load``
     - Reading, checking and binding ``F16_aero.dml``. ``plan_bytes`` is the memory
       of the lowered file.
   * - ``DAVEML/bound``
     - One evaluation by position with kept working memory: the engine alone.
       ``allocations`` counts calls of ``new`` per item; ``workspace_bytes`` is the
       working memory.
   * - ``DAVEML/evaluate``
     - One evaluation through ``DAVEMLAeroModel::evaluate``.
   * - ``DAVEML/by_name``
     - One evaluation through ``evaluateRaw``, a map in and a map out.
   * - ``DAVEML/record``
     - Recording one evaluation on a CppAD tape of its own. ``tape_variables`` is the
       size of the tape.
   * - ``stage_residual/double``
     - The stage equations of one step, without a tape.
   * - ``stage_residual/fresh_tape``
     - Recording their tape, and one evaluation.
   * - ``stage_residual/retained_tape``
     - New parameters and one evaluation on an existing tape.
   * - ``stage_jacobian/single_sweep/1``, ``/0``
     - The 39 × 39 Newton matrix, in one sweep or one per column.
   * - ``step/keep_tape/1``, ``/0``
     - One whole 10 ms step, with and without the tape of the step before.
   * - ``step/linearize/0``, ``/1``
     - One 10 ms step with its derivative (:ref:`step_sensitivity`): for the 13
       components of the state, and for the 4 controls and 6 gust components too.

Files of a run
--------------

.. list-table::
   :header-rows: 1
   :widths: 30 70

   * - File
     - Content
   * - ``manifest.json``
     - Commit, compiler, flags, processor, affinity, system, invocation, and for an
       FMU its SHA-256 and every parameter value.
   * - ``run.steps.csv``
     - Step, wall time and CPU time of the stepping thread [ns], FMI status. All
       steps.
   * - ``run.outputs.f64``
     - Every Real output after every step, as doubles, row by row in the order of
       ``fmu.outputs`` in the manifest.
   * - ``run.run.json``
     - Initialisation time, context switches and processor migrations.
   * - ``result.json``
     - The statistics. A percentile is a measured step, not an interpolation.
   * - ``kernels.json``
     - Google Benchmark's output, every repetition.
   * - ``perf.csv``
     - The output of ``perf stat``.

What ``compare`` refuses
------------------------

* Runs that differ in kind, workload, processor, affinity, frequency governor,
  system, compiler, flags or build type.
* Runs with trace zones compiled in.
* A run with a failed step, or one that ended early.
* Different FMU parameters, solver tolerances included.
* Different results.

Trace zones
-----------

``Aetherion/Math/Trace.h``. Without ``AETHERION_ENABLE_TRACY`` the macros are empty
and do not evaluate their arguments.

.. list-table::
   :header-rows: 1
   :widths: 34 66

   * - Zone
     - Covers
   * - ``communication step``
     - ``do_step`` of F16Plant; its value is the index of the step. Also the frame.
   * - ``turbulence``
     - The Dryden filters.
   * - ``Radau IIA step``
     - One integrator step, with the next seven inside.
   * - ``initial guess``
     - The field at the start of the step.
   * - ``residual``
     - One sweep of the tape, and a new recording if a branch changed.
   * - ``tape recording``
     - Recording the stage equations.
   * - ``Jacobian``, ``factorization``, ``linear solve``
     - The Newton matrix and its solution.
   * - ``residual check``
     - The accepted stages in the equations themselves.
   * - ``DAVE-ML evaluation``
     - One evaluation of a model, in double or while recording.
   * - ``output packing``
     - Outputs of the FMU.

Plots, one sample per integrator step: Newton iterations, residual evaluations,
Jacobian evaluations and tape recordings, as the solver counts them.

Each program and each FMU carries its own Tracy client. It listens on this computer
only, collects nothing until a viewer connects, and must stay loaded:
``aetherion_step_host`` never unloads an FMU.
