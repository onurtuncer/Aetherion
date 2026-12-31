.. SPDX-License-Identifier: MIT
.. _adr-0015:

ADR-0015: Compiled scalar-generic DAVE-ML evaluation engine
===========================================================

:Status: Accepted, implemented (see :ref:`adr-0015-status`)
:Date: 2026-12-29
:Depends on: :ref:`adr-0001`, :ref:`adr-0004`, :ref:`adr-0014`

Context
-------

``DAVEMLAeroModel`` already parses MathML trees once and shares its
evaluator with propulsion and control adapters. During each evaluation
it still walks XML nodes and resolves names in maps. The lightweight
``DAVEMLReader`` separately reevaluates calculations in a single pass
over an unordered map. For a chain of calculated variables the result
can depend on iteration order.

Decision
--------

Introduce an optional ``Aetherion::DAVEML`` component. Compile each
validated document into an immutable, indexed execution plan. Here
compilation means lowering XML to typed operations and data arrays.
No native code generator or runtime compiler is required.

Component boundary
~~~~~~~~~~~~~~~~~~

Extend ADR-0001 to allow Dynamics to consume DAVEML when enabled.
DAVEML may use Math and the selected XML and scalar backends. It has
no dependency on Dynamics, Estimation, Replay, FMI or a vehicle.
Keep XML types private. Update the include and link checks, installed
exports and consumer tests together. An estimator-only build must
remain independent of the new component.

Execution plan
~~~~~~~~~~~~~~

#. At load time resolve identifiers to dense slots. Preserve the original
   names, native units, source locations, declared roles and defaults in
   a descriptor. Bind required inputs and outputs once per adapter.
   Reject bindings from a different model revision.
#. Construct a deterministic dependency order for calculations and table
   outputs. Use declaration order to break ties. Report cycles under
   :ref:`adr-0014`. A table with different limits on two uses shares
   immutable data and keeps separate per-use policies.
#. Lower MathML into typed operations with explicit control flow for
   ``piecewise``. Validate every branch at import. Execute only the
   selected value expression so an inactive division by zero cannot
   contaminate a valid result. Fold only provably constant expressions.
   A parameter selected for differentiation remains a live input.
#. Evaluate with one scalar-templated kernel for double and the supported
   CppAD scalar. Keep scalar values, temporary storage, branch signatures
   and tape state in a caller-owned workspace. Reset per-call inputs and
   validity flags. Independent workspaces can share a read-only model.
   Never retain a caller's active AD objects in the model.
#. Keep strings and XML outside the indexed evaluation loop. Retain
   ``evaluateRaw`` as a mapping adapter. Keep existing F-16 names, frame
   conventions and unit conversion at the adapter boundary. Separate
   native-unit evaluation from conversion to avoid scaling twice.

Migration
---------

First land strict validation and the embedded runner. Run the indexed
and existing evaluators side by side on supported models. Migrate the
basic reader, then aerodynamic, propulsion and control adapters. Preserve
public entry points during migration. A disagreement requires a reduced
fixture and a decision against the model and reference. Record intentional
corrections separately from parity results.

Alternatives and consequences
-----------------------------

Keeping two interpreters reduces near-term changes but duplicates semantics.
Generating C++ per file adds a toolchain dependency for imported models.
An indexed plan costs load time and workspace memory. Measure those costs
alongside repeated evaluation before claiming a speedup.

Acceptance evidence required
----------------------------

* Shuffle independent declarations and reverse a chain of dependent
  calculations. Verify identical results at load and after input changes.
  Include an inactive invalid expression and a reused table with two
  extrapolation policies.
* Pass the embedded suite, existing trim and FMU regressions, and
  fresh-versus-retained tape tests. Interleave two workspaces with
  different inputs and check for stale values or branch decisions.
* Compare parse time, plan memory, workspace bytes, allocations, warm
  evaluation latency and AD recording cost on the same machine and
  workload. Report the indexed kernel separately from mapping adapters.
* Verify the installed standalone target from an external consumer and
  run dependency checks with Dynamics and DAVEML disabled.

.. _adr-0015-status:

Implementation status
---------------------

2026-12-30, the first slice: ``DAVEMLAeroModel``, and with it the propulsion and
control adapters, evaluates an indexed plan. No public entry point changed.

* Names are slots and MathML elements are nodes of an array. Evaluation reads no
  XML and no string.
* Variables are computed in dependency order, ties in the order of declaration.
  The order used to follow a hash map and could differ between standard
  libraries.
* Only the selected value of a ``piecewise`` is evaluated, and no condition after
  the one that holds.
* Functions that refer to one table share its data and keep their own limits.
* The plan is read-only. Each evaluation has a workspace of its own, so threads
  can share a model.

Checked against the evaluator before it, on seven of the eight models (the
two-stage rocket's inertia file has an input that the comparison did not supply):
14 000 evaluations in ``double`` and 1 400 taped ones at random inputs have the same
bits, the same derivatives and the same tape sizes. The cases listed under
"Acceptance evidence required" for declaration order, inactive expressions, shared
tables and interleaved evaluations are in ``tests/DAVEML/test_DAVEMLPlan.cpp``.

Median of 5 repetitions, GCC 13 Release, two-core virtual machine:

.. list-table::
   :header-rows: 1
   :widths: 52 24 24

   * - Kernel
     - Before
     - After
   * - ``DAVEML/evaluate``, one evaluation of ``F16_aero.dml``
     - 23.0 µs
     - 1.9 µs
   * - ``DAVEML/load``, reading, checking and lowering it
     - 2.01 ms
     - 2.00 ms
   * - ``stage_residual/double``, one evaluation
     - 98.7 µs
     - 18.6 µs
   * - ``stage_residual/fresh_tape``, recording and one evaluation
     - 271 µs
     - 192 µs
   * - ``step/keep_tape/1``, one 10 ms step
     - 0.73 ms
     - 0.68 ms

The second slice, the same day:

* ``bind()`` resolves an adapter's ports to slots, and
  ``DAVEMLAeroModel::evaluateBound`` exchanges values by position. The aerodynamic,
  propulsion and control adapters and the two-stage rocket's aerodynamics,
  propulsion and inertia use it. A binding made with another model is refused, also
  if that model comes from the same file.
* ``DAVEMLReader`` evaluates a plan, each calculation once and after what it depends
  on. It used to repeat passes until nothing changed. It now takes every operator
  the aerodynamic model takes.

At 20 000 random points the reader (``F16_inertia.dml``), the propulsion model and
both control models have the same bits as before the first slice, and the program
that evaluates them takes 0.15 s instead of 1.9 s. ``F16Plant`` in turbulence and
``TwoStageRocket`` have the same bits over 1500 steps.

2026-12-31, the third slice, which completes the decision:

* ``Aetherion::DAVEML`` is a component of its own, with Math as its only dependency
  and pugixml private to it. It holds a generic ``DAVEMLModel``, the reader, the
  strict import and the check runner. ``DAVEMLAeroModel`` became a small class on top of
  ``DAVEMLModel``. It stays in Dynamics with the propulsion and control models and
  ``LoadInertiaFromDAVEML``, because those know the F-16 or a type of Dynamics.
  Every public entry point has the header and the name it had.
* ``AETHERION_BUILD_DAVEML`` follows ``AETHERION_BUILD_DYNAMICS``. Dynamics without
  DAVEML is an error at configure time: the F-16 and the two-stage rocket are DAVE-ML
  files. An estimator-only build has no DAVEML unless it is asked for.
* ``variables()`` is the descriptor: identifier, name, units, role, default, limits
  and line in the file.
* ``DAVEMLWorkspace`` keeps the working memory with the caller. Each evaluation resets
  it. Branch signatures are left to the CppAD tape, which records every comparison and
  counts those that change; a second record in the workspace would have to agree with it.
* Expressions of numbers are computed at load, and so are those of variables that the
  file fixes, except a division by zero, which an evaluation may never select. An
  input with a default stays live. A value supplied for a variable that
  the file defines was never used, so folding takes no derivative away. A required port
  for such a variable is now refused when it is bound.

The comparisons of the first two slices were repeated after this one, with the same
result: the same bits, derivatives and tape sizes.

``F16_aero.dml``, the evaluator before this ADR (commit ``6a1ede8``) and after the
third slice, same program, one core, GCC 13 ``-O3``, median of 51. The machine was
faster than for the table above:

.. list-table::
   :header-rows: 1
   :widths: 46 27 27

   * - Cost
     - Before
     - After
   * - Loading: time, allocations
     - 1.17 ms, 2403
     - 1.35 ms, 2910
   * - Memory held by a loaded model
     - 35.6 kB
     - 36.0 kB
   * - ``evaluate()``: time, allocations
     - 12.5 µs, 230
     - 0.97 µs, 4
   * - ``evaluateRaw()``: time, allocations
     - 12.3 µs, 232
     - 2.7 µs, 57
   * - Recording on a tape: time, allocations
     - 20.5 µs, 258
     - 7.8 µs, 32

The indexed evaluator alone (``DAVEML/bound``: ports bound, workspace kept) takes
0.96 µs, allocates nothing and needs 578 bytes of working memory. The plan is 22 kB of
the 36 kB. Loading is 15 % slower, about 0.2 ms once for each file.

Evidence for the component: the job *Estimator-only build* builds it without Dynamics,
runs its tests, installs and relocates it and runs a consumer that asks for ``DAVEML``
alone. The include checks have one new negative case and the link checks three. Both options off is
the estimator-only configuration of the same job.
