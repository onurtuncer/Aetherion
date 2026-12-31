.. SPDX-License-Identifier: MIT
.. _adr-0015:

ADR-0015: Compiled scalar-generic DAVE-ML evaluation engine
===========================================================

:Status: Accepted, partly implemented (see :ref:`adr-0015-status`)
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
tables and interleaved evaluations are in ``tests/Serialization/test_DAVEMLPlan.cpp``.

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

Not done: the separate ``Aetherion::DAVEML`` component with its checks and install
test, a workspace that the caller keeps between evaluations, folding of constant
expressions, and measurements of memory and allocations.
