.. SPDX-License-Identifier: MIT
.. _adr-0015:

ADR-0015: Compiled scalar-generic DAVE-ML evaluation engine
===========================================================

:Status: Proposed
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
