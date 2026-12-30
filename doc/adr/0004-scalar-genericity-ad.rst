.. SPDX-License-Identifier: MIT
.. _adr-0004:

ADR-0004: Scalar genericity and automatic differentiation
=========================================================

:Status: Accepted, partly implemented (see :doc:`evidence`)
:Date: 2026-12-08
:Depends on: :ref:`adr-0001`, :ref:`adr-0003`

Context
-------

The same mathematical kernels serve ordinary simulation, CppAD Jacobians
and optional CppADCodeGen host tools. Existing scalar helpers in
ODE/RKMK/Core/Scalar.h already recognize CppAD::AD<Base>, including
AD<CG<double>>, and implement conditional expressions and safe series.

Decision
--------

* One scalar-templated implementation is authoritative for each
  differentiable map. Make supported scalar types and differentiability
  domains explicit. Double is the host reference; float is supported
  only where qualified. CppAD::AD<double> is required for designated
  differentiable kernels; AD<CG<double>> is required for designated
  code-generated maps, not every library operation.
* Use common scalar traits and math wrappers/ADL where appropriate.
  Preserve scalar type throughout the computational path; do not cast
  an active variable to double or extract its value to implement a
  differentiable calculation. Structural choices independent of
  active variables may use ordinary branches or compile-time policies.
* A branch on an active variable must use a tape-safe conditional
  expression when one tape is expected to cover both branches.
  Both evaluated expressions must remain numerically safe, including
  inactive denominators and square roots. A conditional expression
  does not make a discontinuous or nonsmooth function differentiable.
  State the derivative convention or domain exclusion at kinks.
* Do not assume a solver, lookup table, clamp, event or convergence
  branch is differentiable merely because it compiles with an AD scalar.
  Distinguish differentiation of the discrete algorithm from implicit
  differentiation of its converged equations. Document assumptions,
  residual and derivative error limits, and branch semantics.
* Tape ownership, independent variables, dynamic parameters, shape and
  structural configuration must be explicit. Reuse tapes only when their
  operation graph is valid; invalidate on structural change, and update
  dynamic parameters per evaluation. Document thread safety and use
  isolated tape/workspace ownership unless safe sharing is demonstrated.
* Keep CppADCodeGen optional and host-only. Generated artifacts are
  derived from the canonical maps, not handwritten replacements.
  Maintain ADR-0001 ownership and versioned configuration contracts.
* Analytic derivatives are acceptable when independently verified
  against the exact map and AD or finite differences. Choose Jacobian
  mode and sparsity based on measured problem size and cost. Do not
  create separate physical models just to accelerate differentiation.

Alternatives and consequences
-----------------------------

Double-only code plus handwritten derivatives duplicates model logic.
Unrestricted genericity promises unsupported behavior and can obscure
failure modes. The selected capability-based contract preserves a shared
implementation with explicit scalar support, but requires instantiation,
branch and derivative tests.

Acceptance and enforcement
--------------------------

* Maintain a scalar capability matrix for public kernels. Compile and
  execute declared scalar instantiations under supported toolchains.
* For differentiable maps, compare values and Jacobians against a
  reference or independent finite differences at representative scaled
  points; vary the difference step to distinguish truncation and roundoff.
* Record once and evaluate across branch thresholds and dynamic
  parameter changes without retaping when promised; compare fresh
  tapes, reused tapes and ordinary evaluation. Check finite inactive
  branches and explicit nonsmooth exclusions.
* Verify tape invalidation on structural changes, repeated calls and
  independent concurrent workspaces where supported.
* Test generated C against the same ordinary and AD maps and golden
  data; preserve provenance and check its configuration identity.
* Code review rejects active-value extraction, unqualified double
  constants that narrow computations, and undocumented non-smooth
  derivative behavior in designated differentiable paths.

Evidence: existing scalar wrappers, dual-scalar tests and
:doc:`../codegen` are the baseline. The capability matrix, systematic
branch coverage and tape-lifecycle inventory remain to be completed.
