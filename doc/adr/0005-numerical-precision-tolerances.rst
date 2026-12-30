.. SPDX-License-Identifier: MIT
.. _adr-0005:

ADR-0005: Numerical precision and tolerance policy
==================================================

:Status: Accepted, partly implemented (see :doc:`evidence`)
:Date: 2026-12-08
:Depends on: :ref:`adr-0002`, :ref:`adr-0003`, :ref:`adr-0004`

Context
-------

Aetherion mixes quantities with very different units and scales,
from angular errors to Earth-centred positions. The estimator's
right-invariant covariance can be poorly conditioned because its
coordinates couple attitude, velocity and position. Existing evidence
includes a rank-deficient discrete process covariance, equilibration
and pivoted Cholesky fixes, and comparisons against higher precision.
A single global epsilon or blanket move to float32 cannot resolve
these problems.

Decision
--------

Double precision is the default host/reference scalar, not a guarantee
of correctness. Float32 is a separately qualified capability with
documented operating domain, representations and error budgets.
Use higher precision as an independent adjudicator for ill-conditioned
numerical questions where feasible; do not assume long double has
more precision than double on every supported platform.

Every tolerance has a named purpose, units (or nondimensional scale),
justification, and an owner. Keep separate:

* physical input validity and model domain limits;
* floating-point comparisons and small-argument series switching;
* rank and conditioning decisions;
* iterative solver residual and step termination;
* local integration error control and event localization;
* statistical consistency limits;
* regression/equivalence and physical benchmark acceptance.

For approximate scalar equality use a stated mixed bound, such as

.. math::

   |a-b|\leq a_{\rm tol}+r_{\rm tol}\max(|a|,|b|),

with meaningful units and reference scales. For mixed-unit vectors and
matrices use per-component scaling or nondimensionalized norms. A
solver tolerance does not imply a physical accuracy bound; a small
residual does not establish a small forward error for an ill-conditioned
problem. Report condition estimates or comparable diagnostics where
they matter. Do not use raw mixed-unit Euclidean norms as acceptance
criteria without a declared scaling.

Derive numerical thresholds from scalar precision, problem scale and
truncation error; separate deliberate physical tolerances from roundoff.
Use stable small-angle and near-singularity formulations. Do not narrow
an intermediate to float simply because the output is float. Prefer
local coordinates and suitable scaling when subtraction of large
absolute coordinates would destroy resolution.

Covariance matrices must be finite, symmetric and positive semidefinite
within a justified scale-sensitive numerical tolerance. Distinguish
positive semidefinite from positive definite. Do not manufacture
positive definiteness by unreported jitter or arbitrary eigenvalue
clipping; a repair must be explicitly diagnosed, bounded and tested.
Use stable factorization/solves instead of explicit inverse where
appropriate. Rank-revealing methods and equilibration must preserve
the intended coordinate and physical covariance contract. Retain the
existing square-root default and Joseph comparison path pending
separate estimator decisions; do not infer physical consistency from
agreement of two covariance algorithms alone.

State and test assumptions about floating-point contraction, fast-math,
NaN/Inf handling, denormals and rounding where relevant. Strict/reference
builds must not enable options that invalidate numerical contracts.
Optimized variants require measured equivalence; do not promise
cross-compiler bit identity unless demonstrated and explicitly required.

Alternatives and consequences
-----------------------------

A universal epsilon is simple but dimensionally and numerically wrong.
Requiring arbitrary precision everywhere is expensive and unnecessary.
The chosen scale- and purpose-aware policy requires explicit evidence
for thresholds and supported precision, but avoids conflating numerical
errors with physical model uncertainty.

Acceptance and enforcement
--------------------------

* Inventory numeric thresholds in shared kernels and public solvers;
  classify them by purpose, units, scaling and justification.
* Test comparisons near zero, across scale changes and at branch
  boundaries; check finite behavior and accuracy for each supported scalar.
* Verify rank-deficient and ill-conditioned matrix cases against an
  independent reference; check factor reconstruction, symmetry,
  definiteness and coordinate-aware error metrics.
* Compare qualified float32 paths to reference double and, when needed,
  higher precision over their claimed duration and operating domain.
* Record compiler, architecture, flags and math dependencies alongside
  evidence. Maintain GCC/Linux and MSVC/Windows regression coverage.
* A tolerance relaxation requires an explicit cause, before/after
  evidence and review; it must not hide a failed test or model defect.

Evidence: covariance studies in :doc:`../sensor_fusion` and existing
tests/Estimation/test_CovarianceForm.cpp provide a starting point.
The threshold inventory of the shared kernels and public solvers, with
its findings, is :doc:`0005-inventory`. Complete scalar qualification and
policy checks are pending. This ADR does not resolve issue
`#139 <https://github.com/onurtuncer/Aetherion/issues/139>`_.
