.. SPDX-License-Identifier: MIT
.. _adr-0012:

ADR-0012: Implicit differentiation and adjoint solves for RKMK integrators
==========================================================================

:Status: Accepted, implemented except checkpointing and memory figures (see :ref:`adr-0012-status`)
:Date: 2026-12-29
:Depends on: :ref:`adr-0004`, :ref:`adr-0005`, :ref:`adr-0006`, :ref:`adr-0011`

Context
-------

The three-stage Radau IIA product stepper already evaluates a taped
residual and its stage Jacobian. Newton may stop after an update, reuse a
tape or recover from a branch crossing. Its last factorization can thus
describe a different point from the accepted stages. A small primal
residual alone gives no bound on sensitivity error near a singular root.

Decision
--------

Differentiate the stage equations at the accepted root. Start with the
double-precision product stepper in
``Aetherion/ODE/RKMK/Integrators/RadauIIA_RKMK_ProductSE3.h``.
Use the local input perturbation :math:`q=(a,b,c)` from :ref:`adr-0011`.
Let :math:`Z` stack the stage unknowns, :math:`R(Z,q)=0` be the actual
stage equations, and :math:`H(Z,q)` reconstruct the output in the fixed
nominal output chart. Include the input retraction, direct dependence of
the final update on the initial pose, and the differential of Exp.

At :math:`(Z_\ast,0)` set :math:`K=R_Z`. For an input direction
:math:`v` solve

.. math::

   K w = -R_q v,\qquad D F\,v = H_q v + H_Z w.

For an output covector :math:`\lambda` solve

.. math::

   K^\mathsf{T}\mu=H_Z^\mathsf{T}\lambda,\qquad
   D F^\mathsf{T}\lambda =
   H_q^\mathsf{T}\lambda-R_q^\mathsf{T}\mu.

All partials hold the other argument fixed. In particular, omitting
:math:`H_q` loses the direct path from the initial state. The transpose
is the algebraic dual of the discrete step in the agreed charts.

Implementation rules
--------------------

#. Retain the accepted stages and immutable step inputs on request.
   Re-evaluate the true residual at those stages and check it against
   the scaled primal tolerance. Verify the active model branch. Refuse
   ambiguous derivatives as specified in ADR-0011.
#. Reuse the scalar-templated residual and reconstruction. Differentiate
   each requested input as an independent variable or seed it explicitly.
   CppAD dynamic parameters can change tape values but do not supply
   independent derivative columns. Test that changing a control or model
   parameter survives tape reuse.
#. Form and factor the exact accepted-stage Jacobian once per
   linearization. Reuse a Newton factorization only with matching stages,
   inputs, branch, scaling and exact Jacobian. Refresh a lagged or
   approximate matrix. Solve multiple right-hand sides together where
   useful. Never form an explicit inverse.
#. Use a transpose solve that respects pivot permutations and scaling.
   Check finite values, conditioning and scaled linear residuals in the
   original equations for both directions. Expose diagnostics and fail
   closed on rank loss or inadequate accuracy. Qualify thresholds with
   ADR-0005 before enabling a model.
#. For a trajectory, accumulate stage-cost derivatives and parameter
   contributions in reverse time. A checkpoint must reproduce the same
   accepted step, including exogenous samples and branch decisions.
   Initially retain short trajectories. Defer checkpoint scheduling.

Alternatives and consequences
-----------------------------

Recording the Newton loop differentiates the iteration path, including
stopping decisions, and stores intermediates for the reverse pass.
Centred differences are valuable independent checks but require repeated
nonlinear solves. Implicit differentiation instead requires a smooth,
locally unique root with nonsingular :math:`K`. At finite tolerance the
returned derivative approximates that of this root. Report the extra
factorization cost independently of ordinary step timing.

Acceptance evidence required
----------------------------

* For :math:`R(z,q)=Mz-Nq` and :math:`H(z,q)=Cz+Dq` use a nonsymmetric
  pivoting matrix and nonzero direct term. Compare both actions with
  :math:`CM^{-1}N+D` and its transpose. Include a singular fixture.
* On the product stepper compare with independent complete-step
  differences and check :math:`\lambda^\mathsf{T}(D F\,v)=v^\mathsf{T}(D F^\mathsf{T}\lambda)`. Tighten Newton tolerances and
  record derivative error, residuals and conditioning.
* Compare fresh and retained tapes, force a stale Newton factorization,
  and verify rejection of unresolved branch changes and failed solves.
* Compare an adjoint gradient of a short trajectory cost with a directional
  difference including running and terminal costs and a shared parameter.
  Publish factorization counts, memory and time for forward and reverse
  actions alongside the primal baseline.

.. _adr-0012-status:

Implementation status
---------------------

2026-12-30, in ``ODE/RKMK/Core/ImplicitDerivative.h`` and
``LinearizeProductStep.h``:

* The stage equations are recorded once more at the accepted stages with
  :math:`Z` and :math:`q` as independent variables. :math:`K` is evaluated and
  factored there, once per linearization. Nothing of Newton's is reused.
* Both directions use that factorization and check the residual against the
  original equations. A reciprocal condition number below 1e-12, a backward
  error above 1e-12, or a value that is not finite gives
  ``DerivativeSolveFailed``.
* The closed-form system, tolerance refinement (error at most ten times the
  Newton tolerance from 1e-3 to 1e-9), and the gradient of a trajectory cost
  with a shared parameter are in ``test_StepSensitivity.cpp``.

Cost for one F-16 step of 20 ms (GCC 13 Release, shared virtual machine, one
run, so indicative only):

.. list-table::
   :header-rows: 1
   :widths: 60 40

   * - Operation
     - Time
   * - ``step`` alone
     - 11.4 ms
   * - ``linearize``, step included, 23 columns
     - 25.9 ms
   * - ``linearize``, step included, state only
     - 22.9 ms
   * - One ``forward``
     - 8 µs
   * - One ``reverse``
     - 12 µs
   * - All of ``A()``, ``B()``, ``P()``
     - 97 µs

The Newton tolerance was 1e-13, tighter than in flight, so the step is dearer
than in the FMU. Most of the added time does not depend on the number of columns.

Not done: memory figures, checkpoint schedules for long trajectories, and the
single-precision stepper.
