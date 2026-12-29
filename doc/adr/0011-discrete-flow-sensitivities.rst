.. SPDX-License-Identifier: MIT
.. _adr-0011:

ADR-0011: Discrete flow sensitivities on product Lie groups
===========================================================

:Status: Proposed
:Date: 2026-12-29
:Depends on: :ref:`adr-0001`, :ref:`adr-0002`, :ref:`adr-0003`, :ref:`adr-0004`, :ref:`adr-0005`, :ref:`adr-0006`

Context
-------

A flight engineer who perturbs elevator deflection at trim needs the change
in the aircraft state after one communication interval. A Jacobian of the
instantaneous force model omits the evolution within that interval. A
Jacobian of the stage residual still has the internal stages as unknowns.
Multiple shooting, parameter identification and covariance propagation
all need the derivative of the same discrete step used to fly the model.

Decision
--------

Define a common C++ contract for the local derivative of a successful step.
The first supported state is :math:`X=(g,y)\in SE(3)\times\mathbb R^n`.
Additional group factors must declare their own charts and ordering.
No semidirect product or estimator error convention is implicit.

Fix start time, positive step length, integrator, discrete mode and
exogenous samples. Hold the control :math:`u` constant during the step.
Let :math:`p` contain the selected continuous model parameters. For
:math:`X_+=\Phi_h(X,u,p)` use right multiplication at each base point,

.. math::

   X\oplus(\xi,\eta)=(g\operatorname{Exp}(\xi),y+\eta),\qquad
   X'\ominus X=(\operatorname{Log}(g^{-1}g'),y'-y).

Use body coordinates in angular, linear order followed by the additive
state in model order. The local logarithm is taken near the identity.
A stored quaternion contributes three rotational perturbations.

.. math::

   F(a,b,c) &= \Phi_h(X\oplus a,u+b,p+c)\ominus X_+,\\
   [A\ B\ P] &= D F(0,0,0).

The nominal output in the subtraction stays fixed during differentiation.
With :math:`d=6+n`, the blocks have :math:`d` rows and respectively
:math:`d`, :math:`\dim u` and :math:`\dim p` columns. The model declares
names, order, frames and SI units for all coordinates. A parameter held
constant across steps can still have a nonzero sensitivity.

Interface and validity
----------------------

* Add opt-in linearization to the dynamics layer. Ordinary stepping keeps
  its existing result and pays no derivative storage or solve cost.
  Estimation remains independent of Dynamics.
* Return the nominal step, a separate derivative status, layout metadata
  and requested blocks or linear actions. A forward action maps seeds to
  :math:`Aa+Bb+Pc`. A reverse action returns the three transposed products
  for one output covector. The transpose uses the declared coordinate
  pairing. Objective weights and unit scaling belong to the caller.
* Keep the linearization tied to its nominal step. Reject stale handles
  after changes to its model, inputs or workspace. Include all evolving
  memory in the state or explicitly identify it as frozen input.
* Require a converged primal solve and a locally smooth, reproducible
  branch. Report nonconvergence, invalid chart, unsupported event,
  nonsmooth point or failed derivative solve separately. Return no
  derivative on failure. A valid primal result remains usable.
* Reject steps containing resets or moving events in the first version.
  A successful tape refresh alone cannot establish differentiability.
  Event-time derivatives and saltation require a separate decision.

Alternatives and consequences
-----------------------------

Differentiating stored pose components would expose redundant coordinates.
Discretizing a continuous linearization separately can yield a different
map. The chosen contract lets integrators share tests and consumers, at
the cost of explicit chart conversions at every external boundary.
For implicit RKMK the implementation is specified in :ref:`adr-0012`.

Acceptance evidence required
----------------------------

#. For prescribed constant body twist with increment :math:`G`, verify
   the pose block against :math:`\operatorname{Ad}_{G^{-1}}` for
   :math:`g_+=gG`. Include translation and a noncommuting rotation.
#. Check each block with independent, centred perturbations of complete
   steps over a range of scaled step sizes. Use the nominal output chart
   on both sides. Include an F-16 trim perturbation away from table knots.
#. For two steps with shared parameters verify :math:`A_2 A_1` and
   :math:`A_2 P_1+P_2` against a fresh two-step difference. Check the
   forward/reverse pairing and exercise every failure status.
#. Record scales, solver tolerances and error plateaus under ADR-0005.
   Demonstrate that disabling sensitivities preserves existing trajectories.
