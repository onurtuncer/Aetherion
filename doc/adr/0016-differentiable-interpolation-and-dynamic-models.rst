.. SPDX-License-Identifier: MIT
.. _adr-0016:

ADR-0016: Differentiable interpolation and dynamic DAVE-ML models
=================================================================

:Status: Proposed
:Date: 2026-12-29
:Depends on: :ref:`adr-0011`, :ref:`adr-0012`, :ref:`adr-0014`, :ref:`adr-0015`

Context
-------

A lookup can be continuous at a breakpoint while its derivative jumps.
A discrete schedule can jump in value. A retained CppAD tape may still
represent the previous cell. A controller state advanced during a Newton
trial would make the next residual depend on the number of solver calls.
These are distinct failure modes for a flight model used in optimization.

Decision
--------

Separate table value evaluation, derivative validity and state advancement.
The DAVE-ML component owns pure evaluation. The host integrator owns time,
state, event ordering and accepted transitions. Apply the charts of
:ref:`adr-0011` and the accepted-root rules of :ref:`adr-0012`.

Table semantics
~~~~~~~~~~~~~~~

* Normalize simple ``independentVarPts`` and ``dependentVarPts`` forms
  and referenced grids into the same checked representation where their
  semantics agree. Carry interpolation, extrapolation and explicit limits
  per axis and per use. Preserve source axis order and data strides.
* Qualify multilinear interpolation first. For adjacent breakpoints
  :math:`b_i,b_{i+1}` and effective input :math:`z`, the local weight is
  :math:`w=(z-b_i)/(b_{i+1}-b_i)`. Differentiate through the limits and
  all tensor-product weights. Outside a held edge the input derivative
  is zero. Linear extrapolation retains the edge slope until limited.
* Next qualify ``discrete``, ``floor`` and ``ceiling`` against the pinned
  reference with explicit interval, equality and midpoint fixtures.
  Between knots, floor selects the lower and ceiling the higher knot.
  At a knot both select that knot. Nearest-neighbour ties select the
  higher breakpoint. Inside a constant
  region only the derivative with respect to that axis vanishes.
  Sensitivities to selected ordinates and other axes can remain nonzero.
* Defer quadratic and cubic splines until endpoint conditions and
  independent reference vectors are available. Defer ungridded tables
  until simplex selection, degeneracy and out-of-domain behavior have
  separate tests. Reject unqualified modes during import.

Derivative validity
~~~~~~~~~~~~~~~~~~~

Track the selected cells, active limits and expression branches. At a
switch where a unique derivative cannot be established, return a valid
value if defined and a nonsmooth derivative status. Never substitute a
zero gradient for an unavailable derivative. In the first implementation
breakpoints are fixed. Explicitly reject requests for moving-grid
sensitivities.

On tape reuse, check recorded comparisons and any decisions made outside
the tape. Rebuild a stale trace and verify the primal value before using
its derivative. A smooth evaluation in a new cell can succeed. A step
crossing an unresolved mode event cannot claim a smooth flow derivative.
Defer reset and event-time sensitivities until separately qualified.

State and time
~~~~~~~~~~~~~~

#. Require an explicit binding of each supported state to its initial
   value, units, derivative or update source, and clock. A state flag
   alone supplies insufficient information. Report missing bindings
   before stepping. Keep algebraic models usable without a clock.
#. Append continuous scalar states to the Euclidean part of the product
   manifold. Evaluate their rates and coupled forces at the same trial
   stage and time. Include these states in the residual and its Jacobian.
   Rejected steps leave the committed state unchanged.
#. For sampled dynamics, require an explicit host schedule. Split a step
   at a scheduled tick. Hold discrete state fixed between ticks, compute
   updates from one pre-tick snapshot and commit them simultaneously
   exactly once on acceptance. Expose post-tick outputs. Reject ambiguous
   simultaneous events. Save state, tick index and held inputs for replay.
#. Initially provide derivatives only for smooth continuous steps within
   one mode. Expose sampled updates as explicit boundaries. A whole-step
   derivative through a tick requires a qualified update Jacobian and
   composition rule.

Alternatives and consequences
-----------------------------

Smoothing discrete schedules changes the imported model. Hidden state in
the evaluator breaks rollback and solver reproducibility. Explicit host
bindings require more setup but let native simulation and FMU replay
share the same state history.

Acceptance evidence required
----------------------------

* Check a nonuniform mixed-axis table at knots, adjacent representable
  values, ties, limits and both extrapolation edges. Compare double and
  AD values. Compare smooth derivatives with analytic slopes and centred
  differences confined to one region. Assert statuses at switches.
* Move a retained tape across cells and back. Compare values and valid
  derivatives with fresh recordings. Include a branch change during
  Newton iteration and a rejected trial.
* For :math:`\dot y=(u-y)/\tau` with constant input and positive time
  constant, compare integration with the exact flow and verify that the
  state derivative converges to :math:`e^{-h/\tau}` and the input
  derivative to :math:`1-e^{-h/\tau}` under step refinement.
* For a sampled counter, repeat residual calls, force rejection, then
  restore and replay a checkpoint across a tick. Verify exactly one
  increment and identical outputs. Reject missing clocks and ambiguous
  state bindings.
