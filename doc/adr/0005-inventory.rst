.. SPDX-License-Identifier: MIT
.. License-Filename: LICENSE
.. _adr-0005-inventory:

ADR-0005 inventory: numerical thresholds in shared kernels and public solvers
==============================================================================

Inventory required by :ref:`adr-0005` ("Inventory numeric thresholds in shared
kernels and public solvers; classify them by purpose, units, scaling and
justification"). It records what the code does on main at ``6f38568``
(2026-12-22); it is not a claim of compliance. No code was changed to write it.
Findings are listed separately so that follow-up work can be sized; none of
them is fixed here.

Scope and method
----------------

Scanned: ``Aetherion/Math``, ``Aetherion/Spatial``, ``Aetherion/ODE``,
``Aetherion/Estimation`` (including ``Replay``), ``Aetherion/Environment``,
``Aetherion/Coordinate``, ``Aetherion/Aerodynamics``, ``src/Coordinate`` and
the public trim solver ``Aetherion/FlightDynamics/Trim``. Method: a search for
small literals (``1e-N``), ``epsilon()``, and names containing ``tol``,
``eps`` or ``max_iter``, followed by reading each hit in context. Not in scope:
example applications, simulation snapshots, FMU adapters, test acceptance
limits (one is cited below as a model of good practice), physical constants
(``WGS84.h``) and filter tuning values (process-noise densities in
``Replay.h``), which are model parameters, not tolerances.

The *owner* column names the component that owns the threshold under
:ref:`adr-0001`; the ADR asks for an owner, and no person is assigned in the
code.

Purpose classes
---------------

ADR-0005 requires these purposes to be kept separate. The tables use the
letters below.

* **P**: physical input validity and model domain limits
* **F**: floating-point comparison and small-argument series switching
* **C**: rank and conditioning decisions
* **S**: iterative solver residual and step termination
* **I**: local integration error control and event localisation
* **T**: statistical consistency limits
* **A**: regression, equivalence and benchmark acceptance

No threshold of class **I** or **T** exists in the scanned code: the RKMK
integrators use a fixed step, with no error control or event localisation, and
the NEES/NIS limits live in tests only.

Math (Lie groups and the scalar layer)
--------------------------------------

.. list-table::
   :header-rows: 1
   :widths: 22 14 6 18 40

   * - Threshold and location
     - Value
     - Class
     - Units and scaling
     - Justification and test
   * - ``so3_ABC`` series switch, ``Math/Scalar.h``
     - ``theta2 < 1e-8`` (``theta < 1e-4``)
     - F
     - rad², nondimensional angle
     - Below it ``(1 - cos)/theta^2`` cancels; the 8th-order series error is
       below 1e-16 there. AD-safe by ``CondExp`` with safe surrogates in the
       dead branch. Pinned on both sides by ``tests/ODE/test_Scalar.cpp`` and
       ``tests/Math/test_LieJacobians.cpp``.
   * - ``so3_Qcoeffs`` series switch, ``Math/Scalar.h``
     - ``theta2 < 1e-2`` (``theta < 0.1``)
     - F
     - rad²
     - ``q3`` loses every digit near 1e-4 in closed form; six series terms
       truncate below 1e-16 at 0.1 (comment in the source). Both sides pinned
       by ``test_LieJacobians`` (the SE(3) ``dexp_inv`` residual below 1e-10 to
       3.1 rad, :doc:`0003-inventory` finding 1).
   * - ``SO3::LeftJacobianInverse`` series switch, ``Math/Lie/SO3.h``
     - ``theta2 < 1e-8``
     - F
     - rad²
     - Same switch point as ``so3_ABC``, stated in the source. Pinned by
       ``test_LieJacobians`` on both sides.
   * - ``SO3::Log_R`` cosine clamp
     - ``|c| <= 1 - 1e-12``
     - F
     - nondimensional cosine
     - Keeps the ``acos`` derivative finite at ``c = ±1`` for the AD tape; the
       clamp bottoms ``theta`` out at about 1.4e-6, inside the series branch,
       so it never changes a returned value (source comment). Pinned by
       ``tests/ODE/test_SO3.cpp`` (AD tape of ``Log(Exp(w))``).
   * - ``SO3::Log_R`` small-angle and near-pi switches
     - ``sin^2 theta < 1e-8``
     - F
     - nondimensional
     - Series ``1 + sin^2/6`` near 0; axis from the symmetric part of ``R``
       within 1e-4 rad of pi. Written in ``sin^2 theta``, not through
       ``acos``, as the coding standard requires for ``CondExp``. Pinned by
       ``test_SO3`` ("rotations near a half turn are not collapsed",
       "accurate ... just short of a half turn") and ``test_LieJacobians``
       (group equivalence up to pi).
   * - ``sqrt(s2 + 1e-300)`` guards, ``Math/Lie/SO3.h``
     - ``1e-300``
     - F
     - nondimensional
     - Keeps ``d/dx sqrt`` finite at an exact zero on the dead branch of a
       ``CondExp``; 1e-300 is below double resolution for any live value, so
       it alters no result. **Not valid for float**: 1e-300 underflows to 0 in
       ``float``, so the guard vanishes there (finding 5).
   * - ``SO3::DefaultRotationTolerance``
     - ``max(1e-6, 1000 eps(S))``
     - P
     - nondimensional (``max|R^T R - I|``, ``|det R - 1|``)
     - Validity test for ``IsRotation`` / ``Log_R_checked``; scales with the
       scalar because a fixed 1e-6 rejected the float32 filter's roundoff
       drift (:doc:`0003-inventory` finding 2). Pinned by
       ``test_LieJacobians`` ("IsRotation and Log_R_checked report invalid
       input", "the default validity tolerance follows the scalar").

ODE (Newton solver and Radau IIA integrators)
---------------------------------------------

.. list-table::
   :header-rows: 1
   :widths: 22 14 6 18 40

   * - Threshold and location
     - Value
     - Class
     - Units and scaling
     - Justification and test
   * - ``NewtonOptions::abs_tol``, ``ODE/RKMK/Core/NewtonOptions.h``
     - ``1e-12``
     - S
     - **undeclared**: Euclidean norm of the stacked stage residual
     - Accept if ``|r| <= abs_tol + rel_tol |r0|``. No justification in the
       source. The residual stacks ``xi_i - h rhs`` (algebra coordinates) and,
       on the product manifold, ``u_i - h f_i`` (the Euclidean state), so the
       norm mixes units (finding 1). Behaviour pinned by
       ``tests/ODE/test_Newton.cpp``; the value itself is not.
   * - ``NewtonOptions::rel_tol``
     - ``1e-10``
     - S
     - fraction of ``|r0|``
     - As above. Relative, so scale-free in the initial residual.
   * - ``NewtonOptions::step_tol``
     - ``1e-12``
     - S
     - ``|dx| <= step_tol (1 + |x|)``, mixed units as above
     - Stagnation stop, taken only if ``|r| <= 10 x`` the residual threshold.
       The factor 10 is not justified in the source (finding 2).
   * - ``NewtonOptions::max_iters``
     - ``20``
     - S
     - count
     - Iteration cap; failure is reported (``converged = false``) or thrown
       (``throw_on_fail``). Pinned by ``test_Newton`` ("reaches max_iters
       without throwing", "throws on max_iters", "a root reached on the last
       permitted iteration is reported as converged").
   * - Line search: ``damping_min``, ``damping_shrink``,
       ``max_line_search_iters``, ``sufficient_decrease``
     - ``1e-4``, ``0.5``, ``10``, ``0.9``
     - S
     - nondimensional step length; ratio of residual norms
     - Backtracking on ``|r_new| <= 0.9 |r_old|``, a simple-decrease test rather
       than an Armijo condition on the predicted decrease; no justification in
       the source. Pinned by ``test_Newton`` ("line-search fails when residual
       cannot decrease", "exhausted line search still takes the last damped
       step").
   * - Radau step acceptance, ``RadauIIA_RKMK_SE3.h:154``,
       ``RadauIIA_RKMK_ProductSE3.h``
     - ``|r(x)| <= 10 (abs_tol + rel_tol |r0|)``
     - S
     - as the Newton residual
     - The converged stage vector is re-checked on the un-taped residual. The
       factor 10 is not justified in the source (finding 2).

Estimation
----------

.. list-table::
   :header-rows: 1
   :widths: 22 14 6 18 40

   * - Threshold and location
     - Value
     - Class
     - Units and scaling
     - Justification and test
   * - Pivoted-Cholesky rank cutoff, ``Estimation/EKF.h:114``
     - ``n eps(S) max diag(A)``
     - C
     - nondimensional, after equilibration ``A = D^-1/2 M D^-1/2``
     - The LAPACK ``pstrf`` rule: stop when the largest remaining pivot is
       rounding. Equilibration first, because ``Qd`` and ``P0`` span many
       orders of magnitude. Replaced ``Eigen::LDLT``, which took a 3e-16 pivot
       and drifted ``P`` by 2.6e-3 at 60 s against a ``__float128``
       recursion (:doc:`../sensor_fusion`). Pinned by
       ``tests/Estimation/test_CovarianceForm.cpp`` (square-root versus Joseph
       for both conventions, and float32 against double).
   * - Measurement-covariance symmetry test, ``Estimation/EKF.h:301``
     - ``max|R - R^T| <= 1e-9 max(1, max|R|)``
     - P
     - mixed absolute/relative in the units of ``R``
     - Refuses an ``R`` that is not symmetric; positive semidefiniteness is
       then checked by ``LDLT``. The ``max(1, ...)`` floor makes the bound
       absolute (1e-9 in the units of ``R``) when every entry of ``R`` is below
       1, which is too loose for a small-variance sensor (finding 3). Pinned
       by ``tests/Estimation/test_ReplayInputValidation.cpp`` ("an update whose
       R is not a covariance is refused"), which tests a negative ``R`` and
       not the symmetry limit itself.
   * - Output decimation, ``Estimation/Replay/Replay.h:923``
     - ``t - t_last >= dt_out - 1e-9``
     - F
     - seconds, absolute
     - Slack for accumulated floating-point time so that an output due at
       ``k dt_out`` is not skipped. Absolute in seconds; adequate for log
       durations up to about 1e6 s at double resolution. Not pinned by a
       dedicated test.

Environment, Coordinate and Aerodynamics
----------------------------------------

.. list-table::
   :header-rows: 1
   :widths: 22 14 6 18 40

   * - Threshold and location
     - Value
     - Class
     - Units and scaling
     - Justification and test
   * - Bowring iteration count, ``src/Coordinate/ECEFtoGeodetic.cpp``
     - fixed ``5`` iterations, no tolerance
     - S
     - count
     - Source says five suffice for double precision; the header
       (``InertialToLocal.h:44``) says "converges in <= 3 iterations". No
       convergence test, no residual reported. Round trip pinned to 1e-4 m in
       height by ``tests/Coordinate/test_FrameConventions.cpp`` for heights
       -100 m to 1000 km. See finding 4 for the pole.
   * - Side-vector degeneracy, ``Coordinate/LocalToInertial.h:214``
     - ``|down x forward|^2 > 1e-12``
     - F
     - nondimensional (unit vectors), i.e. angle above about 1e-6 rad
     - Falls back to another reference vector when the launch direction is
       within about 1e-6 rad of vertical. A plain ``if`` on a value, so a tape
       recorded on one side is not valid on the other (ADR-0004); the inputs
       are launch-site parameters, not taped variables, in current callers.
   * - Smoothing ``eps`` defaults, ``Aerodynamics/Math.h``,
       ``AerodynamicAngles.h``, ``AerodynamicForces.h``,
       ``AerodynamicMoments.h``, ``MachNumber.h``
     - ``1e-12``
     - F
     - **the same literal in different units**: m/s (speed), K (temperature),
       kg/m³ (density), m/s (sound speed)
     - ``sqrt(x^2 + eps^2)`` keeps ``sqrt`` and division differentiable through
       zero without a branch. The relative perturbation is about
       ``eps^2 / x^2``, at most 1e-24 for physical values above 1 in these
       units, so results are unaffected; but the default is not stated per
       unit (finding 6). ``SpeedOfSoundFromTemperature`` stays finite for
       negative ``T`` (``tests/Aerodynamics/test_MachNumber.cpp``).
   * - ``US1976Atmosphere`` lower bound, ``Environment/Atmosphere.h``
     - altitude clamped at 0 m
     - P
     - metres (geometric versus geopotential input is an open question in
       :doc:`0002-inventory`)
     - Model domain limit: below sea level the sea-level values are returned.
       Pinned by ``tests/Environment/test_atmosphere.cpp`` ("below sea level
       clamps to sea level"). The clamp is silent; nothing reports that the
       input was out of domain.
   * - Dryden matrix exponential, ``Environment/DrydenTurbulence.h:160``
     - scale to ``|M| <= 0.5``, 18 Taylor terms
     - F
     - nondimensional (``A dt``)
     - Truncation ``0.5^19 / 19!``, about 1.6e-23, far below double
       resolution. Statistics pinned by ``tests/Environment/test_DrydenTurbulence.cpp``
       (channel variances, MIL-F-8785C spectrum).
   * - Dryden ``SafeCholesky`` pivot clamp, ``DrydenTurbulence.h:207``
     - pivot ``d <= 0`` set to 0
     - C
     - variance units of the filter states
     - Guards "tiny negative pivots" from roundoff in the Van Loan ``Q``.
       The clamp is unconditional and unreported, whatever the size of the
       negative pivot (finding 7).

Flight dynamics: trim solver
----------------------------

.. list-table::
   :header-rows: 1
   :widths: 22 14 6 18 40

   * - Threshold and location
     - Value
     - Class
     - Units and scaling
     - Justification and test
   * - Stage-1 Newton, ``FlightDynamics/Trim/TrimSolver.h:108``
     - ``|r| < 1e-5``, at most 50 iterations
     - S
     - documented as lbf; **actually** the norm of ``(r_FZ [lbf], r_MY
       [ft lbf])``
     - Mixed-unit Euclidean norm (finding 8). Trim results pinned against
       the NASA reference by ``tests/FlightDynamics/test_TrimSolver.cpp``.
   * - Stage-2 throttle bisection, ``TrimSolver.h:109``
     - ``|T - T_req| < 1e-4`` lbf, at most 60 halvings
     - S
     - lbf, absolute
     - Single-unit, absolute. 60 halvings of [0, 100] % reach 1e-16 %, so the
       force tolerance, not the count, ends the search.

A test-side model of the policy
-------------------------------

``tests/Estimation/test_CovarianceForm.cpp`` lines 141 to 161 is the pattern
ADR-0005 asks for: separate limits per quantity (``tolX``, ``tolR``,
``tolNis``, ``tolP``), covariance compared entry by entry relative to
``sqrt(P_ii P_jj)`` instead of a raw mixed-unit norm, and a comment that
records the observed differences, the higher-precision adjudicator and the
margin (about 100 times the observed difference).

Findings
--------

Recorded as observed on ``6f38568``. The fixes landed in separate changes,
noted under each finding; this record itself changes no code.

1. **Newton termination uses an unscaled mixed-unit norm.** The residual and
   step norms in ``NewtonSolve`` are Euclidean over the stacked stage vector,
   which on ``SE(3) x R^n`` mixes algebra coordinates and the components of
   the Euclidean state, each in its own unit. ``abs_tol = 1e-12`` is
   therefore an absolute bound in no single unit. ADR-0005: "Do not use raw
   mixed-unit Euclidean norms as acceptance criteria without a declared
   scaling." Sizing: a per-block weight in ``NewtonOptions`` with the current
   behaviour as the default; it changes no result unless a caller opts in.
   Fixed in v0.23.0: ``NewtonOptions::residual_scale`` and ``unknown_scale``
   (empty by default, which keeps the unweighted norms) make every norm the
   solver and the Radau IIA re-check judge by the scaled, dimensionless
   ``||v ./ s||``; ``repeat_block_scale`` builds the stage layout. A test
   shows the defect under the default (a start one whole unit from the root
   of an equation with residual 1e-14 per unit is accepted at iteration 0)
   and its removal with scaling (:doc:`../api`, "Newton convergence and its
   norms").
2. **Unexplained factor 10.** The Radau acceptance re-check and the Newton
   stagnation test both allow ten times the residual threshold. Neither
   factor has a stated rationale. Fixed in PR #177 (v0.22.0): they are one
   allowance (the re-check must admit what the stagnation stop accepts), now
   ``NewtonOptions::stagnation_residual_factor`` (default 10), documented.
3. **The ``R`` symmetry bound is absolute for small ``R``.** With
   ``max(1, max|R|)`` as the scale, an ``R`` whose entries are all below 1 is
   tested against an absolute 1e-9. For a sensor with variance 1e-10 (for
   example a 1e-5 rad attitude sensor), an asymmetry of up to ten times its
   variance passes. A relative bound such as ``1e-9 max|R|`` with an explicit floor
   would remove this. Fixed separately in PR #176: each pair is tested
   against ``1e-9 sqrt(R_ii R_jj) + 16 eps max|R|``.
4. **Geodetic conversion fails at an exact pole.** ``ECEFToGeodeticWGS84``
   computes ``h = p / cos(lat) - N``. For ``x = y = 0`` exactly, ``p = 0``
   and ``lat`` comes out as the double nearest pi/2 (``cos`` is about 6e-17,
   not 0), so the first pass gives ``h = -N``; then ``N + h = 0`` in the
   latitude update and both latitude and height become NaN (observed in a
   test written for this finding). The pole test in ``test_FrameConventions``
   passes only because ``GeodeticToECEF(pi/2, ...)`` returns ``x`` of about
   4e-10 m, not zero. The header also says three iterations where the code
   runs five. Fixed separately in PR #175, which uses the division-free
   ``h = p cos(lat) + z sin(lat) - a sqrt(1 - e^2 sin^2(lat))``.
5. **A guard that disappears in float.** ``S(1e-300)`` underflows to zero
   for ``S = float``, so the ``sqrt`` guards in ``SO3::Log_R`` give no
   protection in a float tape. Float AD is not a declared capability today
   (:ref:`adr-0004`), so this is latent; a scalar-derived value such as
   ``std::numeric_limits<S>::min()`` would hold for every scalar. Fixed in
   PR #177 (v0.22.0): ``Math::tiny_s<S>()`` keeps exactly 1e-300 for double
   and the double-based AD scalars (generated C byte-identical) and uses the
   smallest normal float for float and ``AD<float>``.
6. **One smoothing default, four units.** The aerodynamics ``eps = 1e-12``
   is used for speed, temperature, density and sound speed. It is
   numerically harmless at physical magnitudes, but ADR-0005 requires
   each tolerance to carry units; the documentation should state them per
   function. Fixed in PR #177 (v0.22.0): every ``@param eps`` now names its
   unit and the size of its effect at physical values.
7. **Unreported covariance repair.** Dryden ``SafeCholesky`` sets a
   non-positive pivot to zero with no bound and no diagnostic. ADR-0005: a
   repair "must be explicitly diagnosed, bounded and tested." A bound relative
   to the diagonal (as in ``EKF.h``) and an assertion or counter for pivots
   beyond it would satisfy it. Fixed separately in PR #176: pivots down to
   ``-1000 eps max(diag Q)`` are zeroed as rounding; a more negative or NaN
   pivot throws ``std::domain_error``.
8. **Trim convergence norm mixes lbf and ft·lbf.** The stage-1 residual is
   ``(r_FZ [lbf], r_MY [ft lbf])`` and ``kTol`` is documented as lbf. For the
   F-16 (mean chord about 11.3 ft) a moment residual of ``1e-5`` ft·lbf is a
   far tighter balance than a force residual of ``1e-5`` lbf. Dividing the
   moment by the reference chord would put both in lbf.

Not covered by this inventory
-----------------------------

* Test acceptance limits (class A) across the suite: hundreds of literals,
  better audited per test file against ADR-0006.
* Thresholds inside vendored code (Eigen, CppAD, ecos, fmu4cpp).
* The DAVE-ML table limits in ``Serialization``, which are model data from
  the file, not code tolerances.
* Generated estimator C (Hemerion's copy), which inherits the thresholds of
  the maps it is taped from.
* Floating-point environment (contraction, fast-math, denormals): the
  ADR-0005 item "state and test assumptions" is not addressed here.
