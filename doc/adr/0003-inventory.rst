.. SPDX-License-Identifier: MIT
.. License-Filename: LICENSE
.. _adr-0003-inventory:

ADR-0003 inventory: Lie-group operations and the Exp differential
===================================================================

Inventory required by :ref:`adr-0003`. It records what the code does at
2026-12-18 (version 0.20.0); it is not a claim of compliance. Each row names
the operation, where it lives, the convention it implements and which test
pins it. Findings are listed separately so that follow-up work can be sized.

All three groups live in ``Aetherion/Math/`` (component ``Aetherion::Math``,
ADR-0001) in the namespace ``Aetherion::Math::Lie``. The headers under
``Aetherion/ODE/RKMK/Lie/`` are forwarding headers kept for existing
consumers; they also keep the old spelling ``Aetherion::ODE::RKMK::Lie``
alive as an alias (``LegacyNamespace.h``). ``Math`` depends on Eigen and CppAD
only, and names no ODE namespace (finding 4).

Definitions the inventory is measured against
---------------------------------------------

From ADR-0003, with ``Exp`` the group exponential and ``hat``/``vee`` the usual
isomorphism between coordinates and the matrix algebra:

.. math::

   J_l(a)\,b = (D\operatorname{Exp}_a[b])\operatorname{Exp}(-a),\qquad
   J_r(a)\,b = \operatorname{Exp}(-a)\,(D\operatorname{Exp}_a[b]),\qquad
   J_l(a) = \sum_{k\ge0}\frac{\operatorname{ad}_a^k}{(k+1)!},\quad J_r(a)=J_l(-a).

Coordinate layouts as implemented: SO(3) ``w``; SE(3) ``(angular, linear)``;
SE_2(3) ``(rotation, velocity, position)``. The SE(3) and SE_2(3) ``ad``
matrices used by the tests are the ones obtained from the matrix commutator,
which ``test_LieJacobians`` checks first (layout and bracket sign).

Group operations
----------------

.. list-table::
   :header-rows: 1
   :widths: 26 34 40

   * - Operation (location)
     - Contract as implemented
     - Pinned by
   * - ``SO3::Exp_R(w)`` (Math/Lie/SO3.h)
     - Rodrigues, ``I + A [w]x + B [w]x^2`` with ``so3_ABC``; series branch
       below ``|w| = 1e-4`` through ``CondExp``
     - ``test_LieJacobians`` (oracle matrix exponential, both sides of the
       switch), ``tests/ODE/test_SO3.cpp``
   * - ``SO3::Log_R(R)``
     - Principal logarithm, ``|w| <= pi``; axis from the symmetric part within
       1e-4 of the cut, so ``Exp(Log(R)) = R`` there. The sign of ``w`` at
       exactly ``pi`` is not specified. Domain: ``R`` must be a rotation; this
       is the unchecked, AD-taped path and it does not detect invalid input
       (finding 2)
     - ``test_LieJacobians`` (group equivalence for four axes and angles up to
       and including ``pi``), ``tests/ODE/test_SO3.cpp``
   * - ``SO3::LeftJacobian(w)``
     - ``J_l(w) = I + B [w]x + C [w]x^2``; ``J_r(w) = LeftJacobian(-w) = J_l(w)^T``
     - ``test_LieJacobians``: finite difference of the oracle Exp, both
       trivialisations, nonidentity base point, ad series, eleven angles
       from 0 to 3.1 including 9.9e-5 and 1.01e-4
   * - ``SO3::LeftJacobianInverse(w)``
     - ``J_l(w)^-1`` in closed form; ``D`` series below ``|w| = 1e-4``
     - ``test_LieJacobians`` (product with ``J_l``, continuity at the switch)
   * - ``SO3::IsRotation(R, tol)``, ``SO3::Log_R_checked(R, tol)``
     - Value-based validity (finite, ``max|R^T R - I| <= tol``,
       ``|det R - 1| <= tol``, default ``tol = max(1e-6, 1000 eps)``: 1e-6 for
       double, about 1.2e-4 for float, so float roundoff drift is accepted) and the logarithm as
       ``std::optional``, ``nullopt`` for an invalid ``R``. Arithmetic scalars
       only; nothing is projected
     - ``test_LieJacobians`` (scaled, zero, reflection, ``-R``, NaN, infinity
       rejected; 5000-product drift accepted; valid input identical to
       ``Log_R``)
   * - ``SE3::Exp(xi)``
     - ``(Exp_R(w), J_l(w) v)``; ``xi = (angular, linear)``
     - ``test_LieJacobians`` (oracle), ``tests/ODE/test_SE3.cpp``
   * - ``SE3::operator*``, ``inverse``
     - ``(R1 R2, p1 + R1 p2)``; ``(R^T, -R^T p)``. Only ``R`` and ``p`` are
       touched; there is no stored quaternion
     - ``tests/ODE/test_SE3.cpp``
   * - ``SE3::ad_matrix(xi)``
     - ``[[W, 0], [V, W]]`` on ``(angular, linear)``
     - ``test_LieJacobians`` (equals the vee of the matrix commutator)
   * - ``SE3::dexp_inv(x)``
     - ``J_l(x)^-1``, exact: ``[[J^-1, 0], [-J^-1 Q J^-1, J^-1]]`` with the
       closed-form ``Q(w, v)`` (``Math::so3_Qcoeffs``), series below
       ``|w| = 0.1``; AD-safe through ``CondExp``. Replaced the Bernoulli
       series truncated at ``ad^4``
     - ``test_LieJacobians`` (product with the ad-series and finite-difference
       ``J_l`` is the identity to 1e-10 up to 3.1 rad, continuity at the
       ``0.1`` switch, CppAD tape value and Jacobian, wrong side detected)
   * - ``SE3::dexp_inv_left(x)``
     - ``dexp_inv(-x)`` which is ``J_r(x)^-1``
     - ``test_LieJacobians`` (same, against the oracle ``J_r``)
   * - ``SE23::Exp``, ``Log`` (Math/SE23.h)
     - ``(Exp_R(phi), J_l(phi) nu, J_l(phi) rho)`` and its inverse. ``Log`` is
       checked for arithmetic scalars (invalid ``R`` gives a NaN tangent, never a
       projection); AD scalars keep the unchecked ``Log_R`` so tape and generated
       code are unchanged
     - ``test_LieJacobians`` (oracle Exp, Log round trip),
       ``tests/Estimation/test_ProcessModel.cpp``
   * - ``SE23::Adjoint``
     - ``[[R,0,0],[[v]x R, R, 0],[[p]x R, 0, R]]``
     - ``test_LieJacobians`` (equals ``vee(X hat(a) X^-1)`` at a nonidentity
       element), ``test_ChartTransform``
   * - 9x9 differential of ``SE23::Exp``
     - ``SE23::LeftJacobian(xi)``, closed form, all orders;
       ``J_r(xi) = LeftJacobian(-xi)``. Used by the covariance reset
       (:ref:`adr-0009`)
     - ``test_LieJacobians``: finite difference of the library ``Exp``
       equals the ad series of the SE_2(3) algebra on both sides, and
       ``LeftJacobian`` equals that series around its switches; the
       lower-left blocks are checked to be nonzero

Legacy dexp names mapped to the ADR definitions
-----------------------------------------------

The caller register in :doc:`inventory` is unchanged. This table fixes what
each name means. Every row is now pinned by a two-sided test.

.. list-table::
   :header-rows: 1
   :widths: 30 22 48

   * - Legacy name
     - ADR meaning
     - Note
   * - ``SO3::LeftJacobian(w)``
     - ``J_l(w)``
     - Exact definition; also ``dexp`` of the rkmk.rst notation
   * - ``SO3::LeftJacobian(-w)``
     - ``J_r(w)``
     - No separate function exists
   * - ``SO3::LeftJacobianInverse(w)``
     - ``J_l(w)^-1``
     -
   * - ``SE3::dexp_inv(x)``
     - ``J_l(x)^-1``, exact
     - Body/right-trivialised stage rate needs ``J_r^-1``, i.e. the next row
   * - ``SE3::dexp_inv_left(x)``
     - ``J_r(x)^-1``, exact
     - The RKMK stage correction for ``g = g0 Exp(a)``, body velocity
       ``g^-1 gdot = J_r(a) adot``
   * - ``dexpInv``, ``left_jacobian_inv``, ``LeftJacobianInv`` (formerly probed
       by ``detail::se3_dexp_inv`` in the Radau residual)
     - none
     - Not defined anywhere; the probe is removed and the residual calls
       ``SE3::dexp_inv`` / ``dexp_inv_left`` directly

Findings
--------

Behaviour found while writing the tests. Findings 1 to 3 have been addressed
(below); 4 and 5 were addressed later.

1. **Resolved.** ``SE3::dexp_inv`` truncated the Bernoulli series after
   ``ad^4``. Residual ``|dexp_inv(x) J_l(x) - I|_F`` before the change, for a
   rotation angle ``theta`` and a translation of order one:

   .. list-table::
      :header-rows: 1

      * - theta [rad]
        - 0.1
        - 0.4
        - 0.8
        - 1.6
        - 3.0
      * - residual before
        - 2.8e-9
        - 2.9e-6
        - 9.4e-5
        - 3.0e-3
        - 7.1e-2

   It is now the exact blockwise inverse of ``J_l`` with the closed-form
   ``Q(w, v)``. The coupling coefficients ``q2 = (1 - 2B)/(2 theta^2)`` and
   ``q3 = (3C - B)/(2 theta^2)`` cancel badly for small ``theta`` (``q3``
   loses every digit near 1e-4), so Taylor series are used below
   ``theta = 0.1``. Residual after: below 1e-10 from 0 to 3.1 rad, on both
   sides of both switches (1e-4 and 0.1); the CppAD tape records and
   differentiates through both. The change alters results of the RKMK
   integrators only at the size of the old truncation error.
2. **Resolved at the callers.** ``SO3::Log_R`` accepted invalid input
   silently: ``Log_R(2 I)`` returned the zero vector, ``Log_R(0)`` returned a
   rotation by ``pi`` about the x axis, NaN propagated. ``Log_R`` is also what
   the AD tape and the generated estimator code are built from, and the
   generated C that Hemerion verifies byte for byte must not change, so it
   keeps its signature and its tape and documents its domain.
   ``SO3::IsRotation`` and ``SO3::Log_R_checked`` are the failure path, and
   ``SE23::Log``, the only caller of ``Log_R`` outside the tests, uses them for
   arithmetic scalars: an invalid rotation block gives a NaN tangent, which is
   loud, never projected and needs no exception. AD scalars keep the unchecked
   call, because validity there would be a branch on a recorded value. The
   tolerance scales with the scalar (``DefaultRotationTolerance``): a fixed
   1e-6 rejected the rotations of the float32 filter, whose roundoff drift is
   larger.
3. **Resolved.** The Radau residual probed four spellings of the inverse
   differential and three existed nowhere. The probe is removed; the residual
   calls ``SE3::dexp_inv`` and ``dexp_inv_left`` directly. No other copy of the
   truncated series exists in the tree: the explicit RK4, the Radau residual
   and the stage residual all call the one routine.
4. **Resolved.** The groups moved to
   ``Aetherion::Math::Lie`` and every in-tree user was migrated. The old
   spelling still compiles through an alias in the ODE-side forwarding
   headers, so Math does not name ODE for it. The scalar helpers the groups
   use (``is_cppad_ad``, ``is_cppad_ad_v``, ``sin_s``, ``cos_s``, ``sqrt_s``,
   ``abs_s``, ``condexp_lt/le/gt/ge``, ``so3_ABC``, ``so3_Qcoeffs``) were
   in ``Math/Scalar.h`` but in the namespace ``Aetherion::ODE::RKMK::Core``;
   they are now in ``Aetherion::Math``. Their in-tree users (the Math group
   headers, ``Estimation/LCIFrame.h``, ``Estimation/MeasurementModels.h``,
   ``ODE/RKMK/Core/Concepts.h``, ``ODE/RKMK/Core/Tableau.h`` and
   ``tests/ODE/test_Scalar.cpp``) were migrated. Only these twelve names
   moved: the rest of ``Core`` (Newton, tableaux, stage packing) is ODE code
   and stays. The old qualified spellings still compile through
   using-declarations in the ODE-side forwarding header
   ``<Aetherion/ODE/RKMK/Core/Scalar.h>``, not an alias of the whole
   namespace, and ``tests/Math/test_ForwardingHeaders.cpp`` checks that each
   old spelling names the same entity as the new one. Behaviour is unchanged:
   no function body was edited.
5. **Resolved by removing the member.** ``SE3`` stored a quaternion next to
   ``R`` and rebuilt and normalised it on every product and inverse. The
   group law only reads ``R``, so the rebuild had no effect on state
   evolution; it changed only the telemetry quaternion and gave the AD tape
   a branch (Eigen builds a quaternion from a matrix by branching on the
   trace). The member is gone: ``R`` is the single representation and
   ``rotation()`` derives the unit quaternion on demand. ``SE3(R, p)`` now
   stores ``R`` as given, where it used to project it through a quaternion.
   This removes a class of bug as well: initialisers that set ``R`` but not
   ``q`` used to leave the two inconsistent and the integrator integrated
   from ``q``. ``test_SE3StateInit`` pins the new contract, including that a
   tape recorded at one rotation is valid at another, and that 10^5 products
   stay orthonormal to 1e-10 with no renormalisation.

Not covered by this inventory or its tests
------------------------------------------

* Power-preserving wrench transformation: covered by ``tests/Spatial/test_Power.cpp``
  and ``test_PointShift`` (:doc:`0002-inventory`), not re-tested here.
* Step-halving evidence for noncommutative coupled integration:
  ``tests/RigidBody/test_ConvergenceOrder.cpp`` (order 4 and 5), unchanged.
* Retraction/error inverses and chart transition differentials at
  nonidentity base points: ``test_ChartTransform`` (ADR-0002 work).
* Estimator covariance-reset policy: out of scope of the ADR; see
  :ref:`adr-0009`.
* MSVC results for the new test: not run.
