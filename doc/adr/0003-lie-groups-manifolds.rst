.. SPDX-License-Identifier: MIT
.. _adr-0003:

ADR-0003: Lie groups and manifold architecture
==============================================

:Status: Accepted, partly implemented (see :doc:`evidence`)
:Date: 2026-12-08
:Depends on: :ref:`adr-0001`, :ref:`adr-0002`

Context
-------

Aetherion uses spatial algebra, RKMK and invariant estimation. A prior
RKMK trivialization sign correction demonstrated that agreement on a
symbol such as dexp does not imply agreement on its definition.
Shared operations must have one mathematical owner.

Decision
--------

Math owns reusable SO(3), SE(3), SE_2(3) and product-manifold primitives,
with compatibility forwarding headers during extraction. Distinguish
group elements, tangent vectors, dual vectors and local state charts.
A product manifold is not automatically a semidirect-product group.

For matrix groups define hat/vee and the bracket by

.. math::

   \widehat{[a,b]}=[\hat a,\hat b],\qquad
   \operatorname{ad}_a b=[a,b],\qquad
   \widehat{\operatorname{Ad}_g a}=g\hat a g^{-1}.

For SE(3) coordinates use (angular, linear); for SE_2(3) use (rotation,
velocity, position). The latter composes as
(R1 R2, R1 v2 + v1, R1 p2 + p1). Wrenches use the dual ordering
(moment, force). Define the power-preserving wrench transformation as
inverse transpose of the corresponding twist transformation; the
spatial cross-force operator is minus transpose of cross-motion.
Never use the word coadjoint without specifying the direction and pairing.

Define the differential of Exp explicitly through spatial and body
trivialization rather than relying on overloaded names:

.. math::

   J_l(a)b = (D\operatorname{Exp}_a[b])\,\operatorname{Exp}(-a),
   \qquad
   J_r(a)b = \operatorname{Exp}(-a)\,(D\operatorname{Exp}_a[b]).

The matrix products above are identified with algebra coordinates by
vee. Thus J_l(a) is the integral of exp(s ad_a) from zero to one,
and J_r(a)=J_l(-a). For g=g0 Exp(a), body velocity g^{-1} gdot
equals J_r(a) adot; for g=Exp(a) g0, spatial velocity gdot g^{-1}
equals J_l(a) adot. Inverse Jacobians must use the matching sign.
Any legacy dexp name must be mapped to one of these definitions and
tested before refactoring; do not silently change its meaning.

Retractions, local errors, and tangent transport must identify their
base point, multiplication side and chart. Invariant estimator error
names and body/spatial velocity names are distinct conventions:
RI error X Xhat^{-1} implies left-multiplied correction, LI error
Xhat^{-1} X implies right-multiplied correction. Additive biases remain
Euclidean. This ADR does not choose the estimator covariance-reset policy.

Exp/Log are local inverses only on the declared chart. Document the
principal rotation logarithm, its cut at pi, singular Jacobian domains,
small-angle series, and the behavior at invalid group elements.
Do not promise smooth derivatives at the cut locus or silently project
invalid inputs. Retractions other than Exp require their own derivative
and order contract. No ad hoc quaternion renormalization as a substitute
for proving integration order; any normalization must have a documented
purpose and verified error effect.

Alternatives and consequences
-----------------------------

Independent group implementations in each algorithm are rejected:
they diverge in signs, domains and numerical handling. A single
unqualified dexp convention is concise but ambiguous. The chosen
explicit definitions and shared kernels require compatibility wrappers
and stronger tests but make geometric correctness reviewable.

Acceptance and enforcement
--------------------------

* Inventory every group operation and existing dexp caller; record the
  exact trivialization and coordinate layout in code and documentation.
* Test identity, inverses, composition, bracket/Adjoint identities and
  power pairing, including noncommuting rotations and translations.
* Compare each Jacobian and inverse to independent finite perturbations
  of the defining Exp map on both sides; test zero, near zero, ordinary
  rotations and both sides of documented branch thresholds.
* Check Exp/Log by group equivalence near pi, not arbitrary axis-sign
  equality; verify declared failure/domain behavior.
* Verify retraction/error inverses and chart transition differentials
  including SE_2(3) translational blocks; use nonidentity base points.
* Require step-halving evidence for noncommutative, coupled integration
  tests; a constant commuting field alone cannot detect a wrong sign.
* Ensure no duplicated canonical group kernels or dependency from Math
  into Dynamics or Estimation. Preserve previous numerical evidence.

Evidence: :doc:`../group_exp_log`, :doc:`../rkmk`,
:doc:`../product_manifolds` and :doc:`../unified_notation`
contain baseline mathematics. Full caller inventory, independent derivative
coverage and modular extraction are pending.
