.. SPDX-License-Identifier: MIT
.. _adr-0009:

ADR-0009: Covariance reset and default error convention
=======================================================

:Status: Accepted, implemented
:Date: 2026-12-27; accepted 2026-12-28
:Depends on: :ref:`adr-0001`, :ref:`adr-0003`, :ref:`adr-0005`, :ref:`adr-0006`
:Issue: #139

Context
-------

``InvariantEKF`` carries the error convention (right- or left-invariant) as
a template parameter, with right-invariant as the default at the time. That default was
chosen on 2026-12-03 from two NumPy Monte Carlo studies
(:ref:`sensor-fusion-convention-evidence`), in which the left-invariant
filter was badly overconfident on the rocket ascent and under large heading
errors. No filter in those studies, and none in ``EKF.h``, applied a
covariance reset. Issue #139 asks for the paired experiment with and without
it. The experiment has now been run (``scripts/iekf_reset_mc.py``), and it
changes the picture in three ways.

**The reset removes the convention from the filter.** After an update moves
the estimate by :math:`\delta`, the covariance still describes the error
about the estimate before the correction. Re-expressing it,

.. math::

   P \leftarrow J P J^{\mathsf T}, \qquad
   J_{\mathrm{RI}} = J_l(\delta), \qquad
   J_{\mathrm{LI}} = J_r(\delta) = J_l(-\delta),

with the group Jacobian at all orders in :math:`\delta`, keeps
:math:`P_R = \Ad_{\hat X} P_L \Ad_{\hat X}^{\mathsf T}` through the update.
Both filters then compute the same estimate and the same covariance in exact
arithmetic. The equivalence under a full reset is known from the literature
(arXiv 2506.01514, arXiv 2507.04568); it is not a result of this project.

**The December evidence against left-invariant was an artefact.** The
prototype's truth turns the vehicle through a finite angle in single 20 ms
steps: 0.81 rad at the first turn, up to 2.3 rad at the engine events of the
ascent. The transition matrix is
:math:`\Phi = I + \bar F h + \tfrac12(\bar F h)^2`. The left-invariant
:math:`F` contains :math:`-[\omega]_\times`, so its :math:`\Phi` is wrong by
about :math:`(\lVert\omega\rVert h)^3/6`: about 9 % at 0.81 rad, and
meaningless at 2.3 rad. The right-invariant :math:`F` does not contain
:math:`\omega` and is not affected. With :math:`\exp(\bar F h)` in place of
the truncation, the difference on the ascent disappears, with or without the
reset.

**What is left is numerics, and there left-invariant is better.** The
right-invariant covariance stores world-frame coordinates coupled through
:math:`[\hat p]_\times`. In float32 its relative rounding error grows with
the distance from the LCI origin; the left-invariant one does not see that
distance.

Evidence
~~~~~~~~

``scripts/iekf_reset_mc.py``, 20 paired seeds per row, float32 square-root
factor, second half of each run. Entries are the mean NEES of the 16-state
error, LI / RI; 16 is consistent. "Order 2" is the second-order
:math:`\Phi` that the C++ filter used in both conventions when the experiment
was run; it is still the RI one.

.. list-table::
   :header-rows: 1
   :widths: 28 18 18 18 18

   * - Scenario
     - Order 2, no reset
     - Order 2, reset
     - Exact :math:`\Phi`, no reset
     - Exact :math:`\Phi`, reset
   * - Nominal
     - 16.3 / 15.5
     - 16.5 / 15.5
     - 15.6 / 15.5
     - 15.5 / 15.5
   * - GNSS outage
     - 18.9 / 16.0
     - 19.3 / 16.0
     - 15.9 / 16.0
     - 16.0 / 16.0
   * - 45° heading error
     - 283 / 18.4
     - 237 / 15.9
     - 15.5 / 18.4
     - 15.9 / 15.9
   * - 120° heading error
     - 28 500 / 150
     - 5 430 / 19.8
     - 9 470 / 150
     - 19.9 / 19.8
   * - Rocket ascent (Scenario 17, 0 to 200 s)
     - 333 / 15.3
     - 330 / 15.4
     - 15.4 / 15.3
     - 15.4 / 15.4
   * - 150 km out, straight, weak yaw
     - 94 / 6 360
     - 122 / 1 490 (3 failed)
     - 94 / 6 460
     - 122 / 1 120 (2 failed)

(The first column repeats the December study; it gave 319 / 15.3 on the
ascent. The LI figure is dominated by a few seeds and is sensitive to
rounding.) The 120° row is why the reset is needed as well as a correct
:math:`\Phi`: without it both conventions are overconfident.

The last row is different. Yaw is unobservable there and its error grows to
tens of degrees, so neither filter is consistent, and the reset does not help
(median NEES of LI 35 without, 37 with). RI and LI also differ in this row in
float64 (423 with 7 failures against 122, exact :math:`\Phi`, reset), which
contradicts the equivalence at first sight. ``--equivalence`` finds the two
causes: the prototype starts the RI factor from an eigendecomposition of
:math:`P_0`, which loses the small variances next to entries of
:math:`10^8`, and the two :math:`\Phi` are discretised differently, an error
that :math:`[\hat p]_\times` amplifies. With the exact initial square root and
the same discretisation, the RI filter reproduces the LI one to
:math:`10^{-4}` degrees in yaw over 300 s on all four seeds tried. A failure
here means that the :math:`P` formed for the NEES has no Cholesky factor.

The C++ left-invariant filter now uses the closed-form derivative of its own
step in place of the series. The same change in the prototype
(``--phi=step``, 20 seeds, LI, no reset / reset) gives 15.6 / 15.5 (nominal),
15.9 / 16.0 (outage), 15.6 / 15.9 (45°), 9 930 / 19.8 (120°), 15.3 / 15.3
(ascent) and 95 / 123 (150 km out): the exact-:math:`\Phi` columns again, to
within the scatter of the inconsistent cases.

The C++ filter agrees (``tests/Estimation/test_CovarianceReset.cpp``, smooth
truth). From 45° of heading error the two
conventions with reset agree to 0.01 σ in the state and 0.1 % in the
covariance after 60 s. In float32 at 100 km from the origin, the yaw σ of
the left-invariant filter is within 0.5 % of the double-precision one; that
of the right-invariant filter is 58 % of it, so it is overconfident in the
direction that matters.

Decision
--------

1. **The reset is an option of the reference filter**, on by default since the
   switch in point 4.
   ``CovarianceReset {None, Full}`` is the fourth template parameter of
   ``InvariantEKF``, after the covariance form. ``Full`` applies
   ``covarianceResetJacobian<C>()`` after every applied update: to the factor
   in the square-root form (:math:`F \leftarrow JF`), to :math:`P` in the
   Joseph form. The group Jacobian is ``SE23::LeftJacobian``, in closed form.
   The first-order :math:`I \pm \tfrac12\ad_\delta` is not offered: it leaves
   a difference between the conventions at the next order and saves nothing
   that matters.

2. **The reset is part of the configuration contract.** The descriptor gains
   a line ``reset=full``, only when the reset is on. A descriptor without the
   line means no reset, so every hash issued without it stays valid, and
   a consumer built without the reset rejects vectors made with it.

3. **Both conventions stay available** as a template parameter. This takes
   over the subject of the draft "Invariant error convention as a template
   parameter" (PR #152), which was never merged into main.

4. **The default is left-invariant with full reset, square-root covariance**,
   since 2026-12-28. ``kErrorConvention`` is left-invariant,
   ``kCovarianceReset`` is ``Full``, and ``EkfReplay`` follows. The default
   hash of ``nav-baro-gnss16`` changes from ``0x9eb76d407a6991d9`` to
   ``0x60a772da6d2f6872``. The old default keeps its hash and its golden
   vectors when named explicitly. (:ref:`adr-0010` has changed the default
   hash again since.)

Conditions for the switch
~~~~~~~~~~~~~~~~~~~~~~~~~

* **Met (2026-12-27).** The left-invariant :math:`\Phi` is exact in the
  rotation within a step: ``leftInvariantTransition()``, the closed-form
  derivative of the nonlinear step (:ref:`sensor-fusion-discretisation`). At
  100 Hz the truncation it removes cost :math:`2\times 10^{-7}` per step at
  1 rad/s and :math:`2\times 10^{-4}` at 10 rad/s, so it matters for spinning
  or tumbling vehicles and at staging, not in ordinary flight. The
  left-invariant descriptor names it (``transition=closed-form``), so that
  filter has a new hash and its golden vectors were regenerated. The
  right-invariant descriptor, hash, golden vectors and generated C are
  unchanged.
* **Met (2026-12-27).** The ascent is run in the C++ filter, with truth whose
  attitude is continuous: the NASA Scenario 17 rocket, 100 paired seeds
  (:doc:`../examples/rocket_ascent_ekf`). In double, all four combinations of
  convention and reset are consistent (mean NEES 16.3 to 16.7), and with the
  reset the two conventions agree within 0.2 % in every run. With a float32
  covariance LI is unchanged and RI is not consistent (45.7).
* **The state stays in double**, whatever the covariance uses. This condition
  comes out of the same runs: with the state in float32 both conventions fail
  on the ascent (mean NEES above 4 800), from a position resolution of 3 to
  6 cm at several hundred kilometres. A target that must carry the state in
  float32 needs a nearer origin, which is a separate decision.
* **Met (2026-12-28).** The generator emits the reset, and the golden vectors
  cover it: ``--reset full`` on ``generate_ekf_c`` and
  ``generate_golden_vectors``, with three new vector files. A filter built from
  the generated C alone replays them, and one without the reset fails them.
  Output without the option is byte for byte what it was.
* **Met (2026-12-28).** Hemerion has regenerated its C and golden vectors (its
  PRs #101 and #102), and replays them. Its Monte Carlo over the co-simulation
  was flown again with ten paired seeds per case: see :ref:`adr-0010`.

Known limit: the first fix after a long GNSS outage
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~

The ascent was flown again without GNSS from 100 to 160 s
(``RocketAscentEkf --gnss-outage``), 100 seeds, double. Mean / median NEES in the
second half:

.. list-table::
   :header-rows: 1
   :widths: 40 30 30

   * - Filter
     - One pass (the library at the time)
     - Two passes (prototype)
   * - RI, no reset (the default until now)
     - 97.1 / 37.1
     - 37.8 / 23.4
   * - LI, no reset
     - 18.4 / 16.8
     - 35.9 / 22.8
   * - RI, reset
     - 45.1 / 23.2
     - 18.7 / 16.9
   * - LI, reset (the default now)
     - 45.1 / 23.2
     - 18.7 / 16.9

The first fix moves the position by :math:`\delta\rho` and corrects the attitude
by :math:`\delta\phi`. The update is linearised at the estimate before it, which
neglects :math:`\tfrac12\,\delta\phi\times\delta\rho`: of the order of
10 m here, against a fix of 1.5 m. The filter then reports 1.2° of tilt
uncertainty where the error is 4°. The reset assumes that the posterior it is given is
right, so it carries the error on. Two passes of a Gauss-Newton iteration remove
it, and then the filters *with* reset are the consistent ones. LI without reset
does well in one pass because two errors nearly cancel, not because it is
right.

The new default is better than the old one in this case, and at least as good
in every other one above, so the switch did not wait for the iteration. It was
added the same day: :ref:`adr-0010`, now part of the default filter.

Alternatives and consequences
-----------------------------

* **Keep right-invariant, add the reset.** Equivalent in exact arithmetic,
  but it depends on how the factor is started and discretised far from the
  origin even in double. In float32
  it loses accuracy with distance from the origin, and with the Joseph form it
  loses positive definiteness.
* **Right-invariant with a moving LCI origin.** Bounds the lever arm, but
  adds a re-anchoring step and its own covariance transformation. Not needed
  if the left-invariant form is used.
* **Left-invariant without reset.** Cheaper by one 9×9 product per update,
  but inconsistent under large corrections (120° row). It is the better filter
  for the first fix after an outage only while the update is not iterated
  (:ref:`adr-0010`).
* **Switch the default before the artefacts exist.** Rejected on 2026-12-27: it
  would have broken the hash contract silently, which issue #139 rules out.

The reset costs one Jacobian and one 9×16 product per applied update. With
the reset, the choice of convention is a question of conditioning and code
size only, and evidence for or against a convention from a filter without
reset does not carry over. A constant magnetometer Jacobian, the usual
argument for right-invariant, is a cost argument and not an accuracy one.

The December decision "default for the rocket is right-invariant" is not
supported by its evidence any more. :doc:`../sensor_fusion` keeps the
original numbers and says so.

Acceptance and enforcement
--------------------------

* ``tests/Estimation/test_CovarianceReset.cpp``: the Jacobian equals the
  finite difference of the filter's own retract and error maps, for
  corrections from 0.001 to 2 rad, and the other convention's Jacobian does
  not; RI and LI agree with the reset and disagree without it; the two
  covariance forms agree; the default, and hashes without the reset and rejected updates unchanged;
  float32 at 100 km.
* ``tests/Estimation/test_ProcessModel.cpp``: the left-invariant :math:`\Phi`
  equals CppAD's derivative of the step for rotations from 0 to 2.3 rad; the
  second-order series fails the same comparison.
* ``tests/Math/test_LieJacobians.cpp``: ``SE23::LeftJacobian`` against the
  independent series, on both sides of its small-angle switches.
* ``tests/Estimation/test_Configuration.cpp`` (pinned hash) and
  ``test_GoldenVectors.cpp`` pass without any change to the pins or data of the
  filters without reset; ``test_EkfCodeGen.cpp`` checks the generated reset.
* ``tests/Estimation/test_Replay.cpp``: with the reset, both conventions
  report the same replay.
* ``tests/Examples/test_RocketAscentEkf.cpp``: the rocket through staging, 0 to
  45 s: continuous attitude, RI and LI equal with the reset, LI unchanged by a
  float32 covariance.
* ``scripts/iekf_reset_mc.py`` reproduces the table above, and
  ``RocketAscentEkf`` the ascent figures.

Not covered: Earth rotation, delayed measurements, flight data, and float32
on the target processor.
