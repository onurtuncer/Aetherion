.. SPDX-License-Identifier: MIT
.. _adr-0010:

ADR-0010: Relinearised GNSS update
==================================

:Status: Accepted, implemented
:Date: 2026-12-28
:Depends on: :ref:`adr-0001`, :ref:`adr-0005`, :ref:`adr-0009`
:Issue: #139

Context
-------

:ref:`adr-0009` made the covariance reset part of the default filter. The reset
re-expresses the posterior exactly, so it is as right as the posterior it is
given. A GNSS update is linearised at the estimate before it. When the fix moves
the estimate far, that linearisation is wrong: a correction
:math:`\delta=(\delta\phi,\delta\nu,\delta\rho)` moves the position by
:math:`\hat R J_l(\delta\phi)\,\delta\rho`, not by :math:`\hat R\,\delta\rho`,
and the neglected :math:`\tfrac12\,\delta\phi\times\delta\rho` can be far larger
than the noise of the fix. Two cases show it: the first fix after a long outage,
and the first fixes after a start with a large heading error.

Decision
--------

1. **GNSS position and velocity updates are linearised twice.** The first pass
   gives a correction :math:`\delta_1`. The measurement is linearised again at
   :math:`\hat x\boxplus\delta_1`, and the update is applied from the estimate
   and covariance before the fix, with

   .. math::

      H = H_1 J(\delta_1), \qquad z = z_1 + H\,\delta_1,

   where :math:`z_1, H_1` are the innovation and Jacobian at the new point and
   :math:`J` is the reset Jacobian of :ref:`adr-0009`. This is two passes of the
   Gauss-Newton iteration of an iterated EKF. A third changes nothing
   measurable (below).
2. **Always, not above a threshold.** The cost is the same in every step, so the
   worst case on the target is the case that is tested. For a small correction
   the result is that of one pass.
3. **The NIS is that of the first pass**, the innovation the filter predicted.
   A gate decides on it, before the second pass.
4. **Barometer and magnetometer updates stay at one pass.** Neither follows a
   jump in the cases studied.
5. **It is an option with a default**, as the reset is: ``GnssUpdate
   {SinglePass, Relinearised}``, the fifth template parameter of
   ``InvariantEKF``, default ``Relinearised``. The descriptor has the line
   ``gnss_update=relinearised`` only when it is on, so earlier hashes stay valid.
   The default hash of ``nav-baro-gnss16`` becomes ``0x6492fbd0440d464d``
   (was ``0x60a772da6d2f6872``), that of ``nav-baro-gnss-mag19``
   ``0x1e66518a95f456f1`` (was ``0xe5a7dd8bcdee373e``).
6. **The generator emits no new function.** The second pass is composed of
   ``retract``, the measurement function and ``covariance_reset``. The generated
   header defines ``<STEM>_GNSS_UPDATE_RELINEARISED``, and the hash and the
   golden vectors tell the filters apart. ``--gnss-update relinearised`` needs
   ``--reset full``.

Evidence
--------

Mean / median NEES of 16 states over the second half of the run, 100 paired
seeds, double precision; 16 is consistent. Rocket: ``RocketAscentEkf`` with
``--gnss-update``.

.. list-table::
   :header-rows: 1
   :widths: 28 18 18 18 18

   * - Rocket ascent
     - LI, reset, one pass
     - LI, reset, two passes
     - LI, no reset, one pass
     - LI, no reset, two passes
   * - Nominal
     - 16.4 / 15.8
     - 16.4 / 15.8
     - 16.3 / 15.8
     - 16.3 / 15.9
   * - 45° heading error
     - 16.7 / 15.6
     - 16.6 / 15.9
     - 16.5 / 15.7
     - 16.5 / 15.9
   * - 120° heading error
     - 19.9 / 17.4
     - 16.7 / 16.0
     - 19.4 / 16.5
     - 16.5 / 16.4
   * - No GNSS, 37.4 to 67.4 s
     - 16.6 / 16.1
     - 16.5 / 16.1
     - 16.8 / 16.3
     - 16.9 / 16.4
   * - No GNSS, 100 to 160 s
     - 45.1 / 23.2
     - 18.7 / 16.9
     - 18.4 / 16.8
     - 35.9 / 22.8

RI with reset gives the LI figures in every row. With a float32 covariance and a
double state LI keeps them; RI does not. Without GNSS to the end of the run
(100 to 200 s) there is no fix to relinearise and nothing changes (75 / 26).

A second study flies the aircraft manoeuvre of ``SyntheticTruth`` for 200 s with
a filter assembled from the generated C (trapezoidal :math:`\Phi`), 100 paired
seeds:

.. list-table::
   :header-rows: 1
   :widths: 28 18 18 18 18

   * - Aircraft manoeuvre
     - LI, reset, one pass
     - LI, reset, two passes
     - LI, no reset, one pass
     - LI, no reset, two passes
   * - 5° heading sigma
     - 18.3 / 16.3
     - 18.1 / 16.2
     - 18.2 / 16.4
     - 18.4 / 16.4
   * - 45° heading sigma
     - 74.9 / 19.3
     - 18.4 / 16.5
     - 19.9 / 16.9
     - 278 / 17.8

Hemerion's co-simulated F-16 flights at 250 Hz (cases 11, 13.1, 13.3 and 13.4, 20
seeds each, ``EkfReplay`` with ``--baro-sigma 0.34 --init-gyro-bias-sigma 1e-3
--init-accel-bias-sigma 0.02``) give a navigation-core NEES of 0.93 to 1.00 per
state. LI and RI agree within 0.2 % in every flight, against up to 12 % with one
pass and no reset. The corrections are small there, so the accuracy is the same
either way. In Hemerion's own Monte Carlo (ten paired seeds) the default filter flies like the
earlier one with GNSS, and has a fifth of its tilt error without (case 12).

* **The reset and the second pass belong together.** With one pass and no reset
  LI looks best in the hard cases because two errors nearly cancel. Correcting
  one of them alone makes it worse, whichever it is.
* **Two passes are enough.** On the outage row, a prototype with 24 seeds gave
  21.5, 15.9, 15.9 and 15.9 for one, two, three and five passes.

``tests/Estimation/test_RelinearisedUpdate.cpp`` checks the update itself: after a
fix 570 m away one pass ends 23 m from it, two end within its 1.5 m.

Alternatives and consequences
-----------------------------

* **Iterate to convergence.** An unbounded or long loop on the target, for a
  third pass that changes nothing measurable.
* **Relinearise only when the correction is large.** Saves work in ordinary
  steps but not in the worst one, and adds a threshold to justify.
* **Leave out the reset instead.** Consistent on the outage row by cancellation,
  not by construction.
* Each GNSS update costs one more evaluation of the measurement function,
  ``retract`` and ``covariance_reset``, and a 3×3 solve; not a second covariance
  update.
* The default hash changes, so Hemerion regenerates.

Limits
------

The cases with large corrections are one rocket trajectory and one aircraft
manoeuvre, with sensors that match the filter's noise model. A fix that is wrong is relinearised as faithfully as a
right one: rejecting it is the gate's job.
