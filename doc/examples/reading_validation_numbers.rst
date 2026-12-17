.. ------------------------------------------------------------------------------
.. Project: Aetherion
.. Copyright (c) 2025-2026, Onur Tuncer, PhD, Istanbul Technical University
..
.. SPDX-License-Identifier: MIT
.. License-Filename: LICENSE
.. ------------------------------------------------------------------------------

.. _NASA TM-2015-218675: https://ntrs.nasa.gov/citations/20150001263

.. _reference_run_spread:

How to read the validation numbers
===================================

`NASA TM-2015-218675`_ publishes **several independent reference runs per
scenario** — up to six, produced by different simulation frameworks — and those
runs do not agree with each other.  A single "error against the reference"
figure therefore says as much about which run was picked as about the code
under test.

The table below gives, for each scenario, the maximum absolute MSL-altitude
deviation of Aetherion from the *closest* NASA run, next to the maximum spread
among the NASA runs themselves over the same interval.  Cases 1–10 run for
30 s at :math:`\Delta t = 0.002\ \text{s}`; cases 11–16 for 180 s at
:math:`\Delta t = 0.01\ \text{s}`.

.. list-table::
   :header-rows: 1
   :widths: 8 40 12 20 20

   * - Case
     - Scenario
     - T [s]
     - Aetherion [m]
     - NASA spread [m]
   * - 1
     - Dragless sphere
     - 30
     - 2.0 × 10⁻⁵
     - 7.1 × 10⁻⁴
   * - 2
     - Tumbling brick, undamped
     - 30
     - 2.0 × 10⁻⁵
     - 7.1 × 10⁻⁴
   * - 3
     - Tumbling brick, damped
     - 30
     - 2.0 × 10⁻⁵
     - 3.6 × 10⁻⁴
   * - 6
     - Sphere with drag
     - 30
     - 1.2 × 10⁻⁵
     - 0.273
   * - 7
     - Dropped sphere, steady wind
     - 30
     - 1.8 × 10⁻⁵
     - 0.273
   * - 8
     - Dropped sphere, 2-D wind shear
     - 30
     - 5.4 × 10⁻⁵
     - 0.273
   * - 9
     - Eastward cannonball
     - 30
     - 4.0 × 10⁻⁴
     - 1.30
   * - 10
     - Northward cannonball
     - 30
     - 1.8 × 10⁻⁴
     - 1.30
   * - 11
     - F-16 subsonic trim
     - 180
     - 0.019
     - 13.7
   * - 12
     - F-16 supersonic trim
     - 180
     - 0.137
     - 140
   * - 13.1
     - F-16 altitude change
     - 180
     - 0.105
     - 0.316
   * - 13.2
     - F-16 airspeed change
     - 180
     - 0.073
     - 1.21
   * - 13.3
     - F-16 heading change
     - 180
     - 0.115
     - 0.288
   * - 13.4
     - F-16 lateral side step
     - 180
     - 0.118
     - 0.295
   * - 15
     - F-16 polar circumnavigation
     - 180
     - 0.031
     - 0.430
   * - 16
     - F-16 equatorial circuit
     - 180
     - 0.038
     - 0.293

The F-16 rows compare over the interval all reference runs share — 180 s for
cases 11, 12, 15 and 16, but only 20, 20, 30 and 60 s for cases 13.1–13.4,
where one of the runs stops early.

For the two open-loop trim checks the NASA spread is not a disagreement about
dynamics.  One of the three reference runs (simulation 02) does not start from
a trim and drifts 13.7 m and 140 m off altitude; the other two agree with each
other to 0.05 m and 0.3 m, and Aetherion with them to 0.02 m and 0.14 m.  Up to
release 0.14.1 Aetherion's own trim was out of equilibrium in the same way, and
these two rows read 13.2 m and 97.5 m — inside the envelope, but only because
the envelope was that wide.  See :ref:`trim_rotating_earth`.

Aetherion lies inside the reference envelope in every case.  For the ballistic
cases 6–10, where the NASA runs disagree among themselves by 0.27–1.3 m,
Aetherion tracks the closest run to about 10⁻⁵ m — so the residual
disagreement is dominated by differences between the reference implementations,
not by Aetherion.

Two reporting conventions apply throughout:

* Errors are **maxima over the trajectory**, not endpoint values.
* :math:`t = 0` is **excluded**.  The NASA files record true airspeed as
  identically zero at release in the wind cases, whereas Aetherion reports the
  air-relative speed, which is non-zero in a crosswind.  Including that sample
  injects a spurious ~20 m/s into the maximum without saying anything about the
  dynamics.

.. note::

   These figures were re-measured after the RKMK trivialisation fix described
   in :ref:`rkmk-product-manifolds` (the :math:`\dexp^{-1}` stage correction is
   evaluated at :math:`-\eta_i`, not :math:`+\eta_i`).  Before that fix both
   integrators were effectively second order, and the scenario-1 altitude
   deviation was four orders of magnitude larger.

   Every per-scenario figure on this page has now been regenerated post-fix.
   Scenarios 1--10 are produced by
   :file:`scripts/regenerate_atmos_figures.py`, the F-16 cases by
   :file:`scripts/plot_f16_s*_nasa.py`, and the two-stage rocket by
   :file:`scripts/plot_atmos17_scenario17.py`.

   The per-scenario figures compare against ``Atmos_XX_sim_01``, whereas the
   summary table above quotes the deviation from the *closest* reference run
   and the spread among all of them.  The two therefore differ by design, and
   each figure caption gives both numbers so the comparison being made is
   never ambiguous.
