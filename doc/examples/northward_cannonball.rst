.. ------------------------------------------------------------------------------
.. Project: Aetherion
.. Copyright (c) 2025-2026, Onur Tuncer, PhD, Istanbul Technical University
..
.. SPDX-License-Identifier: MIT
.. License-Filename: LICENSE
.. ------------------------------------------------------------------------------

.. _NASA TM-2015-218675: https://ntrs.nasa.gov/citations/20150001263

.. _example_northward_cannonball:

Northward Cannonball (NASA TM-2015-218675 Atmospheric Scenario 10)
===================================================================

**Reference:** `NASA TM-2015-218675`_,
*Atmospheric and Space Flight Vehicle Equations of Motion*,
Appendix B, Section B.1.10 — Atmospheric Simulation 10.

Identical setup to Scenario 9 but the horizontal component is directed
**northward**: initial NED velocity :math:`[+304.8,\;0,\;-304.8]\ \text{m/s}`.
Coriolis coupling causes a small westward drift (longitude ≈ −0.00012°)
that is absent in Scenario 9.

Physics Model
-------------

Identical to Scenarios 6 and 9 — reuses ``SphereWithAtmosphericDragSimulator``.

Initial Conditions
------------------

.. list-table::
   :header-rows: 1
   :widths: 35 30 35

   * - Parameter
     - Value
     - Notes
   * - Altitude (MSL)
     - 0.0 m (sea level)
     - Fired from ground level
   * - NED velocity (N, E, D)
     - [+304.8, 0, −304.8] m/s
     - = 1 000 ft/s northward + 1 000 ft/s upward
   * - Mass, inertia, CD, S
     - Same as Scenario 6
     - 14.594 kg, CD = 0.1, S = 0.018241 m²

Building and Running
--------------------

.. code-block:: bash

   cmake --build build --target NorthwardCannonball

   ./build/NorthwardCannonball \
       --inputFileName  nasa_2015_scenario10_northward_cannonball.json \
       --outputFileName atmos_10_output.csv                            \
       --startTime      0.0                                            \
       --endTime        30.0                                           \
       --timeStep       0.002                                          \
       --writeInterval  50

Validation Results
------------------

.. list-table::
   :header-rows: 1
   :widths: 10 18 18 14 18 18

   * - :math:`t` [s]
     - Alt\ :sub:`ref` [m]
     - Alt\ :sub:`sim` [m]
     - :math:`\Delta` alt [m]
     - TAS\ :sub:`ref` [m/s]
     - TAS\ :sub:`sim` [m/s]
   * - 0
     - 0.000
     - 0.000
     - 0.000
     - 431.052
     - 431.052
   * - 5
     - 1 300.837
     - 1 300.928
     - +0.091
     - 344.446
     - 344.488
   * - 10
     - 2 224.882
     - 2 225.170
     - +0.288
     - 284.021
     - 284.081
   * - 15
     - 2 836.156
     - 2 836.682
     - +0.526
     - 240.857
     - 240.927
   * - 20
     - 3 169.648
     - 3 170.423
     - +0.775
     - 212.073
     - 212.135
   * - 25
     - 3 246.549
     - 3 247.572
     - +1.023
     - 196.955
     - 197.010
   * - 30
     - **3 081.729**
     - **3 082.993**
     - **+1.264**
     - **194.646**
     - **194.690**

As in Scenario 9, the +1.26 m residual at t = 30 s reflects the disagreement
between NASA sim_01 and the other reference runs: against the *closest* NASA
run (sim_04) the maximum altitude deviation is **1.8 × 10⁻⁴ m**, while the
NASA runs disagree among themselves by up to **1.30 m** over the same
interval (see :ref:`reference_run_spread`).

Comparison Plots
----------------

.. figure:: /_static/atmos10/overview_dashboard.png
   :alt: Overview comparison dashboard — all columns
   :align: center
   :width: 100%

   Aetherion vs. `NASA TM-2015-218675`_ reference over the 30-second
   northward cannonball ballistic arc.

.. figure:: /_static/atmos10/altitudeMsl_m.png
   :alt: Altitude MSL comparison
   :align: center
   :width: 85%

   Altitude vs. ``Atmos_10_sim_01``: max absolute error 1.26 m; 1.8 x 10⁻⁴ m
   against the closest reference run, ``Atmos_10_sim_04``.  As for Scenario 9,
   the reference runs span 1.30 m among themselves.

.. figure:: /_static/atmos10/trueAirspeed_m_s.png
   :alt: True airspeed comparison
   :align: center
   :width: 85%

.. figure:: /_static/atmos10/feVelocity_m_s_X.png
   :alt: Northward velocity comparison
   :align: center
   :width: 85%

.. figure:: /_static/atmos10/dynamicPressure_Pa.png
   :alt: Dynamic pressure comparison
   :align: center
   :width: 85%
