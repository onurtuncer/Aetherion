.. ------------------------------------------------------------------------------
.. Project: Aetherion
.. Copyright (c) 2025-2026, Onur Tuncer, PhD, Istanbul Technical University
..
.. SPDX-License-Identifier: MIT
.. License-Filename: LICENSE
.. ------------------------------------------------------------------------------

.. _NASA TM-2015-218675: https://ntrs.nasa.gov/citations/20150001263

.. _example_eastward_cannonball:

Eastward Cannonball (NASA TM-2015-218675 Atmospheric Scenario 9)
=================================================================

**Reference:** `NASA TM-2015-218675`_,
*Atmospheric and Space Flight Vehicle Equations of Motion*,
Appendix B, Section B.1.9 — Atmospheric Simulation 09.

The same sphere as Scenario 6 (CD = 0.1) is fired from sea level (altitude = 0 m)
at 45° into the east-upward quadrant: initial NED velocity
:math:`[0,\;+304.8,\;-304.8]\ \text{m/s}` (1 000 ft/s each component).
J₂ gravity and atmosphere-relative drag act throughout the 30-second
ballistic arc; the sphere reaches apogee near t ≈ 26 s then begins to descend.

Physics Model
-------------

Identical to :ref:`example_sphere_with_drag` — reuses
``SphereWithAtmosphericDragSimulator`` directly with Scenario 9 initial
conditions.  No new VF or Simulator type is introduced.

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
     - [0, +304.8, −304.8] m/s
     - = 1 000 ft/s eastward + 1 000 ft/s upward
   * - Mass, inertia, CD, S
     - Same as Scenario 6
     - 14.594 kg, CD = 0.1, S = 0.018241 m²

Building and Running
--------------------

.. code-block:: bash

   cmake --build build --target EastwardCannonball

   ./build/EastwardCannonball \
       --inputFileName  nasa_2015_scenario9_eastward_cannonball.json \
       --outputFileName atmos_09_output.csv                          \
       --startTime      0.0                                          \
       --endTime        30.0                                         \
       --timeStep       0.002                                        \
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
     - 1 301.341
     - 1 301.433
     - +0.091
     - 344.434
     - 344.477
   * - 10
     - 2 226.765
     - 2 227.054
     - +0.288
     - 283.972
     - 284.032
   * - 15
     - 2 840.163
     - 2 840.689
     - +0.526
     - 240.739
     - 240.809
   * - 20
     - 3 176.445
     - 3 177.221
     - +0.776
     - 211.852
     - 211.914
   * - 25
     - 3 256.731
     - 3 257.756
     - +1.025
     - 196.608
     - 196.664
   * - 30
     - **3 095.803**
     - **3 097.070**
     - **+1.267**
     - **194.179**
     - **194.223**

The +1.27 m residual at t = 30 s is the disagreement between NASA sim_01 and
the other reference runs, not an integration error: against the *closest*
NASA run (sim_04) the maximum altitude deviation is **4.0 × 10⁻⁴ m**, while
the NASA runs disagree among themselves by up to **1.30 m** over the same
interval (see :ref:`reference_run_spread`).

Comparison Plots
----------------

.. figure:: /_static/atmos09/overview_dashboard.png
   :alt: Overview comparison dashboard — all columns
   :align: center
   :width: 100%

   Aetherion vs. `NASA TM-2015-218675`_ reference over the 30-second
   eastward cannonball ballistic arc.

.. figure:: /_static/atmos09/altitudeMsl_m.png
   :alt: Altitude MSL comparison
   :align: center
   :width: 85%

   Altitude vs. ``Atmos_09_sim_01``: max absolute error 1.27 m; 4.0 x 10⁻⁴ m
   against the closest reference run, ``Atmos_09_sim_04``.  The reference runs
   themselves span 1.30 m over this arc, so the deviation from any one of them
   is smaller than their mutual disagreement.

.. figure:: /_static/atmos09/trueAirspeed_m_s.png
   :alt: True airspeed comparison
   :align: center
   :width: 85%

.. figure:: /_static/atmos09/feVelocity_m_s_Z.png
   :alt: Downward velocity comparison
   :align: center
   :width: 85%

.. figure:: /_static/atmos09/dynamicPressure_Pa.png
   :alt: Dynamic pressure comparison
   :align: center
   :width: 85%
