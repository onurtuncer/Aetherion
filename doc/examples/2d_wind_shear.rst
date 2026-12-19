.. ------------------------------------------------------------------------------
.. Project: Aetherion
.. Copyright (c) 2025-2026, Onur Tuncer, PhD, Istanbul Technical University
..
.. SPDX-License-Identifier: MIT
.. License-Filename: LICENSE
.. ------------------------------------------------------------------------------

.. _NASA TM-2015-218675: https://ntrs.nasa.gov/citations/20150001263

.. _example_2d_wind_shear:

Dropped Sphere, 2D Wind Shear (NASA TM-2015-218675 Atmospheric Scenario 8)
===========================================================================

**Reference:** `NASA TM-2015-218675`_,
*Atmospheric and Space Flight Vehicle Equations of Motion*,
Appendix B, Section B.1.8 — Atmospheric Simulation 08.

Same sphere as Scenario 6 (CD = 0.1) dropped from 9 144 m into a
**linearly varying altitude wind shear** specified in the NASA TM as:

   *"V_wind = (0.003h − 20) ft/s from west; h is height MSL in ft."*

Converting to SI:

.. math::

   v_E(h) = 0.003\,h_\text{m} - 6.096 \text{ m/s},

where :math:`h_\text{m}` is the altitude above mean sea level in metres.
The wind is 70 ft/s (21.336 m/s) **eastward** at 30 000 ft (9 144 m),
zero at 6 667 ft (2 032 m), and 20 ft/s **westward** at sea level.
Even before the sphere starts falling the non-zero wind creates a TAS of
21.336 m/s and an eastward drag force.

Physics Model
-------------

.. code-block:: cpp

   using DroppedSphere2DWindShearVF = RigidBody::VectorField<
       FlightDynamics::J2GravityPolicy,
       FlightDynamics::WindAwareDragPolicy<LinearWindShear>,
       FlightDynamics::ZeroPropulsionPolicy,
       FlightDynamics::ConstantMassPolicy
   >;

The ``LinearWindShear`` model and the general ``WindAwareDragPolicy`` are
described in detail in :ref:`aero_wind_policies`.

Initial Conditions
------------------

Identical to :ref:`example_steady_wind` (Scenario 7) except for the wind model.
Configuration read from
:file:`data/Atmos_08_DroppedSphere2DWindShear/nasa_2015_scenario8_dropped_sphere_2d_wind_shear.json`.

Key wind parameters (``windShear`` JSON section):

.. list-table::
   :header-rows: 1
   :widths: 35 25 40

   * - Parameter
     - Value
     - Notes
   * - East wind gradient
     - 0.003 m/s per m
     - = 0.003 ft/s per ft (exact from NASA TM)
   * - East wind intercept (h = 0)
     - −6.096 m/s
     - = −20 ft/s (westward at sea level)
   * - v_E at h = 9 144 m
     - 0.003 × 9144 − 6.096 = **21.336 m/s**
     - Matches initial TAS in reference ✓
   * - Zero crossing
     - h = 6.096 / 0.003 = **2 032 m** (6 667 ft)
     - Wind reversal altitude
   * - North wind
     - 0.0 m/s
     - East-only shear

Building and Running
--------------------

.. code-block:: bash

   cmake --build build --target DroppedSphere2DWindShear

   ./build/DroppedSphere2DWindShear \
       --inputFileName  nasa_2015_scenario8_dropped_sphere_2d_wind_shear.json \
       --outputFileName atmos_08_output.csv                                   \
       --startTime      0.0                                                   \
       --endTime        30.0                                                  \
       --timeStep       0.002                                                 \
       --writeInterval  50

Validation Results
------------------

.. list-table::
   :header-rows: 1
   :widths: 8 15 15 10 14 14 10

   * - :math:`t` [s]
     - Alt\ :sub:`ref` [m]
     - Alt\ :sub:`sim` [m]
     - :math:`\Delta` alt [m]
     - TAS\ :sub:`ref` [m/s]
     - TAS\ :sub:`sim` [m/s]
     - :math:`\Delta` TAS
   * - 0
     - 9 144.000
     - 9 144.000
     - 0.000
     - 21.336
     - 21.336
     - 0.000
   * - 5
     - 9 022.292
     - 9 022.292
     - +0.000
     - 52.905
     - 52.904
     - −0.001
   * - 10
     - 8 658.937
     - 8 658.939
     - +0.002
     - 98.488
     - 98.487
     - −0.001
   * - 15
     - 8 059.325
     - 8 059.323
     - −0.002
     - 144.023
     - 144.024
     - +0.001
   * - 20
     - 7 233.060
     - 7 233.050
     - −0.011
     - 187.569
     - 187.573
     - +0.004
   * - 25
     - 6 194.871
     - 6 194.835
     - −0.036
     - 227.792
     - 227.800
     - +0.008
   * - 30
     - **4 965.582**
     - **4 965.496**
     - **−0.086**
     - **263.313**
     - **263.326**
     - **+0.013**

The residual against sim_01 stays below 0.09 m over the whole trajectory;
against the *closest* NASA run (sim_04) the maximum altitude deviation is
**5.4 × 10⁻⁵ m**, far inside the 0.27 m spread among the NASA references
themselves (see :ref:`reference_run_spread`).
The wind formula is the exact NASA specification:
:math:`v_E(h) = 0.003\,h_\text{m} - 6.096` m/s (linear, not a power law).

Comparison Plots
----------------

.. figure:: /_static/atmos08/overview_dashboard.png
   :alt: Overview comparison dashboard — all columns
   :align: center
   :width: 100%

   Aetherion vs. `NASA TM-2015-218675`_ reference over the 30-second
   dropped-sphere-in-shear-wind trajectory.

**Altitude** and **true airspeed** — airspeed starts at the wind speed
(21.336 m/s) and grows as the sphere falls.  Altitude vs.
``Atmos_08_sim_01``: max absolute error 8.6 x 10⁻² m; 5.4 x 10⁻⁵ m against the
closest reference run, ``Atmos_08_sim_04``:

.. figure:: /_static/atmos08/altitudeMsl_m.png
   :alt: Altitude MSL comparison
   :align: center
   :width: 85%

.. figure:: /_static/atmos08/trueAirspeed_m_s.png
   :alt: True airspeed comparison
   :align: center
   :width: 85%

**Eastward drift** — wind pushes sphere eastward; grows as TAS increases:

.. figure:: /_static/atmos08/feVelocity_m_s_Y.png
   :alt: Eastward velocity comparison
   :align: center
   :width: 85%

**Dynamic pressure** and **Mach number**:

.. figure:: /_static/atmos08/dynamicPressure_Pa.png
   :alt: Dynamic pressure comparison
   :align: center
   :width: 85%

.. figure:: /_static/atmos08/mach.png
   :alt: Mach number comparison
   :align: center
   :width: 85%
