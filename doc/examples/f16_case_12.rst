.. ------------------------------------------------------------------------------
.. Project: Aetherion
.. Copyright (c) 2025-2026, Onur Tuncer, PhD, Istanbul Technical University
..
.. SPDX-License-Identifier: MIT
.. License-Filename: LICENSE
.. ------------------------------------------------------------------------------

.. _NASA TM-2015-218675: https://ntrs.nasa.gov/citations/20150001263

.. _f16-case-12:

F-16 Supersonic Trim Check (NASA TM-2015-218675 Atmospheric Check-Case 12)
===========================================================================

Scenario Overview
-----------------

Check-Case 12 is the supersonic analogue of Check-Case 11.  The same F-16
vehicle flies steady straight-and-level flight, but at **Mach ≈ 2.01** and
**30 013 ft** altitude instead of the subsonic condition.  As in Case 11,
the simulation is **open-loop**: control surfaces and throttle are held fixed
at the trim values for the entire 200 s run; no autopilot or SAS is active.

Key aerodynamic differences from Case 11:

* At supersonic speed, wave drag dominates.  The required throttle rises from
  13.9 % (subsonic) to **56.9 %** to overcome the much higher drag.
* The trim angle of attack is **−0.742°** (slightly nose-down) rather than
  +2.639° (nose-up), because supersonic lift is generated more efficiently at
  a lower α.
* The trim elevator deflection is **−1.528°** (smaller than the subsonic
  −3.233°) due to the different moment balance at Mach 2.
* The rotating-Earth relief is three times larger than in Case 11 — 1.34 % of
  the weight, 275 lbf — because both the Eötvös and the path-curvature terms
  grow with speed.  See :ref:`trim_rotating_earth`.

The reused class is ``F16SteadyFlightSimulator``; the only differences from
Case 11 are the flight-condition constants compiled into
``F16SupersonicTrim.cpp``.

Initial and Flight Conditions
-----------------------------

.. list-table::
   :header-rows: 1
   :widths: 40 30

   * - Parameter
     - Value
   * - Location
     - 36.019° N, 75.674° W (Kitty Hawk, NC)
   * - Altitude
     - 30 013 ft (9 147.96 m)
   * - Heading
     - 45° NE
   * - TAS (initial)
     - ≈ 2 000 ft/s  (1 184.96 KTAS)
   * - v\ :sub:`N` = v\ :sub:`E`
     - 1 414.2 ft/s = 430.9 m/s
   * - v\ :sub:`D`
     - 0 ft/s
   * - Body rates
     - all zero (trim)
   * - Simulation duration
     - 200 s

Trim Result
-----------

.. list-table::
   :header-rows: 1
   :widths: 30 25 25

   * - Quantity
     - Aetherion
     - NASA ref
   * - Mach (trim)
     - 2.0104
     - 2.01045
   * - α (trim)
     - −0.7415°
     - −0.7416° (sims 04 and 05; sim 02: −0.7366°)
   * - δ\ :sub:`e` (trim)
     - −1.528°
     - n/a (not tabulated in CSV)
   * - Throttle (trim)
     - 91.06 %
     - n/a
   * - Thrust (trim)
     - 54 084 N  (12 159 lbf)
     - n/a
   * - Speed of sound
     - 303.11 m/s  (994.44 ft/s)
     - 994.79 ft/s

The trim solution agrees with NASA simulations 04 and 05 within 0.0001°.

The engine tables in ``F16_prop.dml`` stop at Mach 1.0, with
``extrapolate="neither"``: at Mach 2.01 the thrust is that of Mach 1.0 at the
same altitude and throttle.  The thrust needed is the same either way (it
balances the drag), so α, δ\ :sub:`e` and the trajectory barely move, but the
throttle that delivers it does: 91.06 %.  Before release 0.18.0 the tables were
extrapolated linearly to Mach 2 and the trim throttle came out at 56.89 %, on
thrust the deck does not define.

Step-Size Convergence
---------------------

Unlike the closed-loop scenarios (13.1–13.4), the supersonic trim is an
**open-loop** problem with no stiff controller gains.  The Radau IIA implicit
integrator converges to the same trajectory for all tested step sizes:

.. list-table::
   :header-rows: 1
   :widths: 10 18 15 12 12

   * - dt [s]
     - alt @ 200 s [ft]
     - Δalt [ft]
     - Mach
     - pitch [°]
   * - **0.10**
     - **30 012.4**
     - **−0.6** ✓
     - **2.010439**
     - **−0.742**
   * - 0.05
     - 30 012.4
     - −0.6 ✓
     - 2.010439
     - −0.742
   * - 0.02
     - 30 012.4
     - −0.6 ✓
     - 2.010439
     - −0.742

dt = 0.1 s is recommended for Case 12 (10× faster than the closed-loop cases,
no accuracy penalty).

Recommended Run Command
-----------------------

.. code-block:: bash

   F16SupersonicTrim --endTime 200 --timeStep 0.1 \
                     --outputFileName f16_s12_sim.csv

The reference CSVs ``Atmos_12_sim_02/04/05.csv`` and the plot script
``plot_f16_s12_nasa.py`` are copied to the build directory post-build.

Validation Results at t = 200 s
-------------------------------

.. list-table::
   :header-rows: 1
   :widths: 30 22 22

   * - Quantity
     - Aetherion
     - NASA sim 02
   * - Altitude
     - 30 012.4 ft (9 147.8 m)
     - 30 256.9 ft (9 222.1 m)
   * - Δ altitude
     - −0.6 ft
     - +243.9 ft
   * - TAS
     - 609.59 m/s  (1 185.0 KTAS)
     - 610.28 m/s  (1 186.3 KTAS)
   * - Mach
     - 2.010439
     - 2.014849
   * - Pitch θ
     - −0.742°
     - −0.616°
   * - Roll φ
     - −0.177°
     - −0.559°
   * - Yaw ψ
     - 46.248°
     - 45.657°

.. note::

   Simulation 02 is the only NASA reference that runs to 200 s, and it is not
   in trim: it climbs 244 ft, peaking 459 ft high on the way.  Aetherion holds
   the trim altitude to 0.6 ft over the same 200 s, as NASA simulations 04 and
   05 do over their 180 s (0.9 ft and 0.1 ft).  Up to release 0.14.1 Aetherion
   climbed 505 ft here; see :ref:`trim_rotating_earth`.  Against simulation 05 at
   t = 180 s: yaw 46.143° vs 46.172°, roll −0.165° vs −0.149°, pitch
   −0.7417° vs −0.7417°.  The figures below plot against simulation 05.


Validation Figures
------------------

.. figure:: /_static/f16_s12/fig_overview.png
   :width: 100%
   :alt: Case 12 simulation overview

   Case 12 simulation overview.
   Aetherion (blue dashed) vs NASA Atmos_12_sim_05 (red).

.. figure:: /_static/f16_s12/fig_flight_envelope.png
   :width: 100%
   :alt: Case 12 flight envelope (altitude, TAS, Mach)

   Case 12 flight envelope — altitude, TAS, Mach.
   Aetherion (blue dashed) vs NASA Atmos_12_sim_05 (red).

.. figure:: /_static/f16_s12/fig_attitude.png
   :width: 100%
   :alt: Case 12 Euler attitude angles

   Case 12 Euler attitude angles — pitch, roll, yaw.
   Aetherion (blue dashed) vs NASA Atmos_12_sim_05 (red).

.. figure:: /_static/f16_s12/fig_body_rates.png
   :width: 100%
   :alt: Case 12 body angular rates

   Case 12 body angular rates — roll, pitch, yaw rates.
   Aetherion (blue dashed) vs NASA Atmos_12_sim_05 (red).

.. figure:: /_static/f16_s12/fig_position.png
   :width: 100%
   :alt: Case 12 geodetic position

   Case 12 geodetic position — altitude, latitude, longitude.
   Aetherion (blue dashed) vs NASA Atmos_12_sim_05 (red).

.. figure:: /_static/f16_s12/fig_ned_velocity.png
   :width: 100%
   :alt: Case 12 NED velocity components

   Case 12 NED velocity components — North, East, Down.
   Aetherion (blue dashed) vs NASA Atmos_12_sim_05 (red).

.. figure:: /_static/f16_s12/fig_aero_forces.png
   :width: 100%
   :alt: Case 12 aerodynamic body forces

   Case 12 aerodynamic body forces — X, Y, Z.
   Aetherion (blue dashed) vs NASA Atmos_12_sim_05 (red).

.. figure:: /_static/f16_s12/fig_aero_moments.png
   :width: 100%
   :alt: Case 12 aerodynamic body moments

   Case 12 aerodynamic body moments — L, M, N.
   Aetherion (blue dashed) vs NASA Atmos_12_sim_05 (red).

.. figure:: /_static/f16_s12/fig_atmosphere.png
   :width: 100%
   :alt: Case 12 atmosphere

   Case 12 atmosphere — temperature, density, pressure.
   Aetherion (blue dashed) vs NASA Atmos_12_sim_05 (red).
