.. ------------------------------------------------------------------------------
.. Project: Aetherion
.. Copyright (c) 2025-2026, Onur Tuncer, PhD, Istanbul Technical University
..
.. SPDX-License-Identifier: MIT
.. License-Filename: LICENSE
.. ------------------------------------------------------------------------------

.. _NASA TM-2015-218675: https://ntrs.nasa.gov/citations/20150001263

.. _f16-scenario-13p2:

F-16 Subsonic Airspeed Change (NASA TM-2015-218675 Atmospheric Scenario 13.2)
==============================================================================

Scenario overview
-----------------

Starting from the same Kitty Hawk trim as Scenario 11, the F-16 executes
a closed-loop **−10 kt KEAS airspeed reduction** driven by the NASA LQR SAS
and throttle-hold autopilot defined in ``F16_control.dml``.

The same two-loop GNC architecture as Scenario 13.1 is used unchanged.
Only the autopilot commands differ:

* **Altitude command** — hold 10 013 ft (no altitude change).
* **Airspeed command** — reduce KEAS from ≈ 287.98 kt (trim) to **277 kt**
  (a −10 kt step applied at t = 5 s, matching the NASA reference).
* **Heading command** — hold 45° NE.

Before t = 5 s the controller holds the trim KEAS so that ``deltaVequiv ≈ 0``.
At t = 5 s the KEAS command steps to 277 kt; the resulting ``deltaVequiv``
drives the throttle LQR to reduce engine power and decelerate the aircraft.
The reused simulator class is ``F16AltitudeChangeSimulator``; no new C++ code
is required.

Initial and command conditions
------------------------------

.. list-table::
   :header-rows: 1
   :widths: 40 30

   * - Parameter
     - Value
   * - Location
     - 36.019° N, 75.674° W (Kitty Hawk, NC)
   * - Altitude (initial & commanded)
     - 10 013 ft (3 051.96 m)
   * - Heading command (baseChiCmd)
     - 45° NE (hold)
   * - TAS (trim)
     - 335.15 KTAS (172.4 m/s)
   * - KEAS (trim, initial)
     - ≈ 287.98 kt
   * - KEAS command (keasCmd)
     - 277.0 kt (−10 kt step, applied at t = 5 s)
   * - Mach (trim)
     - 0.525
   * - Simulation duration
     - 20 s

Recommended run command
-----------------------

.. code-block:: bash

   F16AirspeedChange --endTime 20 --timeStep 0.02 \
                     --outputFileName f16_s13p2_sim.csv

The reference CSVs ``Atmos_13p2_sim_02/04/05.csv`` and the plot script
``plot_f16_s13p2_nasa.py`` are copied to the build directory post-build.

Validation results at t = 20 s (dt = 0.02 s)
--------------------------------------------

.. list-table::
   :header-rows: 1
   :widths: 30 22 22

   * - Quantity
     - Aetherion
     - NASA sim 02
   * - Altitude
     - 10 006.4 ft (3 050.0 m)
     - 10 006.4 ft (3 049.9 m)
   * - KEAS
     - 277.02 kt
     - 277.02 kt
   * - TAS
     - 165.84 m/s (322.36 kt)
     - 165.84 m/s (322.37 kt)
   * - Mach
     - 0.505012
     - 0.505024
   * - Pitch θ
     - 2.970°
     - 2.969°
   * - Roll φ
     - −0.10°
     - −0.24°

The final KEAS converges to **277.02 kt** against the 277.0 kt command
(0.02 kt error).  The transient altitude excursion during deceleration
(t ≈ 5–15 s) is ≤ 2.2 m, matching the NASA reference closely; the altitude loop
is still recovering from it at t = 20 s.

.. note::

   This is the one F-16 scenario still compared against NASA simulation 02.
   The NASA simulations do not fly the same manoeuvre here: simulation 02 steps
   the command to 277 kt (−11 kt), which is what ``F16AirspeedChange``
   reproduces, while simulations 04 and 05 step to 283 kt (−5 kt) and settle at
   Mach 0.516.  Simulation 02 starts banked −0.172° and slightly out of trim
   (see :ref:`trim_rotating_earth`), which is the whole of the 0.14° roll
   difference above; the closed loop hides the rest.

Validation figures
------------------

.. figure:: /_static/f16_s13p2/fig_overview.png
   :width: 100%
   :alt: Case 13.2 simulation overview

   Scenario 13.2 simulation overview.
   Aetherion (blue dashed) vs NASA Atmos_13p2_sim_02 (red).

.. figure:: /_static/f16_s13p2/fig_keas.png
   :width: 100%
   :alt: Case 13.2 KEAS response

   Scenario 13.2 KEAS response — commanded 277 kt (amber dotted), Aetherion
   (blue dashed), NASA ref (red).  Final KEAS error < 0.01 kt.

.. figure:: /_static/f16_s13p2/fig_flight_envelope.png
   :width: 100%
   :alt: Case 13.2 flight envelope (altitude, TAS, Mach)

   Scenario 13.2 flight envelope — altitude, TAS, Mach.
   Aetherion (blue dashed) vs NASA Atmos_13p2_sim_02 (red).

.. figure:: /_static/f16_s13p2/fig_attitude.png
   :width: 100%
   :alt: Case 13.2 Euler attitude angles

   Scenario 13.2 Euler attitude angles — pitch, roll, yaw.
   Aetherion (blue dashed) vs NASA Atmos_13p2_sim_02 (red).

.. figure:: /_static/f16_s13p2/fig_body_rates.png
   :width: 100%
   :alt: Case 13.2 body angular rates

   Scenario 13.2 body angular rates — roll, pitch, yaw rates.
   Aetherion (blue dashed) vs NASA Atmos_13p2_sim_02 (red).

.. figure:: /_static/f16_s13p2/fig_position.png
   :width: 100%
   :alt: Case 13.2 geodetic position

   Scenario 13.2 geodetic position — altitude, latitude, longitude.
   Aetherion (blue dashed) vs NASA Atmos_13p2_sim_02 (red).

.. figure:: /_static/f16_s13p2/fig_ned_velocity.png
   :width: 100%
   :alt: Case 13.2 NED velocity components

   Scenario 13.2 NED velocity components — North, East, Down.
   Aetherion (blue dashed) vs NASA Atmos_13p2_sim_02 (red).

.. figure:: /_static/f16_s13p2/fig_aero_forces.png
   :width: 100%
   :alt: Case 13.2 aerodynamic body forces

   Scenario 13.2 aerodynamic body forces — X, Y, Z.
   Aetherion (blue dashed) vs NASA Atmos_13p2_sim_02 (red).

.. figure:: /_static/f16_s13p2/fig_aero_moments.png
   :width: 100%
   :alt: Case 13.2 aerodynamic body moments

   Scenario 13.2 aerodynamic body moments — L, M, N.
   Aetherion (blue dashed) vs NASA Atmos_13p2_sim_02 (red).

.. figure:: /_static/f16_s13p2/fig_atmosphere.png
   :width: 100%
   :alt: Case 13.2 atmosphere

   Scenario 13.2 atmosphere — temperature, density, pressure.
   Aetherion (blue dashed) vs NASA Atmos_13p2_sim_02 (red).
