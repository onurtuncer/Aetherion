.. ------------------------------------------------------------------------------
.. Project: Aetherion
.. Copyright (c) 2025-2026, Onur Tuncer, PhD, Istanbul Technical University
..
.. SPDX-License-Identifier: MIT
.. License-Filename: LICENSE
.. ------------------------------------------------------------------------------

.. _NASA TM-2015-218675: https://ntrs.nasa.gov/citations/20150001263

.. _f16-scenario-13p3:

F-16 Subsonic Heading Change (NASA TM-2015-218675 Atmospheric Scenario 13.3)
=============================================================================

Scenario overview
-----------------

Starting from the same Kitty Hawk trim as Scenario 11, the F-16 executes
a closed-loop **+15° course step** (45° → 60° NE) driven by the NASA LQR SAS
and heading-hold autopilot defined in ``F16_control.dml``.

The same two-loop GNC architecture and ``F16AltitudeChangeSimulator`` class are
reused unchanged.  Only the autopilot commands differ:

* **Altitude command** — hold 10 013 ft.
* **Airspeed command** — hold trim KEAS (computed from US1976 atmosphere at
  the trim altitude so that ``deltaVequiv ≈ 0`` at t = 0).
* **Heading command** — step from 45° to **60°** applied at **t = 15 s**
  (NASA TM-2015-218675 Check-case 13.3: "At t = +15.0 sec, a 15° change in
  commanded heading to the right was made").  Before t = 15 s the controller
  holds the trim heading of 45°.

The DML heading autopilot estimates the track angle as
``chiEst = beta + psi`` and computes
``phi_cmd = −10 × (chiEst − chiCmd)``.
Applying the 15° step at t = 0 would immediately command
``phi_cmd = +150°``, causing a violent initial roll that does not match the
NASA reference.  The ``chiStepTime_s`` field in ``F16AltitudeChangeCmds``
enforces the correct t = 15 s timing.

The heading channel is driven by the lateral-directional LQR: a bank-angle
command proportional to the course error causes the aircraft to roll into a
coordinated turn and track the new heading.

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
   * - Heading (initial, held until t = 15 s)
     - 45° NE
   * - Heading command (baseChiCmd)
     - 60° (+15° step at t = 15 s)
   * - TAS (trim)
     - 335.15 KTAS (172.4 m/s)
   * - KEAS command
     - computed from US1976 atmosphere at trim altitude (≈ 287.98 kt)
   * - Mach (trim)
     - 0.525
   * - Simulation duration
     - 30 s

Recommended run command
-----------------------

.. code-block:: bash

   F16HeadingChange --endTime 30 --timeStep 0.02 \
                    --outputFileName f16_s13p3_sim.csv

The reference CSVs ``Atmos_13p3_sim_02/04/05.csv`` and the plot script
``plot_f16_s13p3_nasa.py`` are copied to the build directory post-build.

Validation results at t = 30 s (dt = 0.02 s, chi step at t = 15 s)
------------------------------------------------------------------

.. list-table::
   :header-rows: 1
   :widths: 30 22 22

   * - Quantity
     - Aetherion
     - NASA sim 05
   * - Altitude
     - 10 013.6 ft (3 052.1 m)
     - 10 013.3 ft (3 052.0 m)
   * - TAS
     - 172.42 m/s (335.16 kt)
     - 172.42 m/s (335.16 kt)
   * - Mach
     - 0.525075
     - 0.525070
   * - Yaw ψ
     - 59.92°
     - 59.92°
   * - Pitch θ
     - 2.627°
     - 2.627°
   * - Roll φ
     - +0.82°
     - +0.79°

The final yaw agrees to within **0.003°** of simulation 05, and altitude to
0.7 ft throughout.  The peak errors — yaw ±2.5°, roll ±4.1° — last 0.6 s:
the aircraft rolls into the turn at over 100 °/s, and the two zero-order-hold
controllers sample the step at different instants.  Against simulation 02 the
same roll peak is 14°.

Validation figures
------------------

.. figure:: /_static/f16_s13p3/fig_overview.png
   :width: 100%
   :alt: Case 13.3 simulation overview

   Scenario 13.3 simulation overview.
   Aetherion (blue dashed) vs NASA Atmos_13p3_sim_05 (red).

.. figure:: /_static/f16_s13p3/fig_heading.png
   :width: 100%
   :alt: Case 13.3 heading response

   Scenario 13.3 heading (yaw) response — commanded 60° (amber dotted),
   Aetherion (blue dashed), NASA ref (red).  Both settle to ≈ 59.9° at t = 30 s
   (Aetherion 59.92°, NASA ref 59.94°).

.. figure:: /_static/f16_s13p3/fig_flight_envelope.png
   :width: 100%
   :alt: Case 13.3 flight envelope (altitude, TAS, Mach)

   Scenario 13.3 flight envelope — altitude, TAS, Mach.
   Aetherion (blue dashed) vs NASA Atmos_13p3_sim_05 (red).

.. figure:: /_static/f16_s13p3/fig_attitude.png
   :width: 100%
   :alt: Case 13.3 Euler attitude angles

   Scenario 13.3 Euler attitude angles — pitch, roll, yaw.
   Aetherion (blue dashed) vs NASA Atmos_13p3_sim_05 (red).

.. figure:: /_static/f16_s13p3/fig_body_rates.png
   :width: 100%
   :alt: Case 13.3 body angular rates

   Scenario 13.3 body angular rates — roll, pitch, yaw rates.
   Aetherion (blue dashed) vs NASA Atmos_13p3_sim_05 (red).

.. figure:: /_static/f16_s13p3/fig_position.png
   :width: 100%
   :alt: Case 13.3 geodetic position

   Scenario 13.3 geodetic position — altitude, latitude, longitude.
   Aetherion (blue dashed) vs NASA Atmos_13p3_sim_05 (red).

.. figure:: /_static/f16_s13p3/fig_ned_velocity.png
   :width: 100%
   :alt: Case 13.3 NED velocity components

   Scenario 13.3 NED velocity components — North, East, Down.
   Aetherion (blue dashed) vs NASA Atmos_13p3_sim_05 (red).

.. figure:: /_static/f16_s13p3/fig_aero_forces.png
   :width: 100%
   :alt: Case 13.3 aerodynamic body forces

   Scenario 13.3 aerodynamic body forces — X, Y, Z.
   Aetherion (blue dashed) vs NASA Atmos_13p3_sim_05 (red).

.. figure:: /_static/f16_s13p3/fig_aero_moments.png
   :width: 100%
   :alt: Case 13.3 aerodynamic body moments

   Scenario 13.3 aerodynamic body moments — L, M, N.
   Aetherion (blue dashed) vs NASA Atmos_13p3_sim_05 (red).

.. figure:: /_static/f16_s13p3/fig_atmosphere.png
   :width: 100%
   :alt: Case 13.3 atmosphere

   Scenario 13.3 atmosphere — temperature, density, pressure.
   Aetherion (blue dashed) vs NASA Atmos_13p3_sim_05 (red).
