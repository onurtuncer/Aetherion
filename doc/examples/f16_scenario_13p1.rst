.. ------------------------------------------------------------------------------
.. Project: Aetherion
.. Copyright (c) 2025-2026, Onur Tuncer, PhD, Istanbul Technical University
..
.. SPDX-License-Identifier: MIT
.. License-Filename: LICENSE
.. ------------------------------------------------------------------------------

.. _NASA TM-2015-218675: https://ntrs.nasa.gov/citations/20150001263

.. _f16-scenario-13p1:

F-16 Subsonic Altitude Change (NASA TM-2015-218675 Atmospheric Scenario 13.1)
==============================================================================

Scenario overview
-----------------

Starting from the same Kitty Hawk trim as Scenario 11, the F-16 executes
a closed-loop **+100 ft altitude change** driven by the NASA LQR stability-
augmentation system (SAS) and altitude-hold autopilot defined in
``F16_control.dml``.

The control architecture is:

* **Inner loop** — Linear Quadratic Regulator (LQR) with 4-state longitudinal
  (V, α, q, θ) and 4-state lateral-directional (φ, β, p, r) gain matrices.
* **Outer loop** — altitude-error-to-pitch-command compensator
  (K\ :sub:`alt` = −0.05 °/ft), airspeed hold via throttle, and heading
  hold via bank angle command.

All LQR gains and trim values are read at runtime from
``data/F16_S119_source/F16_control.dml``; no gains are hardcoded.

Initial and command conditions
------------------------------

.. list-table::
   :header-rows: 1
   :widths: 40 30

   * - Parameter
     - Value
   * - Location
     - 36.019° N, 75.674° W (Kitty Hawk, NC)
   * - Altitude (initial)
     - 10 013 ft (3 051.96 m)
   * - Altitude command (altCmd)
     - 10 113 ft (+100 ft step, applied at t = 5 s)
   * - Heading
     - 45° NE
   * - TAS (trim)
     - 335.15 KTAS (172.4 m/s)
   * - Mach (trim)
     - 0.525
   * - KEAS command
     - computed from US1976 atmosphere at trim altitude
   * - Simulation duration
     - 20 s

Numerical step-size requirement
-------------------------------

The controller is evaluated once per step and its commands are held during the step.
At dt = 0.1 s that delay is too long for the gains of the LQR, and the aircraft
oscillates, with DOP853 and with the implicit Radau IIA alike.  The equations of
motion are not stiff.  DOP853 reports 128 poor steps at 0.1 s, 21 at 0.05 s and none
from 0.02 s down:

.. list-table::
   :header-rows: 1
   :widths: 10 18 15 12 12

   * - dt [s]
     - alt @ 20 s [ft]
     - Δ vs command [ft]
     - pitch [°]
     - roll [°]
   * - 0.10
     - 10 103.6
     - −9.4 ❌
     - 3.81
     - −20.41
   * - 0.05
     - 10 108.7
     - −4.3
     - 2.85
     - −1.29
   * - **0.02**
     - **10 112.9**
     - **−0.1** ✓
     - **2.66**
     - **−0.10**
   * - 0.01
     - 10 112.9
     - −0.1 ✓
     - 2.66
     - −0.10

Use ``--timeStep 0.02`` (or smaller) for accurate closed-loop results.

Recommended run command
-----------------------

.. code-block:: bash

   F16AltitudeChange --endTime 20 --timeStep 0.02 \
                     --outputFileName f16_s13p1.csv

The reference CSVs ``Atmos_13p1_sim_02/04/05.csv`` and the plot script
``plot_f16_s13p1_nasa.py`` are copied to the build directory post-build.

Controller architecture
-----------------------

The GNC model (``F16_control.dml``) implements a two-loop architecture.
All gains and trim values are read at runtime from the DML file.

.. figure:: /_static/f16_gnc_overview.png
   :width: 95%
   :alt: F-16 GNC two-loop block diagram

   F-16 GNC two-loop control architecture: autopilot outer loop (altitude,
   airspeed and heading hold) feeding commanded states to the LQR
   stability-augmentation inner loop.

:Inputs:  sensor feedbacks (:math:`h`, :math:`V_\mathrm{eq}`, :math:`\alpha`,
          :math:`\beta`, :math:`\phi`, :math:`\theta`, :math:`\psi`,
          :math:`p`, :math:`q`, :math:`r`),
          autopilot commands (:math:`h_\mathrm{cmd}`, :math:`V_\mathrm{eq,cmd}`,
          :math:`\chi_\mathrm{cmd}`, lateral offset),
          trim feed-forwards (:math:`\ell_\mathrm{trim}`, :math:`t_\mathrm{trim}`),
          mode flags (``sasOn``, ``apOn``).
:Outputs: :math:`\delta_e` [deg, TED+],  :math:`\delta_a` [deg, LWD+],
          :math:`\delta_r` [deg, TEL+],  :math:`N` [0–100 %].

LQR inner loop — longitudinal channel
-------------------------------------

.. figure:: /_static/f16_lqr_longitudinal.png
   :width: 100%
   :alt: F-16 longitudinal LQR signal-flow diagram

   Longitudinal LQR signal-flow: four state errors
   (:math:`\Delta V`, :math:`\Delta\alpha`, :math:`q`, :math:`\Delta\theta`)
   multiplied by gain matrices :math:`\mathbf{K}_\mathrm{long}` and
   :math:`\mathbf{K}_\mathrm{throt}`, summed, negated, added to the trim
   feed-forward, saturated, and scaled to elevator :math:`\delta_e` and
   throttle :math:`N`.  Dashed lines indicate the throttle channel reuses
   the same state errors.

LQR inner loop — lateral-directional channel
--------------------------------------------

.. figure:: /_static/f16_lqr_lateral.png
   :width: 100%
   :alt: F-16 lateral-directional LQR signal-flow diagram

   Lateral-directional LQR signal-flow: four state errors
   (:math:`\Delta\phi`, :math:`\beta`, :math:`p`, :math:`r`) multiplied by
   gain matrices :math:`\mathbf{K}_\mathrm{ail}` and
   :math:`\mathbf{K}_\mathrm{rdr}`, summed and negated to aileron
   :math:`\delta_a` and rudder :math:`\delta_r`.  The aileron-to-rudder
   cross-coupling :math:`\delta_r \mathrel{+}= 0.008\,\delta_a` is shown
   by the dashed feedback path.

Trim result (Scenario 13.1)
---------------------------

Identical to Scenario 11 (same initial conditions):

.. list-table::
   :header-rows: 1
   :widths: 30 25 25

   * - Quantity
     - Aetherion
     - NASA ref
   * - α (trim)
     - 2.6391°
     - 2.6389° (sim 05; sim 02: 2.6433°, not in trim)
   * - δ\ :sub:`e` (trim)
     - −3.233°
     - −3.24°
   * - Throttle (trim)
     - 13.87 %
     - 13.90 %

Validation results at t = 20 s (dt = 0.02 s)
--------------------------------------------

.. list-table::
   :header-rows: 1
   :widths: 30 22 22

   * - Quantity
     - Aetherion
     - NASA sim 05
   * - Altitude
     - 10 112.9 ft (3 082.4 m)
     - 10 112.6 ft (3 082.3 m)
   * - Δ altitude (change from t=0)
     - +99.9 ft
     - +99.6 ft
   * - TAS
     - 172.69 m/s
     - 172.69 m/s
   * - Mach
     - 0.5261
     - 0.5261
   * - Pitch θ
     - 2.660°
     - 2.660°
   * - Roll φ
     - −0.10°
     - −0.10°

Peak errors against simulation 05 over the 20 s: altitude ±0.11 m, pitch
±0.73°, roll ±0.0046°.  The pitch peak is confined to the first half
second after the step, where the two zero-order-hold controllers sample the
command at different instants.  For 0.2 s of that the longitudinal command
is saturated and the control law asks for 25° of elevator; the aero tables
end at 24° with ``extrapolate="neither"``, so the aerodynamics are taken at
24° (before release 0.18.0 the tables were extrapolated to 25°, and the peak
was 0.63°).  The final state (t = 20 s) agrees to within
**0.32 ft altitude** (0.31 ft) and **0.001°** in both pitch and roll.

Validation figures
------------------

.. figure:: /_static/f16_s13p1/fig_overview.png
   :width: 100%
   :alt: Case 13.1 simulation overview

   Scenario 13.1 simulation overview.
   Aetherion (blue dashed) vs NASA Atmos_13p1_sim_05 (red).

.. figure:: /_static/f16_s13p1/fig_flight_envelope.png
   :width: 100%
   :alt: Case 13.1 flight envelope (altitude, TAS, Mach)

   Scenario 13.1 flight envelope — altitude, TAS, Mach.
   Aetherion (blue dashed) vs NASA Atmos_13p1_sim_05 (red).

.. figure:: /_static/f16_s13p1/fig_attitude.png
   :width: 100%
   :alt: Case 13.1 Euler attitude angles

   Scenario 13.1 Euler attitude angles — pitch, roll, yaw.
   Aetherion (blue dashed) vs NASA Atmos_13p1_sim_05 (red).

.. figure:: /_static/f16_s13p1/fig_body_rates.png
   :width: 100%
   :alt: Case 13.1 body angular rates

   Scenario 13.1 body angular rates — roll, pitch, yaw rates.
   Aetherion (blue dashed) vs NASA Atmos_13p1_sim_05 (red).

.. figure:: /_static/f16_s13p1/fig_position.png
   :width: 100%
   :alt: Case 13.1 geodetic position

   Scenario 13.1 geodetic position — altitude, latitude, longitude.
   Aetherion (blue dashed) vs NASA Atmos_13p1_sim_05 (red).

.. figure:: /_static/f16_s13p1/fig_ned_velocity.png
   :width: 100%
   :alt: Case 13.1 NED velocity components

   Scenario 13.1 NED velocity components — North, East, Down.
   Aetherion (blue dashed) vs NASA Atmos_13p1_sim_05 (red).

.. figure:: /_static/f16_s13p1/fig_aero_forces.png
   :width: 100%
   :alt: Case 13.1 aerodynamic body forces

   Scenario 13.1 aerodynamic body forces — X, Y, Z.
   Aetherion (blue dashed) vs NASA Atmos_13p1_sim_05 (red).

.. figure:: /_static/f16_s13p1/fig_aero_moments.png
   :width: 100%
   :alt: Case 13.1 aerodynamic body moments

   Scenario 13.1 aerodynamic body moments — L, M, N.
   Aetherion (blue dashed) vs NASA Atmos_13p1_sim_05 (red).

.. figure:: /_static/f16_s13p1/fig_atmosphere.png
   :width: 100%
   :alt: Case 13.1 atmosphere

   Scenario 13.1 atmosphere — temperature, density, pressure.
   Aetherion (blue dashed) vs NASA Atmos_13p1_sim_05 (red).
