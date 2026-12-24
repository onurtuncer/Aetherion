.. ------------------------------------------------------------------------------
.. Project: Aetherion
.. Copyright (c) 2026, Onur Tuncer, PhD, Istanbul Technical University
..
.. SPDX-License-Identifier: MIT
.. License-Filename: LICENSE
.. ------------------------------------------------------------------------------

.. _px4_sitl:

Flying Aetherion plants with PX4
================================

.. note::

   This page explains a design that is being built. The bridge does not exist
   yet; a probe script has shown that the approach works. :ref:`adr-0008`
   records the decision and the evidence.

PX4 is an autopilot, not a simulator. It reads sensors, estimates the
vehicle's state and commands actuators. Something else must supply the
vehicle. Here that is an Aetherion plant FMU, with Hemerion's sensor models
between the truth and PX4.

Who does what
-------------

.. list-table::
   :header-rows: 1
   :widths: 26 74

   * - Part
     - Role
   * - Plant FMU
     - Truth: motion, aerodynamics, thrust, wind and turbulence.
   * - Hemerion sensor FMUs
     - Turn truth into the bytes a real part would send, with its errors.
   * - Hemerion GNC FMU
     - Reads those bytes with the flight drivers, publishes the decoded
       samples and runs Hemerion's own navigation filter.
   * - ``aetherion_px4_bridge``
     - Owns the clock, steps the FMUs and speaks MAVLink to PX4.
   * - PX4
     - Flies the aircraft with its own estimator and controllers.

Wind acts on the aircraft, so it belongs to the plant. Noise acts on the
measurement, so it belongs to the sensor. Keeping them apart means that PX4
feels a gust through the aircraft's motion, as it would in flight.

Why the simulator owns time
---------------------------

PX4 and the plant run in lockstep. Each sensor message sets PX4's clock, and
the plant does not move until PX4 has answered. A slow computer makes the run
slower but does not change the result.

One step is 4 ms, so PX4 and Hemerion's filter both see the IMU at 250 Hz.

Why another controller flies first
----------------------------------

``F16Plant`` starts trimmed in flight and has no landing gear. PX4 sends zero
on every channel until it is armed, and an F-16 with zero controls does not
stay in trim. So ``F16Autopilot`` flies the aircraft while PX4 starts its
estimator, and PX4 takes over when it is armed.

PX4 assumes that a disarmed aircraft is standing on the ground, so this
start needs care: a higher velocity limit in the airframe file, an altitude
reference that has caught up, and an explicit target after the handover.
A probe script flies this way already, see
:doc:`howto/fly_f16_with_px4_probe`. :ref:`adr-0008` has the results.

Two estimators, one set of samples
----------------------------------

PX4's EKF2 and Hemerion's invariant EKF receive the same decoded IMU,
barometer and GNSS samples, and both are scored against the plant's truth.
Only PX4's estimate is used to fly. Hemerion's filter starts from the true
state, while PX4 aligns itself, so the comparison says nothing about
alignment.

What this cannot show
---------------------

* Take-off, landing and ground handling: there is no ground model.
* Flight above 327 m/s along any north, east or down axis: the MAVLink
  message fields end there. This excludes the Mach 2 case and the rocket.
* Timing on flight hardware: PX4 runs as a desktop process.

See also
--------

* :doc:`howto/fly_f16_with_px4_probe`
* :doc:`howto/add_px4_airframe`
* :doc:`px4_measurement_contract`
* :ref:`fmu_f16plant`
