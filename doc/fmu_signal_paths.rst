.. ------------------------------------------------------------------------------
.. Project: Aetherion
.. Copyright (c) 2025-2026, Onur Tuncer, PhD, Istanbul Technical University
..
.. SPDX-License-Identifier: MIT
.. License-Filename: LICENSE
.. ------------------------------------------------------------------------------

FMU signal paths and feedback loops
===================================

Start at the plant outputs in :doc:`fmus`. Follow each signal to the sensor or controller that consumes it. A return arrow means the controller changes the next plant state.

These are signal-flow diagrams. Each box represents a model, a group of models or a named software task. An arrow identifies data and its consumer. The host schedules model updates. Dashed paths mark auxiliary inputs or logging as described below each diagram.

Rocket sensors run in parallel
------------------------------

A Functional Mock-up Unit (FMU) packages a simulation component. Ecos advances the rocket and four sensor models.

.. graphviz::
   :alt: Rocket sensors run in parallel. Follow the IMU path. Each 100 ms host step produces 25 samples at 250 Hz. The flight computer reads them over SPI. This example has no control feedback.

   digraph sim {
   graph [rankdir=LR, bgcolor="white", pad=0.18, nodesep=0.36, ranksep=0.46, splines=polyline]
   node [shape=box, style=filled, fillcolor="#e4eff9", color="#173d59", penwidth=1.7, fontname="Helvetica-Bold", fontsize=16, margin="0.18,0.15"]
   edge [fontname="Helvetica", fontsize=15, color="#173d59", penwidth=1.7, arrowsize=0.8]
   plant [label="TwoStageRocket.fmu\nFlight dynamics"]
   gps [label="GPS FMU"]
   imu [label="IMU FMU"]
   bar [label="BMP390 FMU"]
   mag [label="MMC5983MA FMU"]
   cpu [label="gps_flight_computer\nSensor drivers",fillcolor="#d5f4eb"]
   plant -> gps [label="Position, velocity"]
   plant -> imu [label="Specific force, rates"]
   plant -> bar [label="Altitude"]
   plant -> mag [label="Body magnetic field"]
   gps -> cpu [label="UBX packets / UDP"]
   imu -> cpu [label="FIFO / SPI"]
   bar -> cpu [label="Pressure / I2C"]
   mag -> cpu [label="Field / I2C"]
   }

Follow the IMU path. Each 100 ms host step produces 25 samples at 250 Hz. The flight computer reads them over SPI. This example has no control feedback.

Trace a single IMU sample. The plant supplies body specific force in m/s² and angular rate in rad/s. The IMU adds bias and noise, quantizes the sample and places it in a first-in, first-out buffer (FIFO). The driver initiates SPI reads. The arrows show sample flow, even on buses where the computer initiates the transaction. GPS sends UBX-NAV-PVT datagrams. The barometer and magnetometer answer on separate I2C buses.

Use ``out.specificForce_*`` for the accelerometer input. Adding gravity again would corrupt the measurement.

`Hemerion experiment 1 <https://onurtuncer.github.io/Hemerion/explanation/rocket_gps_ecos_cosim.html>`_

F-16 navigation in trim flight
------------------------------

The flight computer reads the sensor buses last in each 4 ms step. It estimates position in the launch-centred inertial frame.

.. graphviz::
   :alt: F-16 navigation in trim flight. The dashed line carries the reference trajectory to the comparison only. Check timestamps before subtracting estimated position from the simulated position.

   digraph sim {
   graph [rankdir=LR, bgcolor="white", pad=0.18, nodesep=0.36, ranksep=0.46, splines=polyline]
   node [shape=box, style=filled, fillcolor="#e4eff9", color="#173d59", penwidth=1.7, fontname="Helvetica-Bold", fontsize=16, margin="0.18,0.15"]
   edge [fontname="Helvetica", fontsize=15, color="#173d59", penwidth=1.7, arrowsize=0.8]
   plant [label="F16Plant.fmu\nTrim flight"]
   sensors [label="Sensor FMUs\nGPS, IMU, barometer"]
   drivers [label="GNC FMU\nDrivers and LCI filter",fillcolor="#d5f4eb"]
   scope [label="Compare estimates\nwith plant truth",fillcolor="#fff0ce"]
   plant -> sensors [label="Motion"]
   sensors -> drivers [label="UDP, SPI, I2C"]
   drivers -> scope [label="Estimate"]
   plant -> scope [label="Reference state for scoring only",style=dashed,color="#946100",constraint=false]
   }

The dashed line carries the reference trajectory to the comparison only. Check timestamps before subtracting estimated position from the simulated position.

Run ``f16_trim_cosim --gnc`` with the options in the navigation guide. The guidance, navigation and control (GNC) FMU owns the buses. Leave the standalone flight computer stopped. Compare ``results/nav_estimate.csv`` with ``results/f16_truth.csv`` using ``compare_navigation.py``. For a delayed receiver, add ``--gps-latency 0.1 --gnc-replay 4``. The delay spans 25 steps. The replay limit allows four past intervals per step.

The plant reports Earth-relative velocities in north, east and down coordinates. Account for Earth rotation at the fix timestamp when converting to LCI. See :doc:`sensor_fusion`.

`Hemerion experiment 2 <https://onurtuncer.github.io/Hemerion/how-to/run_navigation_filter.html>`_

The autopilot closes the F-16 control loop
------------------------------------------

With ``--gnc --feedback nav``, the autopilot uses estimated attitude and altitude, corrected body rates and lateral offset.

.. graphviz::
   :alt: The autopilot closes the F-16 control loop. Trace the green return path to the plant. The dashed path supplies ideal air data directly. A 4 ms step and a 100 ms GNSS delay represent different delays.

   digraph sim {
   graph [rankdir=LR, bgcolor="white", pad=0.18, nodesep=0.36, ranksep=0.46, splines=polyline]
   node [shape=box, style=filled, fillcolor="#e4eff9", color="#173d59", penwidth=1.7, fontname="Helvetica-Bold", fontsize=16, margin="0.18,0.15"]
   edge [fontname="Helvetica", fontsize=15, color="#173d59", penwidth=1.7, arrowsize=0.8]
   plant [label="F16Plant.fmu"]
   sensors [label="Sensor FMUs"]
   gnc [label="GNC FMU\nNavigation filter",fillcolor="#d5f4eb"]
   ap [label="F16Autopilot.fmu",fillcolor="#d5f4eb"]
   plant -> sensors [label="Motion"]
   sensors -> gnc [label="Samples"]
   gnc -> ap [label="State estimate"]
   plant -> ap [label="Ideal air data",style=dashed,color="#946100",constraint=false]
   ap -> plant [label="Surface commands for the next step",color="#007764",constraint=false]
   }

Trace the green return path to the plant. The dashed path supplies ideal air data directly. A 4 ms step and a 100 ms GNSS delay represent different delays.

Compare ``--feedback nav`` with ``--feedback nav-inertial``. The latter derives air data from estimated velocity and assumes still air. Retain the same seed and wind when comparing modes. Check the time histories of the ailerons as well as the flight path. Opposite limit deflections on consecutive steps can hide behind a plausible trajectory.

Check the interface units. The plant reports attitude in radians. The returned ``ctrl.el_deg``, ``ctrl.ail_deg`` and ``ctrl.rdr_deg`` use degrees. The power command ``ctrl.pwr_pct`` uses percent.

`Hemerion experiment 3 <https://onurtuncer.github.io/Hemerion/explanation/gnc_navigation.html>`_

PX4 and Hemerion receive the same samples
-----------------------------------------

In software-in-the-loop (SITL) simulation, the Aetherion autopilot flies until PX4 arms, typically around 66 s.

.. graphviz::
   :alt: PX4 and Hemerion receive the same samples. After handover, PX4 controls the aircraft. Hemerion estimates motion in parallel. The dashed paths carry logs for comparing both estimates against the same flight.

   digraph sim {
   graph [rankdir=LR, bgcolor="white", pad=0.18, nodesep=0.36, ranksep=0.46, splines=polyline]
   node [shape=box, style=filled, fillcolor="#e4eff9", color="#173d59", penwidth=1.7, fontname="Helvetica-Bold", fontsize=16, margin="0.18,0.15"]
   edge [fontname="Helvetica", fontsize=15, color="#173d59", penwidth=1.7, arrowsize=0.8]
   plant [label="F16Plant.fmu"]
   bus [label="Hemerion FMUs\nDecoded samples"]
   nav [label="Hemerion\nNavigationFilter",fillcolor="#d5f4eb"]
   px [label="PX4 SITL\nEstimator and control",fillcolor="#d5f4eb"]
   score [label="Compare both\nwith truth.csv",fillcolor="#fff0ce"]
   plant -> bus [label="Motion"]
   bus -> nav [label="Same samples"]
   bus -> px [label="Same samples"]
   px -> score [label="px4.ulg",style=dashed]
   nav -> score [label="hemerion.csv",style=dashed]
   px -> plant [label="Control after arming",constraint=false,color="#007764"]
   }

After handover, PX4 controls the aircraft. Hemerion estimates motion in parallel. The dashed paths carry logs for comparing both estimates against the same flight.

Check the armed flag in ``truth.csv`` for the actual handover time. Inspect ``measured.csv`` to establish what both filters received. Run ``python3 examples/f16_px4/compare_filters.py px4-run`` in Hemerion to regenerate ``comparison.txt`` from an existing run. A flight inside the envelope can still show estimator bias.

Check the sample layout against :doc:`px4_measurement_contract` before comparing the estimates.

`Hemerion experiment 4 <https://onurtuncer.github.io/Hemerion/how-to/fly_f16_with_px4.html>`_
