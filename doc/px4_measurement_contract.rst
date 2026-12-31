.. ------------------------------------------------------------------------------
.. Project: Aetherion
.. Copyright (c) 2026, Onur Tuncer, PhD, Istanbul Technical University
..
.. SPDX-License-Identifier: MIT
.. License-Filename: LICENSE
.. ------------------------------------------------------------------------------

.. _px4_measurement_contract:

PX4 Bridge Measurement Contract
===============================

Version 1, since Aetherion 0.22.0. Specified by :ref:`adr-0008` and implemented
by :doc:`px4_bridge`. The machine-readable form is
``interfaces/px4_measurement_v1.json``, and CI checks that this page lists the
same ports.

FMI output ports that a decoder FMU must provide to ``aetherion_px4_bridge``.
All ports are FMI 2.0 outputs. Counts, fix type and version are Integer; all
others are Real.

.. list-table::
   :header-rows: 1
   :widths: 34 14 52

   * - Port
     - Unit
     - Meaning
   * - ``meas_contract_version``
     - –
     - 1.
   * - ``imu_count``
     - –
     - Samples so far. Rises by exactly one per step.
   * - ``imu_t_s``
     - s
     - Validity time.
   * - ``imu_f_{x,y,z}_m_s2``
     - m/s²
     - Specific force, body axes. Gravitation excluded.
   * - ``imu_{p,q,r}_rad_s``
     - rad/s
     - Body rate relative to ECI.
   * - ``baro_count``, ``baro_t_s``
     - –, s
     - Samples so far; validity time.
   * - ``baro_p_pa``
     - Pa
     - Static pressure.
   * - ``baro_temp_c``
     - °C
     - Sensor temperature.
   * - ``gnss_count``, ``gnss_t_s``
     - –, s
     - Fixes so far; validity time.
   * - ``gnss_fix_type``
     - –
     - MAVLink meaning: 0--1 no fix, 2 two-dimensional, 3 three-dimensional.
   * - ``gnss_lat_deg``, ``gnss_lon_deg``
     - deg
     - WGS-84 geodetic.
   * - ``gnss_alt_m``
     - m
     - Height above the WGS-84 ellipsoid.
   * - ``gnss_v_{north,east,down}_m_s``
     - m/s
     - Velocity relative to the Earth, NED.
   * - ``gnss_h_acc_m``, ``gnss_v_acc_m``
     - m
     - Reported 1-sigma position accuracy.
   * - ``gnss_s_acc_m_s``
     - m/s
     - Reported 1-sigma speed accuracy.
   * - ``mag_count``, ``mag_t_s``
     - –, s
     - Samples so far; validity time.
   * - ``mag_{x,y,z}_ut``
     - µT
     - Magnetic field, body axes.
   * - ``diffp_count``, ``diffp_t_s``
     - –, s
     - Samples so far; validity time.
   * - ``diffp_pa``
     - Pa
     - Pitot minus static pressure.

Body axes are forward, right, down. Times are simulation time.

Rules
-----

* A channel (IMU, barometer, GNSS, magnetometer, airspeed) has all of its
  ports or none of them.
* A count that did not change means no new sample. The other ports of that
  channel then hold their last values.
* An IMU count that rises by anything other than one ends the run. So does any
  count that falls.
* The counts after initialisation are the starting point. A sample already
  counted then is not sent.
* For other channels, a rise by more than one means that samples were missed.
  The bridge sends the last one and logs the number missed.
* An unknown version or a partial channel is refused at startup.

Versions
--------

.. list-table::
   :header-rows: 1
   :widths: 20 25 55

   * - Contract
     - Aetherion
     - Change
   * - 1
     - 0.22.0
     - First version.

A published version never changes. Any change to a port's name, type, unit or
meaning makes a new version. A consumer pins the version and the SHA-256 in
``interfaces/SHA256SUMS``.

Conversion to PX4
-----------------

.. list-table::
   :header-rows: 1
   :widths: 36 26 38

   * - HIL field
     - Unit
     - Conversion
   * - ``xacc``, ``yacc``, ``zacc``
     - m/s²
     - None.
   * - ``xgyro``, ``ygyro``, ``zgyro``
     - rad/s
     - None.
   * - ``xmag``, ``ymag``, ``zmag``
     - gauss
     - µT × 0.01.
   * - ``abs_pressure``, ``diff_pressure``
     - hPa
     - Pa × 0.01.
   * - ``temperature``
     - °C
     - None.
   * - ``lat``, ``lon``
     - 1e-7 deg
     - deg × 1e7, rounded.
   * - ``alt``
     - mm
     - m × 1000, rounded.
   * - ``vn``, ``ve``, ``vd``
     - cm/s
     - m/s × 100, rounded. Limit ±327.67 m/s.
   * - ``eph``, ``epv``
     - cm
     - m × 100, as PX4 v1.18 reads them.

A value outside the range of its field ends the run.

F-16 actuator map
-----------------

.. list-table::
   :header-rows: 1
   :widths: 12 20 22 46

   * - Channel
     - PX4 output
     - Port
     - Conversion
   * - 1
     - Aileron, [-1, 1]
     - ``ctrl.ail_deg``
     - trim − 21.5 × output. Positive deflection rolls left.
   * - 2
     - Elevator, [-1, 1]
     - ``ctrl.el_deg``
     - trim − 25 × output. Positive deflection pitches down.
   * - 3
     - Rudder, [-1, 1]
     - ``ctrl.rdr_deg``
     - trim − 30 × output. Positive deflection yaws left.
   * - 4
     - Throttle, [0, 1]
     - ``ctrl.pwr_pct``
     - 100 × output.

"Trim" is the port's value after the FMU's trim solve. The scales are the
full-stick deflections in ``F16_control.dml``, and each deflection is limited
to that same value.
