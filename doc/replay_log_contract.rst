.. SPDX-License-Identifier: MIT

Replay and log contract
=======================

The logs that the reference filter reads, how their clocks are related, and the parts of the
replay harness. To run it, see :doc:`howto/replay_flight_log`.

Logs
----

The reference filter runs on logs written by Hemerion's co-simulation
hosts. No new format is defined; the existing logs are the contract:

.. list-table::
   :header-rows: 1
   :widths: 22 22 56

   * - Log
     - Written by
     - Columns read
   * - ``gps_fixes.csv``
     - flight computer
     - ``host_time_s``, ``fix_type``, ``latitude_deg``, ``longitude_deg``,
       ``altitude_m``, ``horizontal_accuracy_m``, ``vertical_accuracy_m``;
       for GNSS velocity ``vel_north_mps``, ``vel_east_mps``,
       ``vel_down_mps``, ``speed_accuracy_mps`` (not yet written)
   * - ``imu_samples.csv``
     - flight computer
     - ``part_time_s``, ``host_time_s``, ``accel_{x,y,z}_mps2``,
       ``gyro_{x,y,z}_rad_s``
   * - ``baro_samples.csv``
     - flight computer
     - ``part_time_s``, ``host_time_s``, ``pressure_pa``, ``temperature_c``
   * - truth CSV
     - co-simulation host
     - ``time``, ``out.{lat_deg, lon_deg, alt_m}``,
       ``out.v_{north,east,down}_m_s``, ``out.{yaw,pitch,roll}_rad``
   * - ``<truth>.config``
     - co-simulation host
     - ``lat0_deg``, ``lon0_deg``, ``alt0_ft``, ``gps_latency_s``,
       ``realtime_factor``

``LogContract.h`` binds columns **by name** when a log is opened and reports
every missing column at once, so a rename on the Hemerion side fails loudly
instead of silently shifting a column. Which columns are required depends on
the configuration.

Time base
---------

``host_time_s`` is the flight computer's clock and equals
simulation time only when the host runs at a real-time factor of 1;
``part_time_s`` is the sensor's own clock; the truth log's ``time`` is
simulation time. The replay harness maps flight-computer time onto
simulation time with a fit over the IMU log, which carries both clocks. GNSS
fixes arrive late (``--gps-latency``) and are handled as delayed
measurements.

Harness
-------

``Aetherion/Estimation/Replay/`` and the
``EkfReplay`` executable (``src/Examples/EkfReplay``):

* ``Csv.h``, ``Logs.h``: the logs as typed records, columns bound by name
  through the contract; a log the configuration does not use is not
  required.
* ``TimeBase.h``: the least-squares line ``host = offset + scale * part``
  over the IMU log, with its residual statistics, so a wrong clock
  assumption shows as a residual rather than a silent offset.
* ``TruthState.h``: the truth row (geodetic position, Earth-relative NED
  velocity, ZYX Euler angles) as an LCI state at ``era(t) = w_e t``, and
  the inverse for reporting attitude errors in the local NED frame.
* ``Replay.h``: the loop. Each IMU interval is propagated with the readings
  held at the average of its two bounding samples; a measurement whose
  validity time falls inside an interval splits it -- predict to that
  time, apply, predict the remainder. Records are checked before anything
  uses them: an IMU or truth row with a time or field that is not finite
  is rejected, the truth is put in time order, a GNSS or barometer record
  without a finite time is dropped, the clock fit uses the valid IMU
  samples only, and each interval averages with the last *accepted*
  sample. Fewer than two valid IMU samples, or no valid truth, is an
  error. ``ReplaySummary`` counts every record that did not reach the
  filter and ``writeSummary`` prints the counts. (Until v0.17.4 nothing
  was checked: a repeated stamp averaged the skipped reading into the
  next interval, turning the final attitude by 0.5 rad in the audit's
  probe, and one NaN gyro sample made every later estimate NaN -- second
  audit, N06.) The clock conventions sit in one
  ``ReplayTiming`` struct, set from a survey of Hemerion's writers
  (``origin/main`` 7da6057, 2026-10-13): IMU samples on their
  ``part_time_s`` (simulation time unless the FMU's clock skew and jitter
  are on); barometer samples on their ``part_time_s``, which is the
  BMP390's SENSORTIME register and wraps every 512 s, unwrapped against
  the fit-mapped host time; a fix at its ``nominal_time_s`` -- the epoch in
  simulation time, index-based, so the GPS latency cancels in it (one
  fix period late in Hemerion 7da6057; see :doc:`sensor_fusion`) --
  falling back to the mapped arrival
  time minus ``gps_latency_s`` if that column is absent. Epochs without a
  fix are written with empty fields and are skipped, as are fixes below
  3D in Hemerion's own ``fix_type`` enum (0 none, 1 2D, 2 3D -- not UBX's
  numbering). This is the replay reference, which may know the latency,
  while the flight filter must recover it from the arrival stamps
  (Hemerion step 10) and is judged against the reference by the golden
  vectors. Output: one row per IMU sample (estimate, truth, error in the
  filter's coordinates, NEES, sigmas), one per update (NIS), and a
  summary. When the truth log carries the sensors' drawn errors (optional
  columns, published since Hemerion be5a19a), NEES is reported per block
  -- navigation core (9), gyro bias (3), accelerometer bias (3), barometer
  bias (1) -- and over the full state; without them, over the navigation
  core only. The summary says which. The barometer-bias truth is the sum
  of everything that separates the noise-free pressure altitude from the
  geometric height (decided 2026-11-13): a *sensor term*, the drawn
  pressure bias in metres at the flight's ambient pressure,
  :math:`h_p(P + \delta p) - h_p(P) \approx -\delta p / (\rho g)`, and an
  *atmosphere term*, :math:`h_p(P) - h` with :math:`P` the plant's
  ``out.P_Pa`` and :math:`h` its ``out.alt_m``, so that
  :math:`b_p = h_p(P + \delta p) - h`. :math:`h_p` is ``pressureAltitude_m``,
  the inversion the filter applies to the reading, geopotential converted
  to geometric height, so the atmosphere term is zero to round-off on a
  standard day; on a non-standard day it is what the random walk on
  :math:`b_p` is for. Both terms are reported separately (summary,
  ``truth_bp_sensor_m`` and ``truth_bp_atmosphere_m`` in the states CSV);
  without ``out.P_Pa`` the truth is the sensor term only and the summary
  says so. On synthetic logs (2026-11-14, seeds 1--20, both conventions)
  the standard-day results are unchanged by the atmosphere term to
  3.4e-9 relative; on an ISA + 15 K day with the truth climbing 0.15 m/s
  (atmosphere term −175.85 to −176.74 m over 120 s) the barometer-bias
  ANEES is 0.99 mean (0.12 to 3.69), against 5.7e5 on every run with the
  sensor term alone. A faster climb outruns the 0.05 m/√s bias walk (one
  seed at 4.37 for 0.2 m/s), which is for step 7's tuning. The unmodelled IMU scale-factor error and misalignment are
  reported as the equivalent bias they put on the readings, beside the bias
  NEES.

Other facts of the logs
-----------------------

What the harness relies on, from the same survey: the
truth CSV is written by the host at one row per communication step (0.1 s
for the trim host, 0.01 s for the autopilot host) and is interpolated; the
IMU's ``host_time_s`` is the arrival of the whole burst, so the time-base
fit shows the step as a sawtooth residual and is a cross-check, not a
clock; unpaced (``realtime_factor`` 0) the polled barometer yields only a
few dozen conversions per 200 s; the GPS FMU encodes the plant's altitude
as both ``height`` and ``hMSL`` (no geoid on either side) and ``velD`` as
zero; the plant starts at Earth rotation angle zero at t = 0 and Hemerion
sets no epoch.
