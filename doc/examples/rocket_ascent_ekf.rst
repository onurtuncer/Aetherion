.. SPDX-License-Identifier: MIT
.. License-Filename: LICENSE

.. _example_rocket_ascent_ekf:

State Estimation on the Two-Stage Rocket (Scenario 17)
======================================================

``RocketAscentEkf`` flies the rocket of :doc:`two_stage_rocket` and runs the
reference invariant EKF (:doc:`../sensor_fusion`) on it: both error
conventions, with and without the covariance reset, in three precisions, on
paired Monte Carlo seeds. It is the ascent evidence for :ref:`adr-0009`.

Unlike the other cases in this section it is not a NASA check case. NASA's
part is the vehicle and its trajectory; the sensors and the filter are
Aetherion's.

Running it
----------

.. code-block:: console

   cmake --build --preset=gcc-release --target RocketAscentEkf
   RocketAscentEkf --seeds 100 --output ascent
   RocketAscentEkf --seeds 100 --truth ascent_truth.csv --heading-error-deg 45 --output ascent45
   python3 scripts/plot_rocket_ascent_ekf.py ascent rocket_ascent_ekf.png

The first run takes several minutes, nearly all of it to integrate the rocket
at the 1 ms step that the NASA report asks for. ``--truth`` reuses that flight.
``RocketAscentEkf --help`` lists the options.

Outputs: ``<prefix>_truth.csv`` (the flight and the ideal IMU, full precision),
``<prefix>_runs.csv`` (one row per run) and ``<prefix>_series.csv`` (5 Hz
records of every run; about 130 MB for 100 seeds).

Set-up
------

* **Truth.** ``TwoStageRocketSimulator`` with the initial conditions and
  stage-2 timing of :doc:`two_stage_rocket`, 0 to 200 s, final altitude
  247.7 km, 690 km from the pad. The attitude is the integrated rigid-body
  attitude: the largest rotation in a 10 ms step is
  :math:`5.1\times10^{-4}` rad. The altitude is within 0.14 km of NASA
  simulations 04 and 05 until stage-2 ignition and 3.8 km below them at 200 s;
  the NASA runs themselves end 17 km apart.
* **Tracked point.** The simulator's body origin. The reference centre moves in
  the vehicle at staging while the simulator's position state stays
  continuous, so the IMU is an ideal one at the state origin, not at a
  mounting point on the structure.
* **IMU.** 100 Hz, integrating: mean rate and velocity increment over each
  sample. Noise and drifting biases of MEMS class (gyro
  :math:`5\times10^{-5}` rad/s/√Hz and 2 mrad/s initial bias, accelerometer
  :math:`7\times10^{-4}` m/s²/√Hz and 0.03 m/s²), no scale factor error, no
  range limit. The vehicle reaches 26.8 g.
* **GNSS.** Position (1.5 m horizontal, 3 m vertical) and velocity (0.1 m/s) at
  10 Hz, no outage, no latency.
* **No barometer.** The barometer bias state is carried and stays at its prior.
* **Start.** On the pad: 1° heading, 0.2° tilt, 0.1 m/s, 2 m (one sigma), or
  exactly ±45° of heading with ``--heading-error-deg 45``.
* **Precisions.** ``double``; ``mixed``, the state in double and the covariance
  arithmetic in float32; ``float``, all of ``InvariantEKF<float>``.

NEES is computed from the covariance factor. In right-invariant coordinates
the covariance itself is too ill-conditioned to be factorised again far from
the pad.

Results
-------

100 paired seeds, second half of each run (100 to 200 s). NEES of 16 states, so
16 is consistent.

.. list-table::
   :header-rows: 1
   :widths: 14 12 10 16 16 16 16

   * - Precision
     - Convention
     - Reset
     - NEES mean / median, 1° heading
     - NEES mean / median, 45° heading
     - Tilt RMS [°], 1° / 45°
     - Position RMS [m], 1° / 45°
   * - double
     - RI
     - none
     - 16.7 / 16.2
     - 17.2 / 15.9
     - 3.31 / 3.97
     - 0.25 / 0.25
   * - double
     - LI
     - none
     - 16.3 / 15.8
     - 16.5 / 15.7
     - 3.04 / 3.40
     - 0.25 / 0.25
   * - double
     - RI
     - full
     - 16.4 / 15.8
     - 16.7 / 15.6
     - 3.11 / 3.62
     - 0.25 / 0.25
   * - double
     - LI
     - full
     - 16.4 / 15.8
     - 16.7 / 15.6
     - 3.11 / 3.62
     - 0.25 / 0.25
   * - mixed
     - RI
     - full
     - 45.7 / 31.0
     - 46.2 / 27.3
     - 4.19 / 4.32
     - 0.25 / 0.26
   * - mixed
     - LI
     - full
     - 16.4 / 15.8
     - 16.7 / 15.6
     - 3.11 / 3.62
     - 0.25 / 0.25
   * - float
     - RI
     - full
     - 5 820 / 5 840
     - 5 850 / 5 840
     - 4.14 / 4.91
     - 5.1 / 5.2
   * - float
     - LI
     - full
     - 4 820 / 4 810
     - 4 800 / 4 790
     - 3.26 / 3.54
     - 4.7 / 4.7

.. figure:: ../_static/sensor_fusion/rocket_ascent_ekf.png
   :alt: Altitude, mean NEES and tilt error against time for the rocket ascent
   :align: center
   :width: 100%

   (a) The flight. (b) Mean NEES over 100 seeds, 1° heading, with the reset;
   the green band is the 95 % range for a consistent filter. (c) Tilt error
   over seeds against the tilt uncertainty the filter reports. Grey bands: the
   two burns.

What it shows
-------------

1. **In double both conventions are consistent on the ascent**, with and
   without the reset. The twentyfold overconfidence of LI that the prototype
   reported on 2026-12-03 does not exist here.
2. **With the reset they are one filter.** The NEES of the two agrees within
   0.2 % in every run. Without it single runs differ by up to 18 % (1° heading)
   and 53 % (45°).
3. **A float32 covariance is safe in left-invariant form only.** LI stays within
   0.05 % of double in every run. RI departs after about 75 s. At 200 s it
   reports 26 % of the tilt and heading uncertainty that the double filter
   reports (28 % from 45° of heading error).
4. **A float32 state is not usable in this frame, in either convention.** With
   the state in double and the same float32 covariance LI is consistent, so the
   state is the cause. At several hundred kilometres a float32 position has a
   resolution of 3 to 6 cm, and adding the increments of ten IMU steps at that
   resolution gives an error of 6 cm RMS between two fixes along the track.

Limits
------

One trajectory, one sensor grade, simulated sensors that match the filter's
noise model, no lever arm, no GNSS loss, no sensor saturation. The covariance
in float32 was run on a PC, not on a flight computer.
