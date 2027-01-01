.. SPDX-License-Identifier: MIT

.. _orbital_cases:

Orbital check cases
===================

NASA's 26 orbital check cases, flown with Aetherion for eight hours each and compared with NASA's
simulations A to D. NASA does not say which program is which.

**Result:** the four cases with drag in the full atmosphere model agree with the closest NASA
simulation to 1 m, and the other 22 to 12 mm, 19 of them to 1.5 mm. The second closest is never farther away than NASA's simulations are from
each other.

.. list-table:: Largest difference in position over eight hours, and smallest in attitude
   :header-rows: 1
   :widths: 8 34 11 11 11 11 14

   * - Case
     - What it is
     - to A
     - to B
     - to C
     - to D
     - Attitude [deg]
   * - 02
     - ISS, point-mass Earth
     - 0.06 mm
     - 0.91 mm
     - 0.07 mm
     - 0.06 mm
     - 2e-08
   * - 03A
     - ISS, 4x4 field
     - 7.0 m
     - 12.0 mm
     - 1.7 m
     - 220 mm
     - 9e-09
   * - 03B
     - ISS, 8x8 field
     - 6.6 m
     - 12.0 mm
     - 1.7 m
     - 150 mm
     - 5e-08
   * - 04
     - ISS, Sun and Moon
     - 0.06 mm
     - 1.0 mm
     - 0.80 mm
     - 28.0 mm
     - 2e-08
   * - 05A
     - ISS, air at solar minimum, no drag
     - 0.07 mm
     - 0.94 mm
     - 0.07 mm
     - 0.07 mm
     - 9e-08
   * - 05B
     - ISS, air at mean activity, no drag
     - –
     - 0.94 mm
     - 0.07 mm
     - 0.07 mm
     - 9e-08
   * - 05C
     - ISS, air at solar maximum, no drag
     - 0.07 mm
     - 0.94 mm
     - 0.07 mm
     - 0.07 mm
     - 9e-08
   * - 06A
     - Sphere, drag at constant density
     - –
     - 79.0 mm
     - 0.07 mm
     - –
     - 3e-09
   * - 06B
     - Sphere, drag
     - 76.0 m
     - 960 mm
     - 1.5 m
     - 3.0 m
     - 3e-09
   * - 06C
     - Cylinder, plane change burn
     - 110 m
     - 210 mm
     - 1.4 mm
     - 32.0 m
     - 3e-06
   * - 06D
     - Cylinder, departure burn
     - 350 m
     - 1.5 m
     - 3.6 mm
     - 21.0 m
     - 4e-07
   * - 07A
     - Sphere, 4x4, Sun and Moon
     - 1.5 m
     - 12.0 mm
     - 1.7 m
     - 0.70 mm
     - 3e-09
   * - 07B
     - Sphere, 8x8, Sun and Moon
     - 12.0 m
     - 12.0 mm
     - 1.7 m
     - 0.77 mm
     - 3e-09
   * - 07C
     - Sphere, 4x4, Sun, Moon, drag
     - 68.0 m
     - 960 mm
     - 720 mm
     - 2.6 m
     - 3e-09
   * - 07D
     - Sphere, 8x8, Sun, Moon, drag
     - 74.0 m
     - 960 mm
     - 720 mm
     - 2.6 m
     - 3e-09
   * - 08A
     - ISS, no rotation
     - 0.09 mm
     - 0.91 mm
     - 0.07 mm
     - 0.06 mm
     - 7e-08
   * - 08B
     - ISS, free rotation
     - 0.08 mm
     - 0.91 mm
     - 0.07 mm
     - 0.06 mm
     - 2e-08
   * - 09A
     - ISS at rest, torque
     - 0.09 mm
     - 0.09 mm
     - 0.07 mm
     - 0.06 mm
     - 1e-07
   * - 09B
     - ISS turning, torque
     - 0.09 mm
     - 0.09 mm
     - 0.07 mm
     - 0.06 mm
     - 1e-07
   * - 09C
     - ISS at rest, torque and force
     - 0.41 mm
     - 0.64 mm
     - 0.07 mm
     - 72.0 mm
     - 6e-08
   * - 09D
     - ISS turning, torque and force
     - 3.3 mm
     - 0.14 mm
     - 0.07 mm
     - 1.7 m
     - 2e-08
   * - 10A
     - Cylinder, gravity gradient
     - 0.09 mm
     - 0.91 mm
     - 0.07 mm
     - 0.06 mm
     - 1e-05
   * - 10B
     - Cylinder, gravity gradient, pitching
     - 0.09 mm
     - 0.91 mm
     - 0.07 mm
     - 0.06 mm
     - 1e-05
   * - 10C
     - Cylinder, gravity gradient, elliptical
     - 0.07 mm
     - 0.94 mm
     - 0.07 mm
     - 0.07 mm
     - 2e-06
   * - 10D
     - The same, pitching
     - 0.07 mm
     - 0.94 mm
     - 0.07 mm
     - 0.07 mm
     - 8e-06
   * - 11
     - ISS, everything (FULL)
     - 24.0 m
     - 330 mm
     - 1.3 m
     - 480 mm
     - 5e-03

The attitude is the difference to the simulation that is closest in attitude.

Run it
------

.. code-block:: bash

   cmake --build build --target test_orbital_cases orbital_case_report
   ctest --test-dir build -R "NASA orbital"
   ./build/tests/Validation/Orbital/orbital_case_report data      # the numbers above

All 26 cases take about one second with ``DOP853`` in steps of 10 s. With steps of 5 s the results
change by less than 0.01 mm where nothing but gravity acts on the ISS, and by 7 mm at most, in the
burn of case 6D.

Reading the table
-----------------

**0.06 mm is the resolution of the data.** Cases 2, 5, 8, 9A, 9B and 10 have one right answer, and
Aetherion and the NASA programs give it to 1 mm.

**The gravity field and the Sun and the Moon.** NASA's programs differ by 1 to 12 m in cases 3 and 7.
Aetherion is with simulation B to 12 mm in 3A, 3B, 7A and 7B, and with D to 0.8 mm in the last two. So the
Earth stands in the same orientation in these programs as here.

**Drag.** All programs have the same atmosphere model, and differ by 2 to 3 m in B, C and D. The density of cases
5A to 5C is that of simulation B to 0.06 %, and the temperature to 0.001 K.

**FULL.** Gravity gradient and drag make the attitude of the ISS sensitive: NASA's programs end up to
150 degrees apart. Aetherion stays within 0.005 degrees of simulation B, and within 0.33 m.

What was settled to get there
-----------------------------

* **The day of the year.** The report of the atmosphere model counts days since 1 January, and NASA's
  programs call 1 January day 1. It is 0.6 % of the density and was 20 m in case 6B. The library
  follows the report; the comparison uses ``DayCount::WholeDaysFromOne``.
* **Polar motion.** The NASA report says that it is constant and does not give it. It is zero: 0.2 arc
  seconds would be 1 m.
* **Leap seconds.** The report lists 32, and there were 33. The data do not tell which was used:
  the difference is 0.1 mm.
* **Centre of mass.** The bodies have NASA's offsets from the body origin, 5 m for the ISS.

Limits
------

* The comparison is at the full hours, nine samples for each case. The reference data are an extract
  that another project made of NASA's archive (``data/Orbital_checkcases/README.md``). The initial
  states agree with NASA's pages, and so do the definitions of the cases.
* Three entries of NASA's data are not usable and are marked with a dash: case 5B of A is empty, 6A
  of D was flown without drag, and there is no 6A of A.
