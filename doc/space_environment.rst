.. SPDX-License-Identifier: MIT

.. _space_environment:

Gravity in orbit: what matters and why
======================================

This page explains the models behind :doc:`gravity_models`. The decisions, with the
alternatives that were rejected, are in :ref:`adr-0019`.

How large each effect is
------------------------

On the orbit of the International Space Station, 390 km up:

.. list-table::
   :header-rows: 1
   :widths: 44 26 30

   * - Effect
     - Acceleration [m/s²]
     - Moves the end of 8 hours by
   * - Point mass
     - 8.7
     -
   * - Oblateness, J2
     - 1.3e-2
     - 246 km, with the two below
   * - The other terms to degree 4
     - 1.2e-4
     -
   * - Degrees 5 to 8
     - 9e-5
     -
   * - Sun and Moon
     - 1e-6
     - 26 m

and for errors in how the Earth stands:

.. list-table::
   :header-rows: 1
   :widths: 70 30

   * - Left out
     - Moves the end by
   * - Precession and nutation since J2000, in 2007
     - 1060 m
   * - Polar motion of 0.2 arc seconds
     - 1.1 m
   * - UT1 - UTC of 0.5 s
     - 0.4 m
   * - The step from IAU 1976/1980 to IAU 2006/2000A
     - 0.16 m
   * - The change of precession and nutation during the run
     - 0.013 m

The second table is why J2000 axes need an orientation even for a short run: the pole has moved
0.04 degrees since 2000, and the bulge with it.

Why gravity needs the time
--------------------------

Central gravity and J2 look the same from every side of the axis, so the position says all.
The other terms are fixed to continents and ocean basins, which turn under the orbit, and the
Sun and the Moon move. A policy for them takes the time as a third argument. The older policies
do not, and did not have to change.

Which time is it?
-----------------

Three clocks meet in one run.

* **UTC** is the civil time of the epoch. It has leap seconds.
* **TT** (and TDB, the same to 2 ms) runs evenly. Precession, nutation and the ephemerides are
  functions of it. TT = UTC + leap seconds + 32.184 s.
* **UT1** is the angle of the Earth, read as a clock. It wanders against UTC and has to be
  observed.

An error in TT hardly matters: one second moves the Moon by 1 km, and the end of an eight-hour
orbit by 0.08 mm. An error of one second in UT1 is 465 m on the equator. That is why the leap
seconds are an argument you can look up once, and UT1 - UTC is one you should care about.

The run itself counts seconds from its start. Every model gets the epoch once and adds them, so
the digits of the small number are not lost in the large one.

One matrix and a constant rate
------------------------------

Precession and nutation could be computed at every step. They are not, because 106 sines per
evaluation would cost more than all the gravity, to follow a change of 0.009 arc seconds in eight
hours. The matrix of the start is held, and the Earth turns about its pole at a constant rate.

The rate then has to be the one against the stars, 7.292115146706979e-5 rad/s. The rate of
sidereal time is a little larger, because it counts from an equinox that moves. Used with a matrix
that is held, it would add 0.04 arc seconds in eight hours.

Why one polynomial for the Moon
-------------------------------

A JPL file stores the path of a body as many short polynomials, a few days each. To use it, a
program looks up the piece for the time: a branch. The implicit integrator records the equations
once on a tape and replays it at later steps (:doc:`howto/choose_integrator`). A tape contains the
piece that was chosen when it was recorded and would use it for ever, without an error.

One polynomial over the whole run has no branch. It is also smooth, which an integrator of order 8
needs, and its derivative by time is exact. The price is a file per run.

Why the attraction of the Sun is small
--------------------------------------

The Sun pulls on the station with 6e-3 m/s², half as much as the bulge of the Earth. It pulls on
the Earth almost equally, and only the difference, 5e-7 at most, changes the orbit around the
Earth. Computed as it stands, that difference of two nearly equal numbers loses four digits.
``ThirdBodyGravity`` uses a rearrangement by Battin that never subtracts them.

Older models on purpose
-----------------------

IAU 1976 and 1980 have been replaced by IAU 2006/2000A. NASA's JEOD, one of the tools behind the orbital
check cases, uses the older ones, and in a comparison the models must be the same. In low orbit the
difference is 0.16 m after eight hours, far below what is left out otherwise: drag, solar
pressure, and the terms of the field above degree 8.
