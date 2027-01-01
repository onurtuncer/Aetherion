.. SPDX-License-Identifier: MIT

.. _space_environment:

Forces in orbit: what matters and why
=====================================

This page explains the models behind :doc:`gravity_models`. The decisions, with the
alternatives that were rejected, are in :ref:`adr-0019`, :ref:`adr-0020`,
:ref:`adr-0021`, :ref:`adr-0022` and :ref:`adr-0023`.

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
   * - Drag, average solar activity, 0.007 m² of :math:`C_DA` per kg
     - 7e-7
     - 1200 m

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

Drag is as small as the pull of the Moon and moves the satellite 40 times as far. The Moon
pulls one way and then the other during a revolution. Drag always acts against the motion, so
it takes energy away all the time. The orbit shrinks, the satellite runs ahead, and the
distance grows with the square of the time.

Why gravity needs the time
--------------------------

Central gravity and J2 look the same from every side of the axis, so the position says all.
The other terms are fixed to continents and ocean basins, which turn under the orbit, and the
Sun and the Moon move. A policy for them takes the time as a third argument. The older policies
do not, and did not have to change.

Five metres matter
------------------

Gravity falls by 3e-6 m/s² for every metre of height. For an aircraft nobody would notice. In orbit
the error acts all the time, and the orbit answers to a wrong force with a wrong period: for a
body whose origin is 5 m from its centre of mass, gravity taken at the origin puts it 50 m off
after two hours. So gravity is always taken at the centre of mass, wherever the origin of the
body axes is.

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

Why the density is so uncertain
-------------------------------

The air above 200 km is heated by the extreme ultraviolet of the Sun, and hot air reaches
higher. At 400 km the density is 20 times larger at solar maximum than at minimum, and by day
twice that of the night. At 200 km the same factors are 2 and 1.2.

The heating cannot be measured from the ground. Models use the radio flux at 10.7 cm in its
place, which comes from the same active regions, and ``ap`` for the heat that magnetic storms
bring. That is why they are good to 15 % and no better, whatever the quality of the arithmetic.
For the orbit above, 15 % of the density is 190 m after eight hours, more than every other
error on this page together. Leave digits out of a comparison with reality, and keep them in a
comparison with another program.

When sunlight takes over
------------------------

Light carries momentum, and a square metre in full sun is pushed with 4.5 millionths of a newton.
That does not change with altitude, while the air thins out by a factor of ten every 150 km or so.
The two are equal at 500 km at solar minimum, at 660 km in an average year and at 900 km at solar
maximum.

Drag always brakes. Sunlight brakes on one half of the orbit and speeds the satellite up on the
other, so most of it cancels over a revolution. What remains comes from the shadow, which takes
away a piece of one side, and slowly makes the orbit more eccentric. On a satellite of 1000 kg with
20 m² at 800 km it is 3 m after eight hours.

The edge of the shadow is the only sharp thing in the whole environment. The Sun is half a degree
wide, so it sets for the satellite in about 10 s. A step longer than that can miss what happens in
between, whatever the order of the integrator. This is the one force here for which the step
should follow the geometry and not the smoothness of the orbit.

Why panels need their own attitude
----------------------------------

A satellite that looks at the Earth turns once in a revolution, and the Sun stays where it is. So panels that
follow the Sun meet the air with their face, then with their edge, then with their other face. A
sphere of the average area gives the right orbit over many revolutions and the wrong force at almost every
moment. It gives no torque at all, and torque is what the attitude control has to hold.

Edge on, a panel still has drag. At 400 km the molecules have a thermal speed of 1 km/s across their path,
so they brush along both sides and give up their momentum. That friction is 7 % of the drag face on.
It is also why the formula has no corner at the edge: seen from the panel the molecules
never come from one direction only.

One set of equations for all layers
-----------------------------------

The model has layers: mixed air to 105 km, gases that separate by weight above, other formulas
from 125, 170, 440 and 500 km. Written with ``if``, a tape that was recorded at 400 km would
still use the formulas for 400 km at 150 km. Here every integral is clamped to its layer, and a
choice between two values is an operation that the tape makes again each time. One tape is
therefore right from 90 km up.

Two atmospheres become one
--------------------------

Below 90 km the air is mixed by its own motion, and a table of temperatures over the altitude says all. Above,
each gas settles by its own weight, and the Sun decides how hot it is. No simple model does both, so NASA has two and
mixes them from 90 to 120 km, and Aetherion does the same.

The two agree there to 7 %, so the join hardly changes either of them. How it is done matters more
than where. A change at one altitude would be a step in the density. A mixture in straight proportion has no step and
has a kink at each end. The squared cosine has neither: it leaves one model and arrives at the
other with slope zero. The integrator and the derivatives see one smooth atmosphere.

Little happens at these altitudes in a reentry. At 120 km a capsule feels some thousandths of a metre per
second squared, and its greatest load comes near 40 km. The join matters for where the capsule lands, for
satellites in their last days, and because a run need not stop.

Older models on purpose
-----------------------

IAU 1976 and 1980 have been replaced by IAU 2006/2000A. NASA's JEOD, one of the tools behind the orbital
check cases, uses the older ones, and in a comparison the models must be the same. In low orbit the
difference is 0.16 m after eight hours, far below the uncertainty of the drag.
