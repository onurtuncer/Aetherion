.. SPDX-License-Identifier: MIT
.. _adr-0019:

ADR-0019: Gravity models for spaceflight
========================================

:Status: Accepted, implemented except for the NASA comparisons (see `Implementation`_)
:Date: 2026-12-31
:Depends on: :ref:`adr-0002`, :ref:`adr-0004`, :ref:`adr-0018`

Context
-------

Aetherion has central gravity and J2. The orbital cases of :ref:`adr-0018` need
more: fields of degree 4 and 8, the torque of the gravity gradient, and the Sun
and the Moon.

The interface stands in the way. A ``GravityPolicy`` gets the pose and the mass.
That is enough for central gravity and J2, which look the same from every side of
the polar axis. Terms with order :math:`m > 0` are fixed to the turning Earth, and
the Sun and the Moon move, so both need the time.

Decision
--------

**Field.** ``Environment::SphericalHarmonicField`` holds fully normalised
coefficients with the gravitational parameter and the radius they belong to. A model
is one object, because mixing the coefficients of one model with the constants of
another is an error that no test of the evaluator finds. It is evaluated in
body-fixed axes with Cunningham's recurrences in normalised form, which are regular
at the poles, and for ``double`` and ``CppAD::AD<double>``.

**Models.** GEM-T1 to degree 8 is built in, with the constants of the NASA cases.
Every other published Earth or Moon model is read from its ICGEM file. The files are
not in the repository; they are large and have terms of their own. The reader refuses
time-variable and unnormalised models instead of reading a part of them.

**Time.** A gravity policy may take the time as a third argument. Policies without it
stay valid, and callers use ``GravityWrench`` for both. The numbers of the existing
models do not change.

**Rotation.** ``BodyOrientation`` is a uniform rotation about the pole after a constant
matrix from the inertial axes to the pole of date. Its defaults are the convention of
the atmospheric models. The constant matrix carries precession and nutation for
J2000 axes. Over the eight hours of a NASA case the pole moves by less than 0.1
arc seconds.

**Epoch.** ``Environment::ComputeEarthOrientation`` gives that matrix, the angle and the
polar motion at a UTC time, by IAU 1976 precession, IAU 1980 nutation and GMST 1982. They
are the models of NASA's JEOD, which leaves out two terms of the equation of the
equinoxes, 0.003 arc seconds or 8 cm on the ground. Leap seconds, UT1 - UTC and the pole are arguments: they
are observations, and a table in the library would be out of date. The rate is the one
against inertial space, 7.292115146706979e-5 rad/s, which is also the constant of NASA's
orbital cases, because the equinox of the held matrix does not move.

**Torque.** ``WithGravityGradient<Base>`` adds
:math:`\frac{3\mu}{r^5}\,\mathbf r_B\times\mathbf I\,\mathbf r_B` to any gravity
policy. The torque of the oblateness is left out; it is about 1e-3 of this one.

**Sun and Moon.** ``WithThirdBodies<Base>`` adds the attraction of other bodies, as
point masses, to any gravity policy. ``Environment::ThirdBodyGravity`` evaluates it in
Battin's form, without the difference of two nearly equal terms.

**Ephemerides.** ``Environment::EphemerisArc`` is the path of one body over the time of
a run as *one* Chebyshev polynomial per axis. An ephemeris file has a polynomial for
every few days, and to choose between them is a branch on the time: a tape that the
stepper keeps would go on with the polynomial of its first step. One polynomial has no
branch and is smooth. ``tools/ephemeris/make_arc.py`` fits it to a JPL ephemeris and
stops at a given error. Outside its window an arc throws instead of extrapolating. A
tape cannot check that, but the implicit stepper evaluates every accepted step in
``double`` too, so a run past the end stops there as well.

Alternatives and consequences
-----------------------------

* *Extend* ``J2GravityPolicy`` *by J3 and J4.* Zonal terms need no time, but no NASA
  case is limited to them.
* *Give every gravity policy the time.* Simpler, but it breaks every policy written
  outside this repository for no gain.
* *Rotate the state into ECEF.* The equations of motion would then need the Coriolis
  terms, and the comparison with the atmospheric cases would be lost.
* *Read the JPL files in C++.* They have 50 MB and more for 200 years, and the branch
  above. A run needs some days.
* *An analytical series for the Sun and the Moon.* It needs no data, but the short ones
  are off by hundreds of kilometres, and the long ones are larger than an arc.
* *IAU 2006/2000A.* The current standard, and 0.16 m better after eight hours in low
  orbit. It has 1365 terms of nutation, and a comparison with NASA would measure the
  difference of the models.
* *Precession and nutation at every step.* 106 sines per evaluation for 13 mm.
* *EGM2008 built in.* It is the better field. The NASA cases use GEM-T1, and a
  comparison with another field would measure the difference of the fields.

The first slice took the position of the body origin for that of the centre of mass. For
the ISS model, whose centre of mass is 5 m from its origin, that is an error of about
1e-5 m/s\ :sup:`2`. The fourth slice below corrects it.

Implementation
--------------

2026-12-31, the first slice: the field, GEM-T1, the ICGEM reader, the policy with
time, the rotation and the gradient torque.

Evidence:

* The coefficients come from Table 74 of NASA/TM-2015-218675, Volume II. They agree
  with GEM-T1 in NASA's JEOD, except that JEOD has the IERS values of C(2,1) and
  S(2,1), which NASA's cases set to zero, and two more digits of C(2,0).
* Acceleration and potential at four points, one of them near the pole, agree with an
  independent 40-digit evaluation to 2e-14 m/s\ :sup:`2` and 1e-15.
* The derivative of the acceleration is symmetric and free of divergence.
* With the same coefficients the field reproduces ``CentralGravity`` and ``J2``.
* Over one revolution of the NASA ISS orbit in steps of 20 s the energy varies by
  47 m\ :sup:`2`/s\ :sup:`2` and the Jacobi integral by 0.008, so time, frame and
  sign are right in the stepper.
* The gradient torque equals the sum over the two weights of a dumbbell.

One evaluation takes 0.07 µs at degree 4 and 0.18 µs at degree 8 (GCC 13 ``-O3``).

2027-01-01, the second slice: the Sun and the Moon. ``data/ephemeris`` has an arc of
DE405, the ephemeris of NASA's case 4, for four days about the epoch of the cases.

Evidence:

* The arc is within 0.1 m of DE405. ERFA's analytical series, which share nothing with
  it, agree to 1.5 km for the Sun and 5 km for the Moon, the accuracy of those series.
* The acceleration agrees with a 40-digit evaluation to 1e-21 m/s\ :sup:`2` for the
  Sun and the Moon, whose attraction in low orbit is about 1e-6.
* Its derivative by position, from CppAD, is symmetric and free of divergence; the one
  by time agrees with finite differences. A tape made at one time is right at another.
* The set-up of case 4, eight hours of the ISS, was integrated with jplephem and SciPy
  and none of this code. ``DOP853`` in steps of 30 s ends 0.0013 mm from it, the
  implicit stepper in steps of 10 s 6.5 mm, on one tape. The two bodies move the end by
  26 m.
* DE421 instead of DE405 moves that end by 0.0005 mm. NASA's report lists 32 leap
  seconds for the epoch, and there were 33; that moves it by 0.08 mm. Neither can
  explain a difference from the NASA history.

Both bodies together take 0.07 µs per evaluation.

2027-01-01, the third slice: the orientation of the Earth from UTC.

Evidence:

* The matrix agrees with ERFA to 1e-8 arc seconds in 1980, 2007 and 2026. ERFA's
  ``gst94`` is not used for it: it takes the nutation at UT1 and is 6e-5 off.
* Eight hours of the ISS with GEM-T1 to degree 8, the Sun and the Moon end 13 mm from an
  integration with SciPy, jplephem and ERFA that takes a new matrix at every evaluation.
  The same script gives 13 mm for holding the matrix, so nothing else is left over.
* Without precession and nutation the end is off by 1060 m.

NASA's report says that polar motion is a constant in the cases and does not give it. A
comparison has to find it; 0.2 arc seconds move the end by 1 m.

2027-01-01, the fourth slice: ``VectorField`` gives every gravity policy the position of the
centre of mass. The policies did not change.

Evidence:

* A tumbling body of 400 t was flown for two hours twice, with its origin at the centre of mass
  and 5 m away. The two end 52 m apart with gravity at the origin and 1e-7 m with gravity at the
  centre of mass.
* Vehicles whose origin is their centre of mass, the F-16 at its reference loading among them, give
  the same results as before. The two-stage rocket ends 200 s of flight 0.8 m from where it did.

Not done:

#. The comparison with the NASA histories of cases 2, 3A, 3B, 4, 7, 8 and 10. No
   orbital case is verified yet: the reference of case 4 above is our own.
