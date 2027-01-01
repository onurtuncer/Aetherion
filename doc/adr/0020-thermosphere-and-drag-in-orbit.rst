.. SPDX-License-Identifier: MIT
.. _adr-0020:

ADR-0020: Thermosphere and drag in orbit
========================================

:Status: Accepted, implemented, compared with the NASA cases
:Date: 2027-01-01
:Depends on: :ref:`adr-0002`, :ref:`adr-0004`, :ref:`adr-0018`, :ref:`adr-0019`

Context
-------

The atmosphere of Aetherion is the US Standard Atmosphere 1976 up to 86 km. Orbits need the
density from 90 km up, which depends on the Sun, the magnetic field, the time and the place.
NASA's orbital cases use the Marshall Engineering Thermosphere (MET).

Decision
--------

**Model.** ``Environment::MarshallThermosphere`` is MET Version 2.0, written from its report,
NASA/TM-2002-211786. The code in NASA's JEOD has a licence of its own and was used only to
compare results.

**Two misprints.** Equation (11) of the report has a positive exponential and equation (20) the
same angle twice. Both are taken as in Jacchia's report 313, and JEOD has them so too.

**No branches.** Each of the three layers is an integral whose ends are clamped to the layer,
and the remaining choices are conditional expressions on the tape (``detail::SelectLess``). A
kept tape stays valid when the satellite changes the layer.

**No angles where a direction will do.** The hour angle of the Sun enters only by sine and
cosine, which come from the position and the direction of the Sun. Nothing wraps at 180 degrees.

**Quadrature.** All gases share one integral of :math:`g/(RT)`, because only the molar mass
differs between them. It is done by Gauss-Legendre with 6, 6 and 16 points, the last in the
square root of the height. The error of the density is below 1e-7 up to 500 km and 3e-5 at
2000 km.

**Wind.** The air turns with the Earth and has no other wind.

**Point.** The force acts at one fixed point of the body, by default the origin, with the density
and the velocity there. A moving centre of pressure needs a model of the surfaces, which is another
policy.

**Limits.** Below 90 km ``double`` evaluations throw, and the integrators evaluate every step in
``double``. A step between this model and the US 1976 one is not made smooth: the two differ
between 86 and 90 km, and no case needs the transition yet.

Alternatives
------------

* *NRLMSISE-00 or NRLMSIS 2.* Better in composition and below 120 km. The density in orbit has
  the same uncertainty, and a comparison with NASA would measure the difference of the models.
  The drag policy can take a second model when one is needed.
* *An exponential atmosphere.* Fast, and wrong by a factor of 20 over a solar cycle.
* *A table in altitude and exospheric temperature.* Faster, with an interpolation error and
  a branch for every cell.

Evidence
--------

* 18 points from 95 to 2000 km in two seasons agree with the same equations written with
  branches, angles and adaptive quadrature, to 1e-7 in density and 1e-6 K.
* One tape, recorded at 400 km, gives value and gradient in every layer.
* Against JEOD at 132 random places on 20 November 2007, 100 to 1000 km: at most 0.8 % in
  density and 1.4 K. JEOD counts 1 January as day 1 and takes whole days; the report counts days
  since 1 January. With the count of JEOD the difference is 0.08 % and 0.05 K. The rest is its
  older formula for the Sun.
* Eight hours of the ISS end 0.04 mm from an integration with SciPy and ERFA. Drag moves the end
  by 1270 m.
* With drag and sunlight 2 m from the centre of mass, an hour of flight is the same to 1e-7 m and
  3e-9 in attitude wherever the origin of the body axes is. Without their torque the attitude is
  another one altogether.
* One evaluation takes 0.75 µs (GCC 13 ``-O3``).

NASA's histories of the orbital cases use the count of JEOD too. ``DayCount::WholeDaysFromOne``
gives it, for comparisons only. With it the density of cases 5A to 5C is NASA's to 0.06 % and the
temperature to 0.001 K, and the cases with drag agree to 1 m (:ref:`orbital_cases`).
