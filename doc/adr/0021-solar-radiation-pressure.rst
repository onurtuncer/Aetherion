.. SPDX-License-Identifier: MIT
.. _adr-0021:

ADR-0021: Solar radiation pressure
==================================

:Status: Accepted, implemented
:Date: 2027-01-01
:Depends on: :ref:`adr-0002`, :ref:`adr-0004`, :ref:`adr-0019`, :ref:`adr-0020`

Context
-------

Sunlight presses on a satellite with 4.5e-6 N/m\ :sup:`2`. Above 500 to 900 km, depending on the
activity of the Sun, that is more than the drag. It is the last force of its size that was missing.
In the shadow of the Earth it is zero, and the change between the two is the difficult part: an
integrator sees a kink, and a tape sees a branch.

Decision
--------

**Force.** ``Environment::SolarPressure`` is that of a sphere: along the line from the Sun, with the
inverse square of the distance, times the visible fraction of the Sun. A coefficient and an area
belong to the satellite. It acts at one fixed point of the body, by default the origin.

**Shadow.** ``Environment::SunlitFraction`` takes the Sun and the Earth as two disks in the sky of
the satellite and computes the area that they share, as in Montenbruck and Gill. It covers the
umbra, the penumbra and the ring beyond 1.4 million km.

**No branch.** The separation of the disks is clamped to the range in which they cross, and the
same formula gives exactly all and nothing at its ends. The clamp stops a relative 1e-9 before
them, where the derivative of the arc cosine would be infinite.

**Policy.** ``WithSolarRadiation<Base>`` wraps an aerodynamic policy, as ``WithThirdBodies`` wraps a
gravity policy. The vector field keeps its four policies.

Alternatives
------------

* *A cylinder for the shadow.* Simple, and a jump instead of an edge of 10 s: no derivative, and an
  error that depends on where the step happens to fall.
* *A fifth policy in the vector field.* Every user of ``VectorField`` would see it.
* *Panels with their own attitude.* Needed for torques and for satellites with large arrays. It can
  be another policy; the shadow and the pressure stay.
* *Stop the integrator at the edge.* Exact with long steps, but the steppers have a fixed step and
  the edges would have to be found first.

Limits
------

* The Earth is a sphere of its equatorial radius without air. The flattening and the refraction
  move the edge by a few seconds.
* The Moon casts no shadow.
* Light reflected by the Earth is left out. In low orbit it can reach a third of the direct light.

Evidence
--------

* 24 points across the edge at 400 km, 800 km, in geostationary orbit and at the Moon agree to 1e-3
  with rays sent to the points of the Sun's disk.
* A tape made in sunlight gives value and derivative in the penumbra and in the umbra.
* Eight hours at 800 km, five times through the shadow, with 26 m\ :sup:`2` for 1000 kg: ``DOP853``
  in steps of 10 s ends 0.6 mm from an integration with SciPy, in steps of 2 s 0.05 mm. The implicit
  stepper in steps of 10 s ends 0.14 mm from it, on one tape. The light moves the end by 3.2 m.
* One evaluation takes 0.08 µs (GCC 13 ``-O3``).

None of NASA's orbital cases has this force.
