.. SPDX-License-Identifier: MIT

.. _gravity_models:

Gravity and orbit environment: reference
========================================

Every gravity model in Aetherion and the atmosphere of low orbits, with inputs, limits and
accuracy. To use them, see :doc:`howto/use_gravity_field`, :doc:`howto/add_drag_in_orbit` and
:doc:`howto/fly_launch_and_reentry`; for the reasons, :doc:`space_environment`.

Policies
--------

In ``Aetherion::FlightDynamics``. Each returns a wrench at the centre of mass in body axes.

.. list-table::
   :header-rows: 1
   :widths: 34 12 54

   * - Policy
     - Time
     - Model
   * - ``ZeroGravityPolicy``
     - no
     - None.
   * - ``CentralGravityPolicy``
     - no
     - Point mass ``mu``.
   * - ``J2GravityPolicy``
     - no
     - Point mass and J2. The inertial z axis is the axis of the Earth.
   * - ``SphericalHarmonicGravityPolicy``
     - yes
     - ``SphericalHarmonicField`` turned by a ``BodyOrientation``.
   * - ``WithGravityGradient<Base>``
     - as ``Base``
     - Adds the torque :math:`3\mu/r^5\;\mathbf r_B\times\mathbf I\,\mathbf r_B`.
   * - ``WithThirdBodies<Base>``
     - yes
     - Adds other bodies as point masses. No torque.

All accept ``double`` and ``CppAD::AD<double>`` for pose, mass and time. The wrappers nest in
any order.

Headers: ``FlightDynamics/Policies/GravityPolicies.h`` for the first three,
``SpaceGravityPolicies.h`` for the others.

Fields
------

``Environment::SphericalHarmonicField``, fully normalised coefficients, body-fixed axes.

.. list-table::
   :header-rows: 1
   :widths: 30 70

   * - Source
     - Contents
   * - ``GemT1(maxDegree = 8)``
     - GEM-T1 to degree 8, with :math:`\mu` = 3.98600436e14 m³/s² and *a* = 6378137 m. Throws
       ``std::invalid_argument`` above 8.
   * - ``FromIcgem(file, maxDegree)``
     - A static, fully normalised model in an ICGEM ``.gfc`` file. Time-variable and
       unnormalised models are refused.

Orientation of the Earth
------------------------

``Environment::ComputeEarthOrientation(utc, taiMinusUtc, observed)``, and
``FlightDynamics::BodyOrientation::Earth`` with the same arguments.

.. math::

   \mathbf r_{ECEF} = \mathbf W\,\mathbf R_3(\theta_0 + \omega t)\,\mathbf N\mathbf P\;
   \mathbf r_{J2000}

.. list-table::
   :header-rows: 1
   :widths: 30 70

   * - Part
     - Model
   * - **P**, precession
     - IAU 1976
   * - **N**, nutation
     - IAU 1980, 106 terms
   * - :math:`\theta_0`, apparent sidereal time
     - GMST 1982, equation of the equinoxes of 1994
   * - :math:`\omega`
     - 7.292115146706979e-5 rad/s
   * - **W**, polar motion
     - ``poleX_arcsec``, ``poleY_arcsec``; default zero
   * - UT1
     - ``ut1MinusUtc_s``; default zero

**P**, **N** and **W** are held at their values of t = 0. Distance on the ground from the
same models evaluated at the time itself:

.. list-table::
   :header-rows: 1
   :widths: 40 30 30

   * - Run
     - Angle
     - Distance
   * - 8 hours
     - 0.009"
     - 0.3 m
   * - 1 day
     - 0.035"
     - 1.1 m
   * - 1 week
     - 0.70"
     - 22 m

From the current models, IAU 2006/2000A in GCRS axes, the matrix differs by 0.025" in 2007
and 0.046" in 2026.

A ``BodyOrientation`` made by hand defaults to the axes of the atmospheric cases: ECEF and
ECI coincide at t = 0, and the rate is that of WGS-84, 7.292115e-5 rad/s.

Sun and Moon
------------

.. list-table::
   :header-rows: 1
   :widths: 36 64

   * - Name
     - Meaning
   * - ``EphemerisTime(utc, taiMinusUtc)``
     - Seconds past J2000 in TDB, with TT for TDB (below 2 ms)
   * - ``EphemerisArc``
     - Path of one body from the Earth's centre, in metres, in the axes of the source. For
       ``double``, ``position`` throws ``std::out_of_range`` outside the window.
   * - ``ReadEphemerisArcs(file)``
     - All arcs of a file. Throws ``std::runtime_error`` with file and line.
   * - ``ThirdBodyGravity(r, s, mu)``
     - Acceleration against the Earth's centre
   * - ``ThirdBody{path, mu_m3_s2}``
     - One entry of ``WithThirdBodies::bodies``
   * - ``WithThirdBodies::epoch_s``
     - Ephemeris time of t = 0

Gravitational parameters of NASA's orbital cases: Sun 1.3271244e20, Moon 4.90266e12 m³/s².

Ephemeris file
~~~~~~~~~~~~~~

Text, written by ``tools/ephemeris/make_arc.py``. Lines that begin with ``#`` or ``source``
are skipped.

.. code-block:: text

   arc NAME BEGIN END DEGREE
   x0 y0 z0
   ...

``BEGIN`` and ``END`` are ephemeris times. ``DEGREE`` + 1 lines follow, the coefficients of
the Chebyshev polynomials T0, T1, ... over that window in metres.

.. list-table:: Options of ``make_arc.py``
   :header-rows: 1
   :widths: 25 20 55

   * - Option
     - Default
     - Meaning
   * - ``--ephemeris``
     - ``de405``
     - Python package with the JPL data
   * - ``--start``
     - required
     - First day, 0 h TDB
   * - ``--days``
     - 4
     - Length of the window
   * - ``--tolerance``
     - 0.1
     - Largest error against the source [m]
   * - ``--out``
     - required
     - File to write

The degree grows with the window: for the Moon 13 over 10 days and 58 over 60 days.

Thermosphere
------------

``Environment::MarshallThermosphere(activity, utc)``, NASA's Marshall Engineering
Thermosphere, Version 2.0 (NASA/TM-2002-211786).

.. list-table::
   :header-rows: 1
   :widths: 36 64

   * - Name
     - Meaning
   * - ``SolarActivity::f107``
     - 10.7 cm flux of the day before, in 1e-22 W/m²/Hz. Must be positive.
   * - ``SolarActivity::f107Mean``
     - Mean over 162 days about the day. Must be positive.
   * - ``SolarActivity::ap``
     - Linear planetary index, 6 to 7 hours before. Not negative. Not Kp.
   * - ``evaluate(ecef, t)``
     - ``density_kg_m3``, ``temperature_K``, ``exosphericTemperature_K``, ``pressure_Pa``. For ``double``, throws
       ``std::out_of_range`` below 90 km.
   * - ``ThermosphereDragPolicy(air, cd, area_m2, orientation, point_m)``
     - Force :math:`-\tfrac12\rho\,C_D A\,|\mathbf v|\,\mathbf v` at ``point_m``, a fixed point of the
       body (default: the origin), with its velocity against air that turns with the Earth, and
       the moment about the origin. No other wind.

The model is made for 90 km to 2500 km and continues above with the same formulas. Like other
models of its kind it is good to about 15 %. Activity is constant over a run. A third argument,
``DayCount::WholeDaysFromOne``, counts the days as NASA's programs do, for comparisons with them.

Density in kg/m³ on 20 November at 17° N, mean over the longitudes:

.. list-table::
   :header-rows: 1
   :widths: 25 25 25 25

   * - Altitude
     - Minimum
     - Mean
     - Maximum
   * - 200 km
     - 1.8e-10
     - 3.1e-10
     - 4.2e-10
   * - 300 km
     - 8.0e-12
     - 2.6e-11
     - 5.7e-11
   * - 400 km
     - 7.1e-13
     - 3.9e-12
     - 1.4e-11
   * - 500 km
     - 8.9e-14
     - 7.9e-13
     - 4.0e-12
   * - 700 km
     - 6.7e-15
     - 5.1e-14
     - 5.0e-13

From the ground to space
------------------------

``Environment::GroundToSpaceAtmosphere(thermosphere)``, for launch and reentry (:ref:`adr-0022`).

.. list-table::
   :header-rows: 1
   :widths: 36 64

   * - Altitude
     - Model
   * - Below the ellipsoid
     - Sea level
   * - 0 to 90 km
     - US Standard Atmosphere 1976, no wind
   * - 90 to 120 km
     - Both, mixed with the squared cosine of Earth-GRAM
   * - From 120 km
     - ``MarshallThermosphere``

.. list-table::
   :header-rows: 1
   :widths: 36 64

   * - Name
     - Meaning
   * - ``evaluate(ecef, t, offsets)``
     - ``density_kg_m3``, ``temperature_K``, ``pressure_Pa``, ``speedOfSound_m_s``. Never throws.
       ``offsets`` is optional: an ``AtmosphereOffsets`` for a day that is warmer or has another pressure at sea
       level. It acts below 90 km and fades out to 120 km.
   * - ``GroundToSpaceDragPolicy(air, cd, area_m2, orientation, point_m)``
     - As ``ThermosphereDragPolicy``, at every altitude.

Sunlight
--------

.. list-table::
   :header-rows: 1
   :widths: 36 64

   * - Name
     - Meaning
   * - ``SunlitFraction(r, s)``
     - Visible part of the Sun's disk, 1 in sunlight and 0 in the umbra. ``r`` satellite, ``s`` Sun,
       both from the Earth's centre in the same axes.
   * - ``SolarPressure(r, s)``
     - Force in N for each m² at a coefficient of 1, away from the Sun
   * - ``WithSolarRadiation<Base>``
     - Adds ``cr * area_m2 * SolarPressure`` to an aerodynamic policy, at ``point_m`` with its
       moment about the origin. Members ``base``, ``sun``, ``epoch_s``, ``cr``, ``area_m2``,
       ``point_m`` (default: the origin).

Panels are below. Pressure at one astronomical unit: 1361 W/m² over the speed of light, 4.54e-6 N/m². Radius of the
Sun 6.957e8 m. The Earth is a sphere of 6378137 m without air; the Moon casts no shadow; light from
the Earth is left out.

Solar panels
------------

``WithSolarPanels<Base, Air>(base, panels, air, orientation, sun, epoch_s)`` adds flat panels to the
policy of the body (:ref:`adr-0023`). ``Air`` is ``MarshallThermosphere`` by default and can be
``GroundToSpaceAtmosphere``; ``nullptr`` is no drag on the panels.

.. list-table:: Members of ``SolarPanel``, vectors in body axes
   :header-rows: 1
   :widths: 24 22 54

   * - Member
     - Default
     - Meaning
   * - ``area_m2``
     - 0
     - Area of one side
   * - ``centre_m``
     - origin
     - Where the forces act, from the body origin
   * - ``hinge``
     - y axis
     - Axis of turning. Need not be a unit vector
   * - ``normal``
     - z axis
     - Normal at angle zero if the panel does not follow the Sun. Its part along the hinge is removed
   * - ``followsSun``
     - ``true``
     - Faces the Sun as well as the hinge allows
   * - ``angle_rad``
     - 0
     - Turned on from there, right-handed about the hinge
   * - ``lightSpecular``, ``lightDiffuse``
     - 0.05, 0.15
     - Parts of the light reflected as from a mirror and to all sides. The rest is absorbed
   * - ``airSpecular``
     - 0
     - Part of the molecules that bounce as from a mirror
   * - ``temperature_K``
     - 300
     - Of the panel, for the molecules that leave it

Throws ``std::invalid_argument`` without a Sun and for a hinge of no length, a normal along the hinge,
parts that are negative or more than 1 together, a negative area and a temperature that is not positive.

Drag coefficient of a panel at 400 km and average activity: 2.15 face to the flow, 1.49 at 45
degrees, 0.15 edge on, all on the area of one side.

Cost
----

One evaluation in ``double``, GCC 13 ``-O3``: field of degree 4 0.07 µs, of degree 8 0.18 µs,
Sun and Moon together 0.07 µs, thermosphere 0.75 µs,
sunlight 0.08 µs, two panels 1.1 µs with their air. The orientation is computed once per run.

Verification
------------

.. list-table::
   :header-rows: 1
   :widths: 40 60

   * - What
     - Against
   * - Field
     - 40-digit evaluation, 2e-14 m/s²
   * - Third bodies
     - 40-digit evaluation, 1e-21 m/s²
   * - Ephemeris arc
     - DE405 through jplephem, 0.1 m
   * - Orientation
     - ERFA, 1e-8"
   * - Eight hours of the ISS, Sun and Moon
     - SciPy with jplephem, 0.0013 mm
   * - Eight hours of the ISS, everything
     - SciPy with jplephem and ERFA, 13 mm, from holding **P** and **N**

   * - Thermosphere
     - Same equations by adaptive quadrature: 1e-7 to 500 km, 3e-5 at 2000 km
   * - Thermosphere
     - NASA's JEOD: 0.8 %, and 0.08 % with its count of the days (:ref:`adr-0020`)
   * - Eight hours of the ISS with drag
     - SciPy with ERFA, 0.04 mm
   * - Shadow
     - Rays to the disk of the Sun, 1e-3
   * - Eight hours at 800 km with sunlight
     - SciPy with rays, 0.05 mm in steps of 2 s

NASA's 26 orbital check cases are in :doc:`examples/orbital_cases`.
