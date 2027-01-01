.. SPDX-License-Identifier: MIT

.. _gravity_models:

Gravity and orbit environment: reference
========================================

Every gravity model in Aetherion, with its inputs, limits and accuracy. To use them, see
:doc:`howto/use_gravity_field`; for the reasons, :doc:`space_environment`.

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

Cost
----

One evaluation in ``double``, GCC 13 ``-O3``: field of degree 4 0.07 µs, of degree 8 0.18 µs,
Sun and Moon together 0.07 µs. The orientation is computed once per run.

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

No result has been compared with NASA's histories of the orbital cases yet (:ref:`adr-0018`).
