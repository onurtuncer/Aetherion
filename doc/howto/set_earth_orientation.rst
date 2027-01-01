.. SPDX-License-Identifier: MIT

How to set the Earth's orientation for a date
=============================================

Do this when the initial state is in J2000 axes, as orbits usually are, and the run uses a
gravity field that turns with the Earth.

Build the orientation from UTC
------------------------------

.. code-block:: cpp

   #include <Aetherion/FlightDynamics/Policies/SpaceGravityPolicies.h>
   using namespace Aetherion;
   using namespace std::chrono;

   const auto start = sys_days{year{2026} / 3 / 2} + 6h;   // UTC at t = 0
   const auto earth = FlightDynamics::BodyOrientation::Earth(start, 37);

   const FlightDynamics::SphericalHarmonicGravityPolicy gravity(field, earth);

The second argument is TAI - UTC, the leap seconds: 33 from 2006, 34 from 2009, 35 from
July 2012, 36 from July 2015, 37 from 2017. Look up later changes in IERS Bulletin C.

Add the observed part
---------------------

UT1 - UTC and the position of the pole are measured, not computed. Take them from
`IERS Bulletin A or B <https://www.iers.org/IERS/EN/Publications/Bulletins/bulletins.html>`_:

.. code-block:: cpp

   const auto earth = FlightDynamics::BodyOrientation::Earth(
       start, 37, {.ut1MinusUtc_s = 0.1, .poleX_arcsec = 0.15, .poleY_arcsec = 0.35});

Without them an eight-hour low orbit ends about 1 m away.

Split runs of more than a day
-----------------------------

The orientation is exact at ``t = 0`` and drifts from there, by 1 m on the ground after a
day and 22 m after a week. For a longer run, build a new policy every day and continue from
the last state with the time set back to zero.

Get a position in ECEF
----------------------

.. code-block:: cpp

   const Eigen::Vector3d ecef = earth.fixedFromInertial(t) * state.g.p;
