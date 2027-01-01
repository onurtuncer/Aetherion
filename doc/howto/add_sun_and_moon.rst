.. SPDX-License-Identifier: MIT

How to add the Sun and the Moon
===============================

Write their paths into a file
-----------------------------

The file must cover the time of your run with some margin at both ends. The tool needs
Python and a JPL ephemeris from PyPI, ``de405`` or ``de421``:

.. code-block:: bash

   pip install numpy jplephem de421
   python3 tools/ephemeris/make_arc.py --ephemeris de421 --start 2026-03-01 --days 10 \
       --out my_arc.txt

For the epoch of NASA's orbital cases, use ``data/ephemeris/de405_2007-11-19.txt``.

Wrap your gravity policy
------------------------

``gravity`` is the policy of :doc:`use_gravity_field`, with its orientation in J2000 axes
(:doc:`set_earth_orientation`).

.. code-block:: cpp

   #include <Aetherion/FlightDynamics/Policies/SpaceGravityPolicies.h>
   using namespace Aetherion;
   using namespace std::chrono;

   const auto arcs = Environment::ReadEphemerisArcs("my_arc.txt");   // the Sun, the Moon

   using Gravity =
       FlightDynamics::WithThirdBodies<FlightDynamics::SphericalHarmonicGravityPolicy>;
   Gravity withBodies{.base = gravity};
   withBodies.bodies = {
       {std::make_shared<const Environment::EphemerisArc>(arcs[0]), 1.32712440018e20},
       {std::make_shared<const Environment::EphemerisArc>(arcs[1]), 4.9028e12}};
   withBodies.epoch_s = Environment::EphemerisTime(start, 37);   // start: UTC at t = 0

Give ``EphemerisTime`` the same start and leap seconds as the orientation.

To have the gravity-gradient torque as well, wrap once more:
``WithGravityGradient<Gravity>``.

If the run stops with ``std::out_of_range``
-------------------------------------------

It left the window of the file. The message names the body and the window in seconds past
J2000. Write a longer file, or correct ``epoch_s``.
