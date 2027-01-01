.. SPDX-License-Identifier: MIT

How to fly in a spherical-harmonic gravity field
================================================

For orbits, where the J2 term alone is not enough. The reasons for the design are in
:ref:`adr-0019`.

Choose a field
--------------

GEM-T1, the field of the NASA orbital check cases, is built in to degree and order 8:

.. code-block:: cpp

   #include <Aetherion/Environment/SphericalHarmonicGravity.h>
   using Aetherion::Environment::SphericalHarmonicField;

   const auto field =
       std::make_shared<const SphericalHarmonicField>(SphericalHarmonicField::GemT1(8));

For another model, such as EGM2008 or a lunar one, download its ``.gfc`` file from the
`ICGEM <https://icgem.gfz.de/>`_ service and give the degree you need:

.. code-block:: cpp

   const auto field = std::make_shared<const SphericalHarmonicField>(
       SphericalHarmonicField::FromIcgem("EGM2008.gfc", 20));

The field brings its own gravitational parameter and radius. Use ``field->mu()``
wherever else the run needs one, for example to compute a circular speed.

Put it into the equations of motion
-----------------------------------

.. code-block:: cpp

   #include <Aetherion/FlightDynamics/Policies/SpaceGravityPolicies.h>
   using namespace Aetherion;

   FlightDynamics::BodyOrientation earth;   // ECEF = ECI at t = 0
   earth.angle0_rad = greenwichAngle;       // or the angle at the start of your time

   const FlightDynamics::SphericalHarmonicGravityPolicy gravity(field, earth);
   using VF = RigidBody::VectorField<FlightDynamics::SphericalHarmonicGravityPolicy>;
   const RigidBody::SixDoFStepper<VF> stepper(VF(inertialParameters, gravity));

If your inertial axes are J2000 and not those of the pole of date, set
``earth.poleFromInertial`` to the precession and nutation matrix of the epoch.

This stepper is the implicit one. For an orbit the explicit integrator of order 8 is
faster and more accurate: :doc:`choose_integrator`.

Add the gravity-gradient torque
-------------------------------

Wrap the policy and give the inertia about the centre of mass:

.. code-block:: cpp

   using Gravity =
       FlightDynamics::WithGravityGradient<FlightDynamics::SphericalHarmonicGravityPolicy>;
   const Gravity withTorque{.base = gravity, .inertia_kg_m2 = inertia, .mu = field->mu()};

Put the body origin at the centre of mass in such a run. The field is evaluated at the
origin.

Add the Sun and the Moon
------------------------

Write their paths over the time of your run into a file, with some margin at both ends.
This needs Python and the JPL ephemeris from PyPI, ``de405`` or ``de421``:

.. code-block:: bash

   pip install numpy jplephem de421
   python3 tools/ephemeris/make_arc.py --ephemeris de421 --start 2026-03-01 --days 10 \\
       --out my_arc.txt

``data/ephemeris/de405_2007-11-19.txt`` covers the epoch of the NASA orbital cases. A
longer window needs a higher degree and so more time per step: 13 for the Moon over 10
days, 58 over 60 days.

Then wrap the policy:

.. code-block:: cpp

   const auto arcs = Environment::ReadEphemerisArcs("my_arc.txt");   // Sun, Moon

   using Gravity =
       FlightDynamics::WithThirdBodies<FlightDynamics::SphericalHarmonicGravityPolicy>;
   Gravity withBodies{.base = gravity};
   withBodies.bodies = {
       {std::make_shared<const Environment::EphemerisArc>(arcs[0]), 1.32712440018e20},
       {std::make_shared<const Environment::EphemerisArc>(arcs[1]), 4.9028e12}};

   using namespace std::chrono;
   withBodies.epoch_s =   // the time of t = 0: 2026-03-02 06:00 UTC, 37 leap seconds
       Environment::EphemerisTime(sys_days{year{2026} / 3 / 2} + 6h, 37);

The inertial axes of the run must then be J2000, so the field needs
``earth.poleFromInertial`` as above. A run that leaves the window of the file throws
``std::out_of_range``. Wrappers nest: ``WithGravityGradient<WithThirdBodies<...>>`` is a
gravity policy as well.
