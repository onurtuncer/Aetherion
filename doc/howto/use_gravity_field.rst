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

   const FlightDynamics::SphericalHarmonicGravityPolicy gravity(field, earth);
   using VF = RigidBody::VectorField<FlightDynamics::SphericalHarmonicGravityPolicy>;
   const RigidBody::SixDoFStepper<VF> stepper(VF(inertialParameters, gravity));

For an orbit given in J2000 axes at a real date, build ``earth`` as in
:doc:`set_earth_orientation` instead.

This stepper is the implicit one. For an orbit the explicit integrator of order 8 is
faster and more accurate: :doc:`choose_integrator`.

Add the gravity-gradient torque
-------------------------------

Wrap the policy and give the inertia about the centre of mass:

.. code-block:: cpp

   using Gravity =
       FlightDynamics::WithGravityGradient<FlightDynamics::SphericalHarmonicGravityPolicy>;
   const Gravity withTorque{.base = gravity, .inertia_kg_m2 = inertia, .mu = field->mu()};

If the centre of mass is not the body origin, give its position in the
``InertialParameters``. Gravity is evaluated and acts at the centre of mass. Drag and sunlight
act where you tell them to: :doc:`add_drag_in_orbit`, :doc:`add_solar_radiation`.

Related guides
--------------

* :doc:`set_earth_orientation` for J2000 axes and a real date.
* :doc:`add_sun_and_moon`.
* :doc:`add_drag_in_orbit`.
* :doc:`add_solar_radiation`.
* Every model, limit and constant: :doc:`../gravity_models`.
