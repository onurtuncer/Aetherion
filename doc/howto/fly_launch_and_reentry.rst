.. SPDX-License-Identifier: MIT

How to fly from the ground to orbit and back
============================================

For a flight that passes the whole atmosphere. In orbit alone, :doc:`add_drag_in_orbit` is faster.

Make the atmosphere
-------------------

It is the thermosphere of :doc:`add_drag_in_orbit`, with the US Standard Atmosphere 1976 below it:

.. code-block:: cpp

   #include <Aetherion/FlightDynamics/Policies/SpaceDragPolicies.h>
   using namespace Aetherion;

   const Environment::SolarActivity activity{.f107 = 128.8, .f107Mean = 128.8, .ap = 15.7};
   const auto air = std::make_shared<const Environment::GroundToSpaceAtmosphere>(
       Environment::MarshallThermosphere(activity, start));

``start`` is the UTC at t = 0.

Give it to the equations of motion
----------------------------------

.. code-block:: cpp

   const FlightDynamics::GroundToSpaceDragPolicy drag(air, 1.25, areaInSquareMetres, earth);

   using VF = RigidBody::VectorField<Gravity, FlightDynamics::GroundToSpaceDragPolicy>;
   const VF field(inertialParameters, gravity, drag);

``earth`` is the orientation from :doc:`set_earth_orientation`. The drag coefficient is constant. That
is fair for a blunt capsule at hypersonic speed, and not below about Mach 3.

Use it in an aerodynamic model of your own
------------------------------------------

.. code-block:: cpp

   const auto state = air->evaluate(Environment::Vec3<S>{x, y, z}, t);   // ECEF, metres
   const S dynamicPressure = 0.5 * state.density_kg_m3 * v * v;
   const S mach = v / state.speedOfSound_m_s;

``S`` may be ``double`` or an automatic-differentiation type. There is nothing to switch at any altitude.

Choose the step
---------------

The density grows by *e* every 5 to 8 km, and a capsule falls through that in seconds. Steps of
0.1 to 0.5 s are enough for a capsule of 400 kg/m²: with them its position on the ground is
good to 0.1 m.
