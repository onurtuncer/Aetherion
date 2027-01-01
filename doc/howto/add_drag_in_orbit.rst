.. SPDX-License-Identifier: MIT

How to add drag in orbit
========================

For satellites between 90 km and 2500 km. Below 86 km use ``DragOnlyAeroPolicy``
(:doc:`../aero_wind_policies`).

Choose the solar activity
-------------------------

.. code-block:: cpp

   #include <Aetherion/FlightDynamics/Policies/SpaceDragPolicies.h>
   using namespace Aetherion;

   const Environment::SolarActivity activity{.f107 = 128.8, .f107Mean = 128.8, .ap = 15.7};

For a date in the past, take ``f107`` of the day before, its mean over the 81 days on either
side, and ``ap`` of 6 to 7 hours before. The
`GFZ in Potsdam <https://kp.gfz.de/en/>`_ publishes all of them in one file. For a design study
use the values of NASA's check cases:

.. list-table::
   :header-rows: 1
   :widths: 40 30 30

   * - Activity
     - ``f107``, ``f107Mean``
     - ``ap``
   * - Minimum
     - 70
     - 0
   * - Mean
     - 128.8
     - 15.7
   * - Maximum
     - 250
     - 25

Give it to the equations of motion
----------------------------------

``start`` is the UTC at t = 0 and ``earth`` the orientation from
:doc:`set_earth_orientation`, the same one that the gravity policy has.

.. code-block:: cpp

   const auto air = std::make_shared<const Environment::MarshallThermosphere>(activity, start);
   const FlightDynamics::ThermosphereDragPolicy drag(air, 2.2, areaInSquareMetres, earth);

   using VF = RigidBody::VectorField<Gravity, FlightDynamics::ThermosphereDragPolicy>;
   const VF field(inertialParameters, gravity, drag);

A drag coefficient of 2.2 is usual for a compact satellite. The area is the one that faces the
flight; it does not change with the attitude.

Read the density alone
----------------------

.. code-block:: cpp

   const auto state = air->evaluate(Environment::Vec3<double>{x, y, z}, t);   // ECEF, metres
   state.density_kg_m3;

If the run stops with ``std::out_of_range``
-------------------------------------------

The satellite came below 90 km, where the model starts. Stop the run there, or go on from the
last state with an atmosphere for lower altitudes.
