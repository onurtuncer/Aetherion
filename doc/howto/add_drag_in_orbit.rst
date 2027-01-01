.. SPDX-License-Identifier: MIT

How to add drag in orbit
========================

For satellites between 90 km and 2500 km. For launch and reentry see
:doc:`fly_launch_and_reentry`, for flight below 86 km ``DragOnlyAeroPolicy``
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

Say where the air presses
-------------------------

The force acts at the body origin unless you say otherwise. Give the centre of pressure from the
origin in body axes as the last argument, and the drag turns the satellite too:

.. code-block:: cpp

   const Eigen::Vector3d centreOfPressure(0.3, 2.0, -0.2);   // metres
   const FlightDynamics::ThermosphereDragPolicy drag(
       air, 2.2, areaInSquareMetres, earth, centreOfPressure);

If the origin is not the centre of mass and you want no torque, give the centre of mass here. The
point is fixed in the body; it does not move when the satellite turns.

Read the density alone
----------------------

.. code-block:: cpp

   const auto state = air->evaluate(Environment::Vec3<double>{x, y, z}, t);   // ECEF, metres
   state.density_kg_m3;

If the run stops with ``std::out_of_range``
-------------------------------------------

The satellite came below 90 km, where the model starts. Stop the run there, or take
``GroundToSpaceDragPolicy`` and go on to the ground (:doc:`fly_launch_and_reentry`).
