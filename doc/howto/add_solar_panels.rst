.. SPDX-License-Identifier: MIT

How to add solar panels that turn
=================================

For a satellite whose panels are large against its body. Each panel has its own attitude in the air
and in the light, and turns the satellite if its centre is off the centre of mass.

Describe the body without its panels
------------------------------------

Use the policies of :doc:`add_drag_in_orbit` and :doc:`add_solar_radiation`, with the area of the
body alone:

.. code-block:: cpp

   #include <Aetherion/FlightDynamics/Policies/SolarPanelPolicies.h>
   using namespace Aetherion;

   using Body = FlightDynamics::WithSolarRadiation<FlightDynamics::ThermosphereDragPolicy>;
   const Body body{.base = drag, .sun = sun, .epoch_s = epoch, .cr = 1.3, .area_m2 = 2.0};

Describe the panels
-------------------

All vectors are in body axes. These two wings turn about the y axis and follow the Sun:

.. code-block:: cpp

   FlightDynamics::SolarPanel left{
       .area_m2 = 10.0,                 // one side
       .centre_m = {0.1, 4.0, 0.0},     // from the body origin
       .hinge = {0.0, 1.0, 0.0}};
   auto right = left;
   right.centre_m.y() = -4.0;

   using Satellite = FlightDynamics::WithSolarPanels<Body>;
   const Satellite satellite(body, {left, right}, air, earth, sun, epoch);

   using VF = RigidBody::VectorField<Gravity, Satellite>;
   const VF field(inertialParameters, gravity, satellite);

``air``, ``earth``, ``sun`` and ``epoch`` are those of the body. Give ``nullptr`` for ``air`` to
have light on the panels and no drag.

Change what a panel does
------------------------

.. list-table::
   :header-rows: 1
   :widths: 45 55

   * - Wanted
     - Set
   * - A panel fixed to the body
     - ``.followsSun = false`` and its ``.normal``
   * - A fixed panel turned by 30 degrees
     - also ``.angle_rad = 0.5236``
   * - Following the Sun, 20 degrees off
     - ``.angle_rad = 0.3491``
   * - Edge to the Sun
     - ``.angle_rad = 1.5708``
   * - A radiator or a mirror
     - ``.lightSpecular``, ``.lightDiffuse``

Launch and reentry
------------------

The air of :doc:`fly_launch_and_reentry` can be given too, as
``WithSolarPanels<Body, Environment::GroundToSpaceAtmosphere>``. The drag of a panel is right above
about 150 km. Lower down it is an estimate.
