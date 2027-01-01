.. SPDX-License-Identifier: MIT

How to add the pressure of sunlight
===================================

Worth it above about 500 km, and for light satellites with large panels.

You need the path of the Sun as an ``EphemerisArc``. :doc:`add_sun_and_moon` shows how to make the
file; ``arcs[0]`` below is the Sun from it.

Wrap the aerodynamic policy
---------------------------

With drag, wrap the policy of :doc:`add_drag_in_orbit`:

.. code-block:: cpp

   #include <Aetherion/FlightDynamics/Policies/SolarRadiationPolicies.h>
   using namespace Aetherion;

   using Surface = FlightDynamics::WithSolarRadiation<FlightDynamics::ThermosphereDragPolicy>;
   const Surface surface{.base = drag,
       .sun = std::make_shared<const Environment::EphemerisArc>(arcs[0]),
       .epoch_s = Environment::EphemerisTime(start, 37),   // start: UTC at t = 0
       .cr = 1.3,
       .area_m2 = 20.0};

   using VF = RigidBody::VectorField<Gravity, Surface>;
   const VF field(inertialParameters, gravity, surface);

Without drag, the base is ``FlightDynamics::ZeroAeroPolicy``.

``cr`` is 1 for a black satellite and at most 2 for a mirror that faces the Sun; 1.3 is a usual
value. ``area_m2`` is the area that the Sun sees.

The light presses at the body origin. To have its torque, set ``.point_m`` to the point where it
acts, from the origin in body axes. The drag in ``base`` has its own point. For panels that turn to
the Sun see :doc:`add_solar_panels`.

Choose the step
---------------

In low orbit a satellite crosses the edge of the shadow in about 10 s. The force changes sharply
there, so steps longer than that lose accuracy. After eight hours at 800 km, with ``DOP853``:

.. list-table::
   :header-rows: 1
   :widths: 50 50

   * - Step
     - Error
   * - 10 s
     - 0.6 mm
   * - 30 s
     - 32 mm
   * - 60 s
     - 200 mm

Ask if the satellite is in sunlight
-----------------------------------

.. code-block:: cpp

   const double lit = Environment::SunlitFraction(
       Environment::Vec3<double>{x, y, z}, arcs[0].position(epoch, t));   // 1 sunlight, 0 shadow
