.. SPDX-License-Identifier: MIT

How to choose an integrator
===========================

``SixDoFStepper`` takes the integrator as its third template argument.

.. list-table::
   :header-rows: 1
   :widths: 34 12 54

   * - Integrator
     - Order
     - Use it for
   * - ``RadauIIA_RKMK_ProductSE3`` (default)
     - 5
     - Stiff problems: fast damping or control loops. Derivatives of a step
       (:doc:`linearize_step`). Implicit; it needs automatic differentiation.
   * - ``ExplicitDop853_RKMK_ProductSE3``
     - 8
     - Problems that are not stiff: orbits, and the two-stage rocket. It estimates its error.
   * - ``ExplicitRK4_RKMK_ProductSE3``
     - 4
     - Short steps that something else dictates, and comparisons.

Fly an orbit with the explicit integrator
-----------------------------------------

.. code-block:: cpp

   #include <Aetherion/ODE/RKMK/Integrators/ExplicitDop853_RKMK_ProductSE3.h>

   using VF = RigidBody::VectorField<FlightDynamics::SphericalHarmonicGravityPolicy>;
   using Dop853 = ODE::RKMK::Integrators::ExplicitDop853_RKMK_ProductSE3<
       RigidBody::KinematicsXiField, VF, 7>;
   using Stepper = RigidBody::SixDoFStepper<VF, 7, Dop853>;

The step length is yours to choose. In a low orbit with a slowly
turning body, 30 s to 60 s is a good start. A body that tumbles needs about 20 steps per
turn. With the pressure of sunlight, stay near 10 s (:doc:`add_solar_radiation`).

See whether the step is short enough
------------------------------------

DOP853 estimates the error of each step and compares it with limits. It reports a poor step and
does not change it:

.. code-block:: cpp

   Stepper::Options limits;      // 1e-6 rad, 0.01 m, 1e-6 rad/s, 1e-4 m/s
   limits.position_m = 1.0;      // for example, if a metre per step is good enough

   const auto r = stepper.step(t, x, h, limits);
   if (r.poor) {
       // r.error_over_limit: how many times the limit
       // r.pose_error: rad and m;  r.state_error: rad/s, m/s, kg
   }

The example programs print a warning at the first poor step and the number of them at the end.

* If steps are poor, halve the step. One halving makes the estimate about 100 times smaller where
  the motion is smooth.
* The estimate is larger than the error of a good step, often a thousand times. A few poor steps
  where a table has a corner or an engine starts do no harm.
* ``converged`` is not a measure of accuracy. It is true for every finite result.
* The implicit integrator and RK4 have no estimate. There, halve the step and compare.

What it costs
-------------

Eight hours of the NASA ISS orbit in central gravity. The error is the distance from the
solution of Kepler's equation at the end (GCC 13 ``-O3``, one core):

.. list-table::
   :header-rows: 1
   :widths: 30 20 25 25

   * - Integrator
     - Step
     - Time
     - Error
   * - Implicit, order 5
     - 1 s
     - 15 s
     - 0.1 mm
   * -
     - 10 s
     - 1.9 s
     - 6.6 mm
   * -
     - 60 s
     - 0.31 s
     - 51 m
   * - DOP853
     - 1 s
     - 0.21 s
     - 0.02 mm
   * -
     - 10 s
     - 21 ms
     - 0.004 mm
   * -
     - 60 s
     - 3.5 ms
     - 0.007 mm
   * -
     - 120 s
     - 1.8 ms
     - 3 mm
   * - RK4
     - 1 s
     - 58 ms
     - 0.09 mm
   * -
     - 10 s
     - 5.7 ms
     - 0.85 m

At 1 s and 10 s the explicit integrator is at the rounding error, which grows with the
number of steps.

Make the implicit one faster
----------------------------

* The tape is kept from step to step if every policy of the vector field offers
  ``forEachTapeParameter`` and ``tapeConstantsIdentical``. All policies in
  ``FlightDynamics/Policies`` that hold only constants do. ``StepResult::tapes_recorded``
  shows whether it works: 1 in the first step and 0 afterwards.
* Set ``options().report_step_norm = false`` if you do not read the norm of the last
  Newton step. It saves one Jacobian per step.
* One stepper must not be used by two threads at once, because of the kept tape. Give
  each thread its own copy.
