.. ------------------------------------------------------------------------------
.. Project: Aetherion
.. Copyright (c) 2025-2026, Onur Tuncer, PhD, Istanbul Technical University
..
.. SPDX-License-Identifier: MIT
.. License-Filename: LICENSE
.. ------------------------------------------------------------------------------
.. _howto_linearize_step:

How to get the derivative of a simulation step
==============================================

``SixDoFStepper::linearize`` takes the same step as ``step`` and returns it with
its derivative with respect to the state, the controls and other inputs of the
vehicle model. What the numbers mean, and when there are none, is explained in
:ref:`step_sensitivity`.

Pick the inputs
---------------

A vehicle model names what a step can be differentiated with respect to:

.. code-block:: cpp

   using Stepper = Aetherion::RigidBody::SixDoFStepper<F16VF>;
   Stepper stepper(field, options);

   Aetherion::ODE::RKMK::Core::SensitivityRequest request;
   for (const auto& c : stepper.vectorField().tapeCoordinates()) {
       if (c.name == "elevator" || c.name == "throttle") request.controls.push_back(c);
       if (c.name == "gust_w") request.parameters.push_back(c);
   }

The state is always included. Controls and parameters are treated alike; the
split only decides which block a column goes to.

Take the step and use the blocks
--------------------------------

.. code-block:: cpp

   const auto lin = stepper.linearize(t, state, h, request);
   if (!lin->ok()) {
       std::cerr << to_string(lin->status()) << ": " << lin->diagnostics().detail << '\n';
   } else {
       const Eigen::MatrixXd A = lin->A(); // 13 x 13
       const Eigen::MatrixXd B = lin->B(); // 13 x 2: elevator [rad], throttle [fraction]
       const double pitchRatePerRad = B(7, 0);
   }
   state = Stepper::unpack(lin->step()); // valid whether or not there is a derivative

``lin->layout()`` gives the name, unit and frame of each row and column. Units
are SI even where the model stores something else, so the elevator column is per
radian although the F-16 policy keeps degrees.

Use one direction only
----------------------

For one perturbation, or the gradient of one cost, skip the blocks:

.. code-block:: cpp

   const Eigen::VectorXd dx = lin->forward(a, b, c); // A a + B b + P c
   const auto back = lin->reverse(lambda);           // back.state = A' lambda, ...

For the gradient of a cost along a trajectory, keep the linearization of every
step, start from the gradient of the final cost, and go backwards with
``reverse``, adding the running cost's gradient at each step. The test "an
adjoint sweep gives the gradient of a trajectory cost" in
``tests/ODE/test_StepSensitivity.cpp`` is a complete example.

If there is no derivative
-------------------------

``not differentiable at this step``
   The detail names a coordinate. With linear tables this happens on a
   breakpoint: a symmetric F-16 trim has zero sideslip, where the lateral tables
   have one. Move the point off it, for example by a small sideslip.
``primal solve not converged``
   The step itself failed. Loosen the Newton tolerances or shorten the step.
``event inside the step``
   You set ``request.event_in_step``. Set it for a step in which you reset the
   state, drop a stage or locate an event; the stepper cannot know.
``derivative solve failed``
   A partial derivative is not finite, or the stage equations are close to
   singular. ``diagnostics().rcond`` tells which.

Check that a stored linearization still applies
-----------------------------------------------

A linearization owns its data and never changes. After you change controls,
gusts or the state, ``stepper.describes(lin, t, state, h)`` tells whether it is
still that of the step the stepper would take now.

Name the inputs of your own model
---------------------------------

A policy takes part by declaring its inputs as tape parameters
(``ODE/RKMK/Core/TapeParameters.h``) and naming them, in the same order, with a
``tapeCoordinates()`` member. ``F16AeroPolicy`` and ``F16PropPolicy`` are
examples. Two policies that store the same quantity give it the same name.
