.. SPDX-License-Identifier: MIT
.. _adr-0024:

ADR-0024: One small integrator concept and two refinements
==========================================================

:Status: Accepted, implemented
:Date: 2027-01-02
:Depends on: :ref:`adr-0005`, :ref:`adr-0007`, :ref:`adr-0011`

Context
-------

``IntegratorFor`` was written when every integrator was implicit. There are three now:
``RadauIIA_RKMK_ProductSE3`` (implicit, order 5), ``ExplicitDop853_RKMK_ProductSE3`` (order 8) and
``ExplicitRK4_RKMK_ProductSE3``. All three are Runge-Kutta-Munthe-Kaas methods on
:math:`SE(3)\times\mathbb R^n`. The concept fits only the first:

* **Newton options.** ``step()`` must take ``Core::NewtonOptions``, which the explicit ones ignore. The
  stepper, ``ISimulator`` and eight simulators name that type too.
* **Residual.** 17 example programs log ``residual_norm``, and the concept does not ask for it. An integrator that
  satisfies the concept did not compile in the two-stage rocket.
* **converged.** For Radau it means that the stage equations are solved. For the explicit ones it means
  that the numbers are finite, so a step that is much too long passes.
* **Derivative.** ``linearize()`` (:ref:`adr-0011`) is found by a ``requires`` inside the stepper. It has no name.

Decision
--------

**One small concept.** An integrator has a step, a new state, a yes or no, and options of its own:

.. code-block:: cpp

   template <class I, int N>
   concept RKMKIntegratorOnProductSE3 =
       std::default_initializable<typename I::Options> && (I::VecE::RowsAtCompileTime == N) &&
       requires(const I& i, double t, const SE3d& g, const typename I::VecE& x, double h, const typename I::Options& opt) {
           { i.step(t, g, x, h, opt) } -> std::same_as<typename I::StepResult>; // g1, x1, converged
       };

``IntegratorFor`` stays what it is: this, and constructible from the two fields. The names stay, so code that
only uses them does not change.

**Two refinements**, for code that needs more:

.. list-table::
   :header-rows: 1
   :widths: 28 42 10 10 10

   * - Concept
     - Adds
     - Radau
     - DOP853
     - RK4
   * - ``ImplicitIntegrator``
     - ``iters`` and ``residual_norm`` in the result
     - ✓
     -
     -
   * - ``DifferentiableIntegrator``
     - ``linearize(t, g, x, h, request, opt)``
     - ✓
     -
     -

They are independent. An explicit integrator can become differentiable later without becoming implicit.

**Options.**

.. list-table::
   :header-rows: 1
   :widths: 40 60

   * - Integrator
     - ``Options``
   * - ``RadauIIA_RKMK_ProductSE3``
     - ``Core::NewtonOptions``, unchanged
   * - ``ExplicitDop853_RKMK_ProductSE3``
     - ``StepErrorLimits``, below
   * - ``ExplicitRK4_RKMK_ProductSE3``
     - empty

``SixDoFStepper`` and ``ISimulator`` take ``typename Integrator::Options``. For Radau that is the type of
today, so existing calls compile as they are.

**converged** means for every integrator: *the new state may be used*. It is false if the stage equations are not
solved or a number is not finite. It does not judge accuracy.

**A poor step is reported, and not changed.** DOP853 has an error estimate from stages that it computes
anyway (Hairer, Nørsett and Wanner, *Solving Ordinary Differential Equations I*). Its result gets:

* ``pose_error``, rotation [rad] and position [m], and ``state_error``, twist and mass: the estimates as they
  are, in their own units. The pose error is formed in the Lie algebra, as the step is.
* ``error_over_limit``: the largest of them divided by its limit in ``StepErrorLimits``, and ``poor``: true if that is
  above 1.

The integrator never repeats, shortens or refuses a step. The library does not print either. The simulators and the
examples warn once when the first poor step comes, and at the end say how many there were and how bad the worst was. RK4
has no estimate and no ``poor``.

.. list-table:: Limits for one step
   :header-rows: 1
   :widths: 25 25 25 25

   * - Rotation
     - Position
     - Rate
     - Velocity
   * - 1e-6 rad
     - 0.01 m
     - 1e-6 rad/s
     - 1e-4 m/s

Each quantity has its own limit, because a norm over different units is a tolerance in none of them
(:ref:`adr-0005`). Mass and added states have no limit unless one is set.

**Membership of the manifold is tested.** A concept cannot express it. One test runs over every integrator:
after 100 000 steps of a tumbling body :math:`\|R^\mathsf T R - I\| < 10^{-11}`; and a force-free step
from :math:`a\,g_0` ends at :math:`a\,g_1`. A new integrator is added to its list. Until now such a test existed for
Radau and RK4 and not for DOP853.

**The rocket flies with DOP853.** It is the default of ``TwoStageRocketSimulator``, and so of its example, its FMU and
the filter study. Another one is a template argument. Everything else keeps Radau as the default.

Measurements
------------

A prototype of the estimate, largest value over the run. The true error is that of one step, against 20 steps of a twentieth:

.. list-table::
   :header-rows: 1
   :widths: 34 14 18 18 16

   * - Case
     - Step
     - Estimate
     - True
     - Poor
   * - Tumbling brick, rotation [rad]
     - 0.1 s
     - 9.5e-13
     - 2.1e-15
     -
   * -
     - 0.5 s
     - 2.2e-7
     - 3.3e-9
     -
   * -
     - 1 s
     - 4.2e-5
     - 1.6e-6
     - ✓
   * -
     - 2 s
     - 4.8e-3
     - 6.5e-4
     - ✓
   * -
     - 4 s
     - 1.9
     - 1.9
     - ✓
   * - Low orbit, position [m]
     - 60 s
     - 3.1e-5
     - 4.9e-9
     -
   * -
     - 120 s
     - 2.1e-3
     - 1.2e-6
     -
   * -
     - 240 s
     - 0.27
     - 6.3e-4
     - ✓
   * -
     - 480 s
     - 14
     - 0.33
     - ✓

The estimate is of lower order than the method, so for a good step it is much too large, by 7 to several thousand times
here. It warns early. At 4 s it is about the size of the error and can be below it, and far above every limit: the
brick is lost in the third step, ``converged`` is true for the first two, and ``poor`` is true from the start.

The two-stage rocket, 200 s, against Radau at the same step or, for 0.1 s, at 0.001 s. No step is poor:

.. list-table::
   :header-rows: 1
   :widths: 25 25 25 25

   * - Step
     - DOP853
     - Radau
     - Difference in height
   * - 0.001 s
     - 8 s
     - some minutes
     - 6 µm
   * - 0.01 s
     - 0.6 s
     - 26 s
     - 1 mm
   * - 0.1 s
     - 0.1 s
     -
     - 1.2 m

Most of the 1.2 m comes from mass and thrust, which are held during a step whatever the integrator.

Manifold, tumbling brick with steps of 0.1 s:

.. list-table::
   :header-rows: 1
   :widths: 30 20 25 25

   * - Integrator
     - Steps
     - :math:`\|R^\mathsf T R - I\|`
     - Angular momentum, relative
   * - DOP853
     - 1 000 000
     - 2.8e-13
     - 1.4e-11
   * - DOP853
     - 20 000
     - 2.6e-14
     - 3.0e-13
   * - Radau IIA
     - 20 000
     - 5.1e-14
     - 9.2e-7

Alternatives
------------

* *One concept with everything optional.* The caller then finds out by ``requires`` at every use, as now.
* *A base class.* The step is called in the inner loop, and the types of the results differ.
* *Two families without a common base.* The stepper would exist twice.
* *Choose the step by the error.* Then a run has no fixed step, and neither have the comparisons with NASA, the FMUs and
  the kept tape of Radau. It can come later, above the integrator.

Consequences
------------

* An integrator written outside the library needs one more line, ``using Options = Core::NewtonOptions;``. Without it
  the concept fails and the compiler names ``Options``.
* Programs that log ``residual_norm`` do so only for an ``ImplicitIntegrator``.
* The estimate costs DOP853 two more sums over its stages and no evaluation of the forces.
* ``doc/api.rst`` and ``doc/howto/choose_integrator.rst`` change with the code.

Order of work
-------------

#. The three concepts, ``Options`` in the integrators, stepper and simulators.
#. Estimate, limits and the warning.
#. The manifold test over all integrators.
#. The rocket, its FMU and the filter study on DOP853.

All done on 2027-01-02. ``tests/RigidBody/test_IntegratorManifold.cpp`` holds the manifold and estimate tests.
