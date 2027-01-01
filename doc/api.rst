.. ------------------------------------------------------------------------------
.. Project: Aetherion
.. Copyright (c) 2025-2026, Onur Tuncer, PhD, Istanbul Technical University
..
.. SPDX-License-Identifier: MIT
.. License-Filename: LICENSE
.. ------------------------------------------------------------------------------

.. _api:

Aetherion C++ API Reference
============================

This page documents the public C++ API extracted from source headers via
Doxygen and rendered by Breathe.  All templated types are compatible with
both ``double`` and ``CppAD::AD<double>`` unless stated otherwise.

.. contents:: Modules
   :depth: 1
   :local:

Spatial Algebra
---------------

Rigid-body spatial vectors, transforms, and operators following the spatial
vector algebra conventions of Featherstone (2008).

**Storage conventions** (used throughout the library):

* :cpp:class:`Aetherion::Spatial::Twist` — packed 6-vector :math:`[\omega;\,v]`:
  indices 0–2 angular velocity [rad/s], 3–5 linear velocity [m/s].
* :cpp:class:`Aetherion::Spatial::Wrench` — packed 6-vector :math:`[M;\,F]`:
  indices 0–2 moment [N·m], 3–5 force [N] (moment-first, consistent with the
  inner product :math:`P = \mathbf{f}^\top\mathbf{v}`).

Key types and free functions:

* ``Twist<S>`` / ``Wrench<S>`` / ``Momentum<S>`` / ``Inertia<S>`` — fundamental spatial quantities.
* ``skew(v)`` — 3×3 skew-symmetric (cross-product) matrix.
* ``ad(xi)`` / ``ad_star(xi)`` / ``ad_star_times(xi, y)`` — Lie-algebra adjoint operators.
* ``CrossMotion`` / ``CrossForce`` — spatial cross-product operators.
* ``MotionTransformMatrix`` / ``ForceTransformMatrix`` / ``TransformMotion`` / ``TransformForce``
  — 6×6 spatial transforms between frames.
* ``ShiftWrenchToNewPoint`` — re-express a wrench from point P to point Q.
* ``Power`` — instantaneous spatial power :math:`P = \mathbf{f}^\top\mathbf{v}` [W].

.. doxygennamespace:: Aetherion::Spatial
   :content-only:

Lie-Group ODE Solvers
---------------------

SO(3) / SE(3) exponential maps, left Jacobians, and the RKMK family of
structure-preserving integrators.

The RKMK (Runge–Kutta–Munthe-Kaas) framework advances differential equations
that evolve on Lie groups by composing exponential maps rather than naive
Euclidean steps, preserving the manifold structure of the solution at each stage.

Sub-modules:

* ``Aetherion::Math::Lie`` — :math:`\mathrm{SO}(3)` and :math:`\mathrm{SE}(3)`
  exponential/logarithm maps and left Jacobians.
* ``Aetherion::Math`` (``<Aetherion/Math/Scalar.h>``) — the scalar layer: CppAD
  scalar detection, AD-friendly elementary functions (``sqrt_s``, ``sin_s``, ``atan2_s`` ...),
  tape-safe conditional expressions (``condexp_lt`` ...) and the small-angle-safe
  SO(3)/SE(3) coefficients (``so3_ABC``, ``so3_Qcoeffs``). The former spellings
  ``Aetherion::ODE::RKMK::Core::sqrt_s`` etc. still compile through
  ``<Aetherion/ODE/RKMK/Core/Scalar.h>``.
* ``Aetherion::ODE::RKMK::Core`` — Butcher tableaux, stage packing, Newton solver,
  and C++20 concepts constraining integrator template parameters.
* ``Aetherion::ODE::RKMK::Integrators`` — explicit RK4 and DOP853
  (:doc:`howto/choose_integrator`), and concrete Radau IIA integrators on
  :math:`SE(3)` and the product manifold :math:`SE(3) \times \mathbb{R}^n`.

**Newton convergence and its norms** — the implicit stage equations are solved
by a damped Newton iteration configured by ``NewtonOptions``. An iterate is
accepted when

.. math::

   \|r\| \le \texttt{abs\_tol} + \texttt{rel\_tol}\,\|r_0\|,

or, once the step has stagnated (:math:`\|\Delta x\| \le
\texttt{step\_tol}\,(1 + \|x\|)`), when the residual is within
``stagnation_residual_factor`` (default 10) of that threshold. The Radau IIA
integrators then re-check the accepted stage vector on the un-taped residual
with the same factor.

By default these are unweighted Euclidean norms. The stage vector stacks
quantities in different units — per stage, a rotation increment [rad], a
translation increment [m] and, on :math:`SE(3) \times \mathbb{R}^n`, the
Euclidean state in its own units — so an unweighted norm is a tolerance in no
single unit (ADR-0005). Setting ``residual_scale`` and ``unknown_scale`` to the
characteristic magnitude of each component makes every norm the solver judges
by the scaled norm :math:`\|v\|_s = \sqrt{\sum_i (v_i / s_i)^2}`, which is
dimensionless, so ``abs_tol`` becomes relative to those magnitudes. In the stage
systems each residual is in the unit of its unknown, so the two vectors are
normally equal and are built from one stage's block:

.. code-block:: cpp

   namespace Core = Aetherion::ODE::RKMK::Core;
   Core::NewtonOptions opt;
   // One stage of RadauIIA_RKMK_SE3: 0.1 rad of rotation, 1000 m of translation.
   opt.residual_scale = Core::repeat_block_scale({ 0.1, 0.1, 0.1, 1000.0, 1000.0, 1000.0 }, 3);
   opt.unknown_scale  = opt.residual_scale;
   // For RadauIIA_RKMK_ProductSE3 the block is those 6 entries followed by one
   // magnitude per Euclidean component (EuclidDim of them).

Choose magnitudes of the size of one step's increment (``h`` times a typical
rate), not of the state itself. Scales of the wrong length, or with a zero,
negative or non-finite entry, are refused with ``std::invalid_argument``. With
scaling set, ``NewtonResult::r0_norm``, ``r_norm``, ``dx_norm`` and the
integrators' ``residual_norm`` are reported in the scaled norm. Leaving both
vectors empty keeps the behaviour of earlier versions exactly.

**Derivative of a step** — ``RadauIIA_RKMK_ProductSE3::linearize`` and
``SixDoFStepper::linearize`` return the step together with its derivative
(:ref:`step_sensitivity`, :doc:`howto/linearize_step`). They need a Euclidean
field that declares its tape parameters.

.. list-table::
   :header-rows: 1
   :widths: 40 60

   * - Member of the result
     - Meaning
   * - ``step()``
     - The nominal step, bit for bit that of ``step(...)``.
   * - ``status()``, ``ok()``, ``diagnostics()``
     - Whether there is a derivative; if not, why, and which coordinate.
   * - ``layout()``
     - Name, SI unit and frame of every row and column.
   * - ``A()``, ``B()``, ``P()``
     - Blocks for state, controls and parameters. Throw unless ``ok()``.
   * - ``forward(a, b, c)``
     - :math:`Aa+Bb+Pc` with one linear solve.
   * - ``reverse(l)``
     - :math:`A^{\mathsf T}l`, :math:`B^{\mathsf T}l`, :math:`P^{\mathsf T}l`
       with one transposed solve.

``SensitivityRequest`` holds the inputs and the limits: ``probe_radius``
(default 10⁻⁶) and ``kink_tolerance`` (10⁻⁶) for the smoothness check,
``solve.min_rcond`` (10⁻¹²) and ``solve.max_backward_error`` (10⁻¹²) for the
linear solves.

**Integrator concept hierarchy** — four C++20 concepts constrain every
component of the integration stack:

.. graphviz::
   :caption: Concept hierarchy for the Aetherion RKMK integration stack

   digraph Concepts {
     graph [rankdir=TB fontname="sans-serif" fontsize=11 splines=ortho]
     node  [shape=box style="filled,rounded" fontname="sans-serif" fontsize=9]
     edge  [fontname="sans-serif" fontsize=9]

     KF  [label="«concept»\nKinematicsFieldOnSE3\<KF, Scalar\>"
          fillcolor="#D1FAE5" color="#059669"]
     VF  [label="«concept»\nVectorFieldOnProductSE3\<VF, N, Scalar\>"
          fillcolor="#FEF3C7" color="#D97706"]
     RI  [label="«concept»\nRKMKIntegratorOnProductSE3\<I, N, Scalar\>"
          fillcolor="#DBEAFE" color="#1D4ED8"]
     IF  [label="«concept»\nIntegratorFor\<I, XiField, FField, N, Scalar\>"
          fillcolor="#EDE9FE" color="#7C3AED"]
     SP  [label="SixDoFStepper\<VF, EuclidDim, IntegratorPolicy\>"
          fillcolor="#F0FDF4" color="#15803D" shape=component]
     IS  [label="ISimulator\<VF, Snapshot, EuclidDim, IntegratorPolicy\>"
          fillcolor="#F0FDF4" color="#15803D" shape=component]

     II  [label="«concept»\nImplicitIntegrator\<I, N\>"
          fillcolor="#DBEAFE" color="#1D4ED8"]
     DI  [label="«concept»\nDifferentiableIntegrator\<I, N\>"
          fillcolor="#DBEAFE" color="#1D4ED8"]

     RI -> II  [label="refined by" style=dashed]
     RI -> DI  [label="refined by" style=dashed]
     RI -> IF  [label="subsumed by" style=dashed]
     KF -> IF  [label="XiField ctor" style=dashed]
     VF -> IF  [label="FField ctor" style=dashed]
     IF -> SP  [label="requires" color="#7C3AED"]
     SP -> IS  [label="wraps"]
   }

The concepts, in dependency order (:ref:`adr-0024`):

.. list-table::
   :header-rows: 1
   :widths: 35 65

   * - Concept
     - Contract
   * - ``KinematicsFieldOnSE3<KF, Scalar>``
     - ``kf(t, g, xi) → Matrix<Scalar,6,1>`` — maps body-frame twist to :math:`\mathfrak{se}(3)`
       velocity.
   * - ``VectorFieldOnProductSE3<VF, N, Scalar>``
     - ``vf(t, g, x) → Matrix<Scalar,N,1>`` — Newton-Euler right-hand side on
       :math:`SE(3) \times \mathbb{R}^N`.
   * - ``RKMKIntegratorOnProductSE3<I, N, Scalar>``
     - ``step(t0, g0, x0, h, opt) → StepResult``; ``StepResult`` exposes
       ``{g1, x1, converged}``. ``opt`` is of the integrator's own type ``I::Options``, which can be
       default-constructed. ``converged`` means that the new state may be used. It does not judge accuracy.
   * - ``IntegratorFor<I, XiField, FField, N, Scalar>``
     - Combines ``RKMKIntegratorOnProductSE3`` **and**
       ``std::constructible_from<I, XiField, FField>``. This is the concept that
       gates the ``IntegratorPolicy`` template parameter of ``SixDoFStepper``
       and ``ISimulator``.
   * - ``ImplicitIntegrator<I, N>``
     - Refinement: the result also has ``iters`` and ``residual_norm``. Radau IIA.
   * - ``DifferentiableIntegrator<I, N>``
     - Refinement: ``linearize(t0, g0, x0, h, request, opt)`` exists. Radau IIA.
       ``SixDoFStepper::linearize`` needs it.

``ResidualNorm(result)`` and ``ErrorOverLimit(result)`` read those values from the result of any
integrator, and give zero where it has none.

**Options and the quality of a step:**

.. list-table::
   :header-rows: 1
   :widths: 35 25 40

   * - Integrator
     - ``Options``
     - In the result
   * - ``RadauIIA_RKMK_ProductSE3``
     - ``Core::NewtonOptions``
     - ``iters``, ``residual_norm``
   * - ``ExplicitDop853_RKMK_ProductSE3``
     - ``Core::StepErrorLimits``
     - ``pose_error`` [rad, m], ``state_error`` [rad/s, m/s, kg], ``error_over_limit``, ``poor``
   * - ``ExplicitRK4_RKMK_ProductSE3``
     - empty
     - nothing more

``StepErrorLimits`` are 1e-6 rad, 0.01 m, 1e-6 rad/s and 1e-4 m/s for one step. Mass has no limit
unless ``mass_kg`` is set, and added states have none. ``error_over_limit`` is the largest estimate
divided by its limit, and ``poor`` says that it is above 1. The integrator never changes the step.
``Simulation::Application`` warns at the first poor step and counts them at the end.

**Plugging in a custom integrator** — any type that satisfies
``IntegratorFor<I, KinematicsXiField, VF, N>`` can replace the default
Radau IIA scheme without changing any other part of the stack:

.. code-block:: cpp

   // 1. Define your integrator (must be constructible from (XiField, FField)).
   template<class XiField, class FField, int N>
   class MyExplicitRKMK4 {
   public:
       using VecE      = Eigen::Matrix<double, N, 1>;
       using StepResult = /* ... */;
       struct Options {};             // or Core::NewtonOptions, or a type of your own

       MyExplicitRKMK4(XiField xi, FField f);
       StepResult step(double t0, const SE3<double>& g0,
                       const VecE& x0, double h,
                       const Options& opt) const;
   };

   // 2. Verify the concept at compile time (optional but recommended).
   using KFd     = RigidBody::KinematicsXiField;
   using MyVF    = RigidBody::VectorField<CentralGravityPolicy>;
   using MyIntg  = MyExplicitRKMK4<KFd, MyVF, 7>;

   static_assert(ODE::RKMK::IntegratorFor<MyIntg, KFd, MyVF, 7>);

   // 3. Drop it into the stepper or simulator.
   //    EuclidDim (second parameter) defaults to 7 and can be increased for
   //    augmented-state use cases such as Kalman-filter bias estimation.
   using MyStepper   = RigidBody::SixDoFStepper<MyVF, 7, MyIntg>;
   using MySimulator = Simulation::ISimulator<MyVF, Snapshot1, 7, MyIntg>;

   // Extended Euclidean dimension (e.g. for KF augmented states):
   // using KFStepper = RigidBody::SixDoFStepper<MyVF, 10, MyExtendedIntg>;

   // The default (Radau IIA RKMK, EuclidDim = 7) is used when all extra
   // parameters are omitted:
   using DefaultStepper   = RigidBody::SixDoFStepper<MyVF>;
   using DefaultSimulator = Simulation::ISimulator<MyVF, Snapshot1>;

.. doxygennamespace:: Aetherion::Math::Lie
   :content-only:

.. doxygennamespace:: Aetherion::ODE::RKMK::Core
   :content-only:

.. doxygennamespace:: Aetherion::ODE::RKMK::Integrators
   :content-only:

Flight Dynamics
---------------

State-vector construction, kinematics field, and physics policy interfaces.

**VectorField composition** — the four policy slots of
:cpp:class:`Aetherion::RigidBody::VectorField`:

.. graphviz::
   :caption: VectorField<Gravity, Aero, Thrust, Mass> — policy composition

   digraph VectorField {
     graph [rankdir=TB fontname="sans-serif" fontsize=11]
     node  [shape=box style="filled,rounded" fontname="sans-serif" fontsize=10]
     edge  [fontname="sans-serif" fontsize=9]

     VF [label="VectorField\<Gravity, Aero, Thrust, Mass\>"
         fillcolor="#D1E8FF" color="#2563EB"]

     G  [label="GravityPolicy" fillcolor="#D1FAE5" color="#059669"]
     A  [label="AeroPolicy"    fillcolor="#FEF3C7" color="#D97706"]
     T  [label="PropulsionPolicy" fillcolor="#FEF3C7" color="#D97706"]
     M  [label="MassPolicy"    fillcolor="#FCE7F3" color="#DB2777"]

     VF -> G [label="gravity"]
     VF -> A [label="aero"]
     VF -> T [label="thrust"]
     VF -> M [label="mass_model"]
   }

**Policy hierarchy** — built-in implementations for each slot:

.. graphviz::
   :caption: Gravity, Aero, Propulsion, and Mass policy families

   digraph Policies {
     graph [rankdir=LR fontname="sans-serif" fontsize=11 nodesep=0.4]
     node  [shape=box style="filled,rounded" fontname="sans-serif" fontsize=9]
     edge  [arrowhead=empty color="#555"]

     // Gravity
     GBase [label="«concept»\nGravityPolicy"  fillcolor="#D1FAE5" color="#059669"]
     G0 [label="ZeroGravityPolicy"            fillcolor="#ECFDF5" color="#059669"]
     G1 [label="CentralGravityPolicy"         fillcolor="#ECFDF5" color="#059669"]
     G2 [label="J2GravityPolicy"              fillcolor="#ECFDF5" color="#059669"]
     GBase -> G0
     GBase -> G1
     G3 [label="SphericalHarmonicGravityPolicy" fillcolor="#ECFDF5" color="#059669"]
     G4 [label="WithGravityGradient<Base>"    fillcolor="#ECFDF5" color="#059669"]
     GBase -> G2
     GBase -> G3
     GBase -> G4
     G5 [label="WithThirdBodies<Base>"        fillcolor="#ECFDF5" color="#059669"]
     GBase -> G5

     // Aero
     ABase [label="«concept»\nAeroPolicy"     fillcolor="#FEF3C7" color="#D97706"]
     A0 [label="ZeroAeroPolicy"               fillcolor="#FFFBEB" color="#D97706"]
     A1 [label="DragOnlyAeroPolicy"           fillcolor="#FFFBEB" color="#D97706"]
     A2 [label="BrickDampingAeroPolicy"       fillcolor="#FFFBEB" color="#D97706"]
     A3 [label="WindAwareDragPolicy\<Wind\>"  fillcolor="#FFFBEB" color="#D97706"]
     ABase -> A0
     ABase -> A1
     ABase -> A2
     ABase -> A3

     // Wind models (sub-hierarchy)
     WBase [label="is_wind_model\<W\>" fillcolor="#FFF7ED" color="#EA580C"]
     W0 [label="ZeroWind"             fillcolor="#FFF7ED" color="#EA580C"]
     W1 [label="ConstantECEFWind"     fillcolor="#FFF7ED" color="#EA580C"]
     W2 [label="PowerLawWindShear"    fillcolor="#FFF7ED" color="#EA580C"]
     W3 [label="GeodesicCallbackWind" fillcolor="#FFF7ED" color="#EA580C"]
     WBase -> W0; WBase -> W1; WBase -> W2; WBase -> W3
     A3 -> WBase [label="Wind" style=dashed arrowhead=open]

     // Propulsion
     TBase [label="«concept»\nPropulsionPolicy" fillcolor="#EDE9FE" color="#7C3AED"]
     T0 [label="ZeroPropulsionPolicy"           fillcolor="#F5F3FF" color="#7C3AED"]
     T1 [label="ConstantThrustPolicy"           fillcolor="#F5F3FF" color="#7C3AED"]
     TBase -> T0; TBase -> T1

     // Mass
     MBase [label="«concept»\nMassPolicy"  fillcolor="#FCE7F3" color="#DB2777"]
     M0 [label="ConstantMassPolicy"        fillcolor="#FDF2F8" color="#DB2777"]
     M1 [label="LinearBurnPolicy"          fillcolor="#FDF2F8" color="#DB2777"]
     MBase -> M0; MBase -> M1
   }

**Policy system** — :cpp:class:`Aetherion::RigidBody::VectorField` is templated on
four policy types.  Each policy must satisfy the corresponding C++20 concept:

.. list-table::
   :header-rows: 1
   :widths: 25 35 40

   * - Concept
     - Required signature
     - Built-in policies
   * - ``GravityPolicy``
     - ``Wrench<S> operator()(const SE3<S>&, S mass) const``, or the same with
       ``S t`` as a third argument for a field that depends on time
     - ``ZeroGravityPolicy``, ``CentralGravityPolicy``, ``J2GravityPolicy``,
       ``SphericalHarmonicGravityPolicy``, ``WithGravityGradient<Base>``,
       ``WithThirdBodies<Base>``
   * - ``AeroPolicy``
     - ``Wrench<S> operator()(const SE3<S>&, const Matrix<S,6,1>&, S mass, S t) const``
     - ``ZeroAeroPolicy``, ``DragOnlyAeroPolicy``, ``BrickDampingAeroPolicy``,
       ``WindAwareDragPolicy<Wind>``, ``ThermosphereDragPolicy``,
       ``GroundToSpaceDragPolicy``, ``WithSolarRadiation<Base>``,
       ``WithSolarPanels<Base, Air>``
   * - ``PropulsionPolicy``
     - same as ``AeroPolicy``
     - ``ZeroPropulsionPolicy``, ``ConstantThrustPolicy``
   * - ``MassPolicy``
     - ``S mdot(S t, S mass) const``
     - ``ConstantMassPolicy``, ``LinearBurnPolicy``

All policies satisfy their concept for both ``S = double`` and
``S = CppAD::AD<double>`` (enforced by ``static_assert`` at definition time).

**Reference point.**  ``VectorField`` writes the equations of motion about the
body origin, where its spatial inertia is taken.  A ``GravityPolicy`` gets the pose
with the position of the centre of mass and returns its wrench there, where gravity acts: force :math:`m\,\mathbf{g}`
in body axes and no moment (a gravity-gradient torque, if the model has one).
``VectorField`` moves it to the origin, adding the moment
:math:`\mathbf{c} \times \mathbf{F}` with :math:`\mathbf{c}` the centre of mass
from ``InertialParameters``.  ``AeroPolicy`` and ``PropulsionPolicy`` wrenches
are about the body origin already — the vehicle model's moment reference
centre — and are summed as they are.

:cpp:class:`Aetherion::RigidBody::KinematicsXiField` implements the
right-trivialised kinematic equation
:math:`\dot{g} = g\,\hat{\xi}` as a stateless identity pass-through
(the body-frame twist *is* the Lie-algebra velocity in this formulation).

.. doxygennamespace:: Aetherion::FlightDynamics
   :content-only:

Rigid Body
----------

The 6-DoF rigid-body simulation layer built on top of the Spatial and
FlightDynamics modules.

**State manifold** :math:`SE(3) \times \mathbb{R}^7`:

* ``g ∈ SE(3)`` — attitude (rotation matrix) and ECI position.
* ``ν_B ∈ ℝ⁶`` — body-frame twist :math:`[\omega_B;\,v_B]` [rad/s | m/s].
* ``m ∈ ℝ`` — current vehicle mass [kg].

Key types:

* :cpp:struct:`Aetherion::RigidBody::State` — full state on :math:`SE(3) \times \mathbb{R}^7`.
* :cpp:struct:`Aetherion::RigidBody::InertialParameters` — mass, inertia tensor about the centre of mass, centre of mass relative to the body origin (all in body frame).
* :cpp:class:`Aetherion::RigidBody::VectorField` — Newton-Euler ODE right-hand side, templated on physics policies.
* :cpp:class:`Aetherion::RigidBody::SixDoFStepper` — high-level facade with three template parameters:
  ``VectorField``, ``EuclidDim`` (default 7), and ``IntegratorPolicy`` (default Radau IIA RKMK),
  all constrained by ``IntegratorFor``.
* :cpp:struct:`Aetherion::RigidBody::StateLayout` — flat 14-element index map for serialised state vectors.

.. note::

   ``SixDoFStepper<VF>`` is a shorthand for
   ``SixDoFStepper<VF, 7, RadauIIA_RKMK_ProductSE3<KinematicsXiField, VF, 7>>``.
   Pass an explicit ``EuclidDim`` (≥ 7) to extend the Euclidean state for augmented-state
   applications (e.g. Kalman-filter bias states occupy slots 7…EuclidDim−1;
   ``pack()`` zero-initialises them and ``unpack()`` ignores them).
   Pass an explicit ``IntegratorPolicy`` to swap in any integrator satisfying
   ``IntegratorFor<I, KinematicsXiField, VF, EuclidDim>`` — see the
   :ref:`Lie-Group ODE Solvers <api>` section for a worked example.

**State vector representations**

Two complementary representations are used throughout the library.

*Manifold representation* — :cpp:struct:`Aetherion::RigidBody::State`

The state lives on the product manifold :math:`SE(3) \times \mathbb{R}^7`:

.. math::

   x \;=\; \bigl(g,\;\nu_B,\;m\bigr)
   \;\in\; SE(3) \times \mathbb{R}^6 \times \mathbb{R},

where

- :math:`g = (R_{WB},\,\mathbf{p}_W) \in SE(3)` — pose: body-to-inertial rotation matrix
  and ECI position of the CoM.
- :math:`\nu_B = [\boldsymbol{\omega}_B;\,\mathbf{v}_B] \in \mathbb{R}^6` — body-frame
  twist: angular velocity [rad/s] stacked above linear velocity [m/s].
- :math:`m \in \mathbb{R}` — current vehicle mass [kg].

The Lie-group part :math:`g` is advanced by the RKMK integrator directly on the
:math:`SE(3)` manifold; the Euclidean part :math:`[\nu_B;\,m] \in \mathbb{R}^7` is
advanced by the standard Euclidean ODE solver.

*Serialised representation* — :cpp:struct:`Aetherion::RigidBody::StateLayout`

For file I/O, finite-difference Jacobians, or any context that requires a
contiguous :math:`\mathbb{R}^{14}` vector, the state is packed in this order:

.. list-table::
   :header-rows: 1
   :widths: 12 18 10 60

   * - Indices
     - Constant
     - Size
     - Quantity
   * - 0–2
     - ``IDX_P``
     - 3
     - ECI position :math:`\mathbf{p}_W` [m]
   * - 3–6
     - ``IDX_Q``
     - 4
     - Unit quaternion :math:`q_{WB}` stored as :math:`(w,\,x,\,y,\,z)` — scalar part first
   * - 7–9
     - ``IDX_W``
     - 3
     - Body angular velocity :math:`\boldsymbol{\omega}_B` [rad/s]
   * - 10–12
     - ``IDX_V``
     - 3
     - Body linear velocity :math:`\mathbf{v}_B` [m/s]
   * - 13
     - ``IDX_M``
     - 1
     - Vehicle mass :math:`m` [kg]

Total: :math:`N = 14` elements (``StateLayout::N``).

.. note::

   The quaternion :math:`q_{WB}` represents the rotation that maps vectors from body
   frame :math:`B` to inertial frame :math:`W`.  Storage order is scalar-first:
   :math:`(w, x, y, z)`, satisfying :math:`w^2 + x^2 + y^2 + z^2 = 1`.

   The corresponding rotation matrix is :math:`R_{WB}` stored in :math:`g`.
   Both :math:`g` (manifold) and the serialised :math:`q_{WB}` (flat vector)
   encode the same orientation; ``BuildInitialState`` populates them from the
   same configuration, and they remain consistent throughout integration.

.. doxygennamespace:: Aetherion::RigidBody
   :content-only:

Environment
-----------

Atmospheric models, gravity acceleration models, and WGS-84 geodetic constants.

* **US Standard Atmosphere 1976** — to 85 km; density, pressure, temperature, and speed of
  sound as functions of altitude.  CppAD-friendly.
* **Gravity models** — ``CentralGravity(r, mu)`` (inverse-square) and
  ``J2(r, mu, Re, J2)`` (first zonal harmonic).
* **Gravity fields** — ``SphericalHarmonicField``: GEM-T1 to degree 8, or any static
  model in an ICGEM ``.gfc`` file. Limits and accuracy of all models: :doc:`gravity_models`.
* **Sun and Moon** — ``EphemerisArc``, the path of a body over a run as one polynomial,
  ``ReadEphemerisArcs``, ``EphemerisTime`` (from UTC), and ``ThirdBodyGravity(r, s, mu)``.
* **Earth orientation** — ``ComputeEarthOrientation``: precession, nutation, sidereal time and
  polar motion at a UTC time, from J2000 to ECEF.
* **Thermosphere** — ``MarshallThermosphere``: density and temperature from 90 km up, for
  given solar activity (:doc:`howto/add_drag_in_orbit`).
* **From the ground to space** — ``GroundToSpaceAtmosphere``: the two above as one smooth
  atmosphere, for launch and reentry (:doc:`howto/fly_launch_and_reentry`).
* **Sunlight** — ``SolarPressure`` and ``SunlitFraction``, the pressure and the shadow of the
  Earth (:doc:`howto/add_solar_radiation`).
* **World Magnetic Model** — ``WorldMagneticField_NED_nT(lat, lon, alt, year)``,
  WMM2025 to degree 12, checked against NOAA's 100 reference values. Valid from
  2025.0 to 2030.0; it throws outside that window and at the poles.
* **WGS-84 constants** — ``kSemiMajorAxis_m``, ``kFlattening``, ``kGM_m3_s2``,
  ``kJ2``, ``kEarthAngularVelocity_rad_s`` and others in ``Aetherion::Environment::WGS84``.

.. doxygennamespace:: Aetherion::Environment
   :content-only:

Coordinate Transforms
---------------------

Geodetic ↔ ECEF ↔ ECI conversions, NED frame utilities, and attitude decomposition.

**Frame definitions** used throughout:

* **ECI** (Earth-Centred Inertial) — origin at Earth's centre, axes fixed to
  distant stars; used as the integration frame.
* **ECEF** (Earth-Centred Earth-Fixed) — same origin, rotates with Earth at
  :math:`\dot{\theta}_{ERA}`.
* **NED** (North-East-Down) — local tangent frame at a surface point;
  right-handed with x = North, y = East, z = Down.
* **Body** — x forward, y right, z down.

All functions accept a template scalar ``S`` and are CppAD-friendly.

**Transform chain** (forward — local to inertial):

.. code-block:: text

   Geodetic (φ, λ, h)
       → ECEF  [GeodeticToECEF]
       → ECI   [ECEFToECI, requires θ_ERA]
       → launch state [MakeLaunchStateECI]

**Transform chain** (inverse — inertial to local):

.. code-block:: text

   ECI position
       → ECEF  [ECIToECEF]
       → Geodetic (φ, λ, h)  [ECEFToGeodeticWGS84]
       → NED   [ECEFToNED / ECIToNED]
       → local orientation  [QuaternionToAzZenRollNED]

.. doxygennamespace:: Aetherion::Coordinate
   :content-only:

Serialization
-------------

JSON (de)serialization for all configuration and state types, built on
`nlohmann/json <https://github.com/nlohmann/json>`_.

* ``LoadConfig(filename)`` / ``LoadConfig(json)`` — load a
  :cpp:struct:`Aetherion::RigidBody::Config` from a JSON file or a pre-parsed
  ``nlohmann::json`` object.
* ``LoadConfigFromString(str)`` — parse and validate a JSON string directly
  (throws ``std::runtime_error`` on empty input, parse failure, or schema mismatch).
* ``from_json`` / ``to_json`` specialisations for all configuration structs:
  ``GeodeticPoseNED``, ``VelocityNED``, ``BodyRates``, ``InertialParameters``,
  ``AerodynamicParameters``, and ``Config``.

.. doxygennamespace:: Aetherion::Serialization
   :content-only:

Simulation Framework
--------------------

Application base class, argument parser, simulator interface, and telemetry types.

**Simulator class hierarchy** — all concrete simulators inherit from
:cpp:class:`Aetherion::Simulation::ISimulator`:

The full signature is ``ISimulator<VF, Snapshot, EuclidDim, IntegratorPolicy>`` where
``EuclidDim`` defaults to 7 and ``IntegratorPolicy`` defaults to ``RadauIIA_RKMK_ProductSE3``.
Existing two-parameter instantiations ``ISimulator<VF, Snapshot>`` are unchanged.
Increase ``EuclidDim`` to extend the Euclidean state (e.g. for Kalman-filter augmentation).
Pass a custom ``IntegratorPolicy`` to use an alternative integrator.

``TwoStageRocketSimulator<EuclidDim, IntegratorPolicy>`` uses the same parameters
directly, with ``ExplicitDop853_RKMK_ProductSE3`` as the default integrator. It does not inherit ``ISimulator`` because it requires mutable access
to the state for the discontinuous staging mass drop.

.. graphviz::
   :caption: ISimulator inheritance — one concrete class per NASA scenario group

   digraph Simulators {
     graph [rankdir=TB fontname="sans-serif" fontsize=11]
     node  [shape=box style="filled,rounded" fontname="sans-serif" fontsize=9]
     edge  [arrowhead=empty color="#555"]

     IS [label="ISimulator\<VF, Snapshot, EuclidDim, IntegratorPolicy\>"
         fillcolor="#DBEAFE" color="#1D4ED8" shape=box]

     DS  [label="DraglessSphereSimulator\n(Scenarios 1, 9, 10)"
          fillcolor="#EFF6FF" color="#1D4ED8"]
     SW  [label="SphereWithAtmosphericDragSimulator\n(Scenario 6)"
          fillcolor="#EFF6FF" color="#1D4ED8"]
     TN  [label="TumblingBrickNoDampingSimulator\n(Scenario 2)"
          fillcolor="#EFF6FF" color="#1D4ED8"]
     TW  [label="TumblingBrickWithDampingSimulator\n(Scenario 3)"
          fillcolor="#EFF6FF" color="#1D4ED8"]
     SSW [label="DroppedSphereSteadyWindSimulator\n(Scenario 7)"
          fillcolor="#EFF6FF" color="#1D4ED8"]
     S2W [label="DroppedSphere2DWindShearSimulator\n(Scenario 8)"
          fillcolor="#EFF6FF" color="#1D4ED8"]

     IS -> DS
     IS -> SW
     IS -> TN
     IS -> TW
     IS -> SSW
     IS -> S2W
   }

**Application class hierarchy** — concrete applications follow the
**Template Method** pattern defined in
:cpp:class:`Aetherion::Simulation::Application`:

.. graphviz::
   :caption: Application inheritance — one concrete subclass per scenario executable

   digraph Applications {
     graph [rankdir=TB fontname="sans-serif" fontsize=11]
     node  [shape=box style="filled,rounded" fontname="sans-serif" fontsize=9]
     edge  [arrowhead=empty color="#555"]

     App [label="Application\n(defines run() loop + virtual hooks)"
          fillcolor="#D1FAE5" color="#065F46" shape=box]

     DA  [label="DraglessSphereApplication\n(Scenario 1)"
          fillcolor="#ECFDF5" color="#065F46"]
     SWA [label="SphereWithAtmosphericDragApplication\n(Scenario 6)"
          fillcolor="#ECFDF5" color="#065F46"]
     TNA [label="TumblingBrickNoDampingApplication\n(Scenario 2)"
          fillcolor="#ECFDF5" color="#065F46"]
     TWA [label="TumblingBrickWithDampingApplication\n(Scenario 3)"
          fillcolor="#ECFDF5" color="#065F46"]
     ECA [label="EastwardCannonballApplication\n(Scenario 9)"
          fillcolor="#ECFDF5" color="#065F46"]
     NCA [label="NorthwardCannonballApplication\n(Scenario 10)"
          fillcolor="#ECFDF5" color="#065F46"]
     SWW [label="DroppedSphereSteadyWindApplication\n(Scenario 7)"
          fillcolor="#ECFDF5" color="#065F46"]
     S2A [label="DroppedSphere2DWindShearApplication\n(Scenario 8)"
          fillcolor="#ECFDF5" color="#065F46"]

     App -> DA;  App -> SWA; App -> TNA; App -> TWA
     App -> ECA; App -> NCA; App -> SWW; App -> S2A
   }

**Template Method pattern** — :cpp:class:`Aetherion::Simulation::Application` defines
the simulation loop in ``run()`` and exposes the following virtual hooks for
subclasses to override:

.. list-table::
   :header-rows: 1
   :widths: 35 65

   * - Hook
     - Responsibility
   * - ``prepareSimulation()``
     - Allocate and initialise all simulation objects before the loop starts.
   * - ``writeInitialSnapshot(ofstream&)``
     - Write the :math:`t=0` state to the output CSV.
   * - ``stepAndRecord(ofstream&, double t, bool doWrite)``
     - Advance by one time step; write to CSV only when ``doWrite`` is true.
   * - ``logFinalSummary()``
     - Print end-of-simulation diagnostics.

:cpp:class:`Aetherion::Simulation::ArgumentParser` parses ``--timeStep``,
``--startTime``, ``--endTime``, ``--inputFileName``, ``--outputFileName``, and
``--writeInterval`` from ``argv``, throwing ``std::invalid_argument`` on
unknown flags, missing values, or constraint violations.

``--startTime`` is the epoch of the run: it sets the initial Earth rotation
angle, and the ``time`` column of the output is the time elapsed since it, so
a run lasts ``endTime - startTime`` and its first row is at ``time = 0``.
(Until v0.17.2 a nonzero ``--startTime`` ran from 0 to ``endTime`` instead --
pre-DOI audit finding F08.)
A step that fails without advancing the clock is retried at most three times;
then the run stops with an error instead of looping (audit finding F09).

.. doxygennamespace:: Aetherion::Simulation
   :content-only:
