.. ------------------------------------------------------------------------------
.. Project: Aetherion
.. Copyright (c) 2025-2026, Onur Tuncer, PhD, Istanbul Technical University
..
.. SPDX-License-Identifier: MIT
.. License-Filename: LICENSE
.. ------------------------------------------------------------------------------

.. _NASA TM-2015-218675: https://ntrs.nasa.gov/citations/20150001263

.. _example_f16_steady_flight:

F-16 Steady Straight-and-Level Flight (NASA TM-2015-218675 Atmospheric Scenario 11)
====================================================================================

**Reference:** `NASA TM-2015-218675`_,
*Atmospheric and Space Flight Vehicle Equations of Motion*,
Appendix C, Section C.1.11 — Subsonic F-16 Trimmed Flight across Earth.

This is the most complex validation case in the NASA reference: a full
**six-degree-of-freedom** simulation of the F-16 Fighting Falcon in
steady, straight-and-level flight at 335.15 KTAS, 10 013 ft MSL, heading
45° over Kitty Hawk, NC.  It exercises every subsystem that the preceding
atmospheric scenarios built up — J₂ gravity, WGS-84 geodesy, US 1976
atmosphere, and the complete DAVE-ML F-16 aerodynamic, propulsion, and
inertia model chain.

Unlike earlier scenarios, the aircraft *must first be trimmed*: the
initial pitch angle, elevator deflection, and throttle setting are unknown
and must be found by solving the six-DOF equilibrium equations before the
simulation can be started.  The trim algorithm is a central contribution
of this example.

Scenario Parameters
-------------------

.. list-table::
   :header-rows: 1
   :widths: 38 30 32

   * - Parameter
     - Value
     - Notes
   * - Location
     - 36.019 17° N, 75.674 44° W
     - Kitty Hawk (KFFA), NC
   * - Altitude
     - 10 013 ft (3 051.96 m)
     - Geometric altitude MSL
   * - Heading
     - 45° (NE)
     - True course
   * - True airspeed
     - 335.15 KTAS = 565.685 ft/s = 172.37 m/s
     - Subsonic (:math:`\text{Mach}\approx 0.525`)
   * - Earth-relative velocity (NED)
     - [400, 400, 0] ft/s = [121.92, 121.92, 0] m/s
     - Wings-level, level flight
   * - Body angular rates
     - [0, 0, 0] rad/s
     - At trim (no rotation)
   * - Duration
     - 180 s
     - Full scenario

DAVE-ML Model Chain
-------------------

All aerodynamic, propulsion, and inertia data are loaded from the
AIAA S-119 DAVE-ML files distributed with the F-16 reference model
(``data/F16_S119_source/``):

.. list-table::
   :header-rows: 1
   :widths: 28 22 50

   * - File
     - Reader class
     - Contents
   * - ``F16_inertia.dml``
     - :cpp:class:`DAVEMLReader` + ``LoadInertiaFromDAVEML``
     - Mass (slug), :math:`I_{xx}`, :math:`I_{yy}`, :math:`I_{zz}`,
       :math:`I_{xz}`, CG offsets
   * - ``F16_aero.dml``
     - :cpp:class:`DAVEMLAeroModel`
     - Six non-dimensional aero coefficients
       (:math:`C_X, C_Y, C_Z, C_l, C_m, C_n`) as functions of
       TAS, :math:`\alpha`, :math:`\beta`, body rates, and control
       surfaces; 1-D and 2-D gridded look-up tables with MathML
       arithmetic and :math:`\langle\text{piecewise}\rangle` branching
   * - ``F16_prop.dml``
     - :cpp:class:`DAVEMLPropModel`
     - Thrust :math:`F_{EX}` [lbf] as a function of power level [%],
       altitude [ft], and Mach number via a 3-D gridded table.
       Moment outputs (:math:`T_{EL}`, :math:`T_{EM}`, :math:`T_{EN}`)
       are zero in this model (simplified Stevens & Lewis convention)

Inertial Parameters
^^^^^^^^^^^^^^^^^^^

Loaded from ``F16_inertia.dml`` at the standard 35 % MAC centre-of-gravity
position (:math:`\Delta x_{CG} = 0`):

.. list-table::
   :header-rows: 1
   :widths: 30 35 35

   * - Parameter
     - DAVE-ML value
     - SI value
   * - Mass :math:`m`
     - 637.160 slug
     - 9 298.6 kg
   * - :math:`I_{xx}` (roll)
     - 9 496 slug·ft²
     - 12 875 kg·m²
   * - :math:`I_{yy}` (pitch)
     - 55 814 slug·ft²
     - 75 674 kg·m²
   * - :math:`I_{zz}` (yaw)
     - 63 100 slug·ft²
     - 85 552 kg·m²
   * - :math:`I_{xz}` (cross)
     - 982 slug·ft²
     - 1 331 kg·m²

Aerodynamic Reference Geometry
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

.. list-table::
   :header-rows: 1
   :widths: 40 30 30

   * - Quantity
     - English
     - SI
   * - Wing area :math:`S_{\mathrm{ref}}`
     - 300 ft²
     - 27.87 m²
   * - Mean aero chord :math:`\bar{c}`
     - 11.32 ft
     - 3.451 m
   * - Wing span :math:`b`
     - 30 ft
     - 9.144 m

Moment Reference Centre Correction
-----------------------------------

.. important::

   The DAVE-ML aerodynamic model computes the pitching-moment coefficient
   :math:`C_m` **about the aerodynamic centre (AC) at 25 % MAC**.
   The equations of motion are written **about the centre of gravity (CG)
   at 35 % MAC** (standard loading).  The moment must be transferred before
   it enters the force-balance equations.

The transfer formula is:

.. math::

   M_{y,\text{CG}} = C_m \, q \, S \, \bar{c}
                   + \underbrace{x_{\text{CG/AC}}}_{1.132\ \text{ft}} \cdot F_{Z,\text{aero}}

where :math:`x_{\text{CG/AC}} = (35\% - 25\%) \times \bar{c} = 0.10 \times 11.32\ \text{ft} = 1.132\ \text{ft}`
(0.345 m) is the aft distance from the AC to the CG.  At the NASA trim
condition:

.. math::

   x_{\text{CG/AC}} \cdot F_{Z,\text{aero}}
   = 1.132\ \text{ft} \times (-20\,424\ \text{lbf})
   = +23\,120\ \text{ft·lbf}

This term is the **entire** source of the :math:`M_{y,\text{CG}} = 23\,120` ft·lbf
reported in the NASA reference CSV at :math:`t = 0` — not an engine moment arm,
not a reference-point error.  Without this correction, the trim converges to
the wrong angle of attack (:math:`\alpha \approx 2.35°` instead of the correct
:math:`\alpha \approx 2.64°`).

The correction is applied in two places:

1. :cpp:class:`F16AeroPolicy` — adds :math:`x_{\text{CG/AC}} \times F_Z` to
   ``wrench.f(1)`` (body-Y moment) during simulation.
2. :cpp:class:`TrimSolver` — adds the same term to the pitch-moment residual
   :math:`r[1]` during stage-1 Newton iteration.

Both use the same constant so the trim operating point and the simulation
physics are exactly consistent.

Trim Algorithm
--------------

For straight-and-level flight (no sideslip, no bank, no angular rates), the
six-DOF equilibrium collapses to three independent equations:

.. math::

   \underbrace{C_Z(\alpha, \delta_e) \cdot q \cdot S \;+\; W \cos\alpha}_{\text{Fz balance}} = 0
   \qquad (1)

.. math::

   \underbrace{C_m(\alpha, \delta_e) \cdot q \cdot S \cdot \bar{c}
             + x_{\text{CG/AC}} \cdot C_Z(\alpha, \delta_e) \cdot q \cdot S}_{\text{My\_CG balance}} = 0
   \qquad (2)

.. math::

   \underbrace{C_X(\alpha, \delta_e) \cdot q \cdot S + F_{EX} - W \sin\alpha}_{\text{Fx balance}} = 0
   \qquad (3)

with three unknowns: angle of attack :math:`\alpha`, elevator deflection
:math:`\delta_e`, and throttle :math:`\mathrm{pwr}` (which determines
:math:`F_{EX}`).

The solver exploits the physical structure by **decoupling** (3) from (1)–(2):

**Stage 1 — 2-D Newton-Raphson for** :math:`(\alpha,\, \delta_e)`

Equations (1) and (2) depend only on the aerodynamic model; throttle does
not appear.  A 2×2 Newton iteration is run with an **exact CppAD Jacobian**
recorded through the DAVE-ML lookup tables:

.. code-block:: text

   x = [α_deg,  δe_deg]

   r[0] = CZ(α, δe) × q × S  +  W cos α   [lbf]
   r[1] = Cm(α, δe) × q × S × c̄  +  x_cg_ac × CZ(α, δe) × q × S   [ft·lbf]

   iterate:  J × Δx = −r    (J exact via CppAD forward-mode)
             x ← x + Δx

Convergence criterion: :math:`\|r\| < 10^{-5}` lbf.  Typical convergence
in 5–8 iterations.

**Stage 2 — 1-D prop-model inversion for** :math:`\mathrm{pwr}`

Once :math:`\alpha` and :math:`\delta_e` are known, equation (3) gives the
**required thrust** directly:

.. math::

   F_{EX,\text{req}} = W \sin\alpha - C_X(\alpha, \delta_e) \cdot q \cdot S

The prop model :math:`F_{EX}(\mathrm{pwr},\, h,\, \text{Mach})` is then
inverted by **bisection** over :math:`\mathrm{pwr} \in [0\%,\, 100\%]`:

.. code-block:: text

   lo = 0 %,   hi = 100 %
   loop until |F_EX(mid) − F_EX_req| < 10⁻⁴ lbf:
       mid = (lo + hi) / 2
       if F_EX(mid) < F_EX_req:  lo = mid
       else:                      hi = mid

The bisection is valid because :math:`F_{EX}` is monotonically increasing
in power level at constant altitude and Mach.

Trim Result (Scenario 11)
^^^^^^^^^^^^^^^^^^^^^^^^^

Running the solver at the Scenario-11 flight condition:

.. code-block:: text

   W     = 20 423 lbf   (637.16 slug × 32.053 ft/s² apparent gravity — static
                         weight 20 509 lbf less 86 lbf rotating-Earth relief)
   V     = 565.685 ft/s  (335.15 KTAS)
   h     = 10 013 ft
   Mach  = 0.525
   q_bar = 281 psf
   x_cg_ac = 1.132 ft

   Stage 1 (2D Newton, 6 iterations):
     α     = 2.6391°      (NASA sims 04 / 05: 2.6387° / 2.6389°)
     δe    = −3.23°

   Stage 2 (bisection, 60 iterations):
     F_EX_req = 2 361 lbf
     pwr   = 13.87 %

   Final residual: ‖r‖ = 4.3 × 10⁻⁷ lbf   (< 10⁻⁵ convergence threshold)

The angle of attack lands inside the 0.0002° spread of the two NASA reference
simulations that hold altitude.  :math:`W` here is the *apparent* weight of
level flight, not the static one — the subject of the next section.

.. _trim_rotating_earth:

Trimming over a rotating, curved Earth
--------------------------------------

Up to release 0.14.1 the solver above was fed the static weight
:math:`m\,|\mathbf{g}_{J2}|` and returned :math:`\alpha = 2.656°` for
Scenario 11, against a quoted NASA value of 2.643°.  The gap was put down to
table precision.  It was not: released open-loop from that "trim", the vehicle
climbed 89 ft in 180 s, and 714 ft at the Mach 2 Scenario-12 point.  Four
things were wrong, all of them consequences of integrating in ECI while
trimming as if the Earth were flat and still.

**1. Apparent weight.**  J2 gravity is mass attraction only.  A vehicle holding
constant geodetic altitude rides a curved path around a rotating Earth, and
gravity supplies the centripetal acceleration of that path.  Only the remainder
is carried by the wing:

.. math::

   g_\mathrm{app}
   = G_D \;-\; \frac{V_N^2}{M+h}
         \;-\; \frac{\bigl(V_E + \Omega\,(N+h)\cos\varphi\bigr)^2}{N+h}

with :math:`G_D` the J2 attraction along the geodetic vertical, :math:`M` and
:math:`N` the meridian and prime-vertical radii of curvature, and
:math:`V_N, V_E` the Earth-relative velocity.  Expanding the square gives the
three familiar pieces — centrifugal :math:`\Omega^2 (N+h)\cos^2\varphi`, Eötvös
:math:`2\,\Omega V_E \cos\varphi`, and path curvature :math:`V^2/R`:

.. list-table::
   :header-rows: 1
   :widths: 30 14 14 14 14 14

   * - Scenario
     - Centrifugal
     - Eötvös
     - Curvature
     - Relief
     - Δα
   * - 11 — M 0.53, heading 045°
     - 0.0222
     - 0.0144
     - 0.0047
     - 0.42 % (86 lbf)
     - −0.0173°
   * - 12 — M 2.0, heading 045°
     - 0.0222
     - 0.0509
     - 0.0582
     - 1.34 % (275 lbf)
     - −0.0079°
   * - 15 — 89.95° N, heading 090°
     - 0.0000
     - 0.0000
     - 0.0046
     - 0.05 % (10 lbf)
     - −0.0019°
   * - 16 — equator, heading 000°
     - 0.0339
     - 0.0000
     - 0.0047
     - 0.39 % (81 lbf)
     - −0.0162°

Accelerations are in m/s².  The relief depends on heading — an eastbound trim
carries less lift than a westbound one — and at Mach 2 it is three times
larger than subsonic, yet moves :math:`\alpha` by half as much: dynamic pressure
is six times higher, so :math:`\partial\alpha/\partial W` falls from 0.041° to
0.0059° per percent of weight.  Implemented as
:cpp:func:`LevelFlightTrimWeight_lbf` in
:file:`Aetherion/FlightDynamics/Trim/TrimWeight.h`.

**2. The altitude the aero policy sees.**  :cpp:func:`GeometricAltitude_m`
subtracted a first-order-in-flattening surface radius,
:math:`a\,(1 - f\sin^2\lambda)`.  The dropped :math:`a f^2` term is not small:
the result read 24 m low at 36° N (27 m at 45°), vanishing only at the equator
and the poles.  The trim solver works from the geodetic altitude, so
:cpp:class:`F16AeroPolicy` saw air 0.25 % denser than the trim had balanced —
another 50 lbf of lift.  It now uses the exact ellipse radius
:math:`b/\sqrt{1 - e^2\cos^2\lambda}`, good to 2 cm at 3 km.

**3. Body rates.**  "Rates = 0" at trim means attitude fixed against the
local-level frame, which itself tips forward at the transport rate
:math:`V/(R+h)` as the vehicle moves over the curved surface, on top of the
Earth's rotation.  :cpp:func:`LevelFlightBodyRates` supplies the transport rate
to the initial state, and :cpp:member:`TrimInputs::bodyRates` lets the solver
evaluate the aero damping terms at the same rate the aero policy will see.
The terms are tiny — :math:`C_{m_q}\hat q \approx 2\times10^{-6}` — but at
Mach 2 that moment alone starts a 44 ft phugoid.

**4. Rates relative to the air, not to the stars.**  :cpp:class:`F16AeroPolicy`
fed the ECI-relative body rate to the damping derivatives.  The atmosphere
rotates with the Earth, so the rate that matters is
:math:`\boldsymbol\omega_{B/\mathrm{ECEF}}`.  The difference is only
7.3 × 10⁻⁵ rad/s, but it is steady: roll damping worked against the Earth-rate
component along the nose and slowly banked the trimmed aircraft off its heading.
Over 180 s of Scenario 11 that put the heading 0.9° from the NASA reference.
The examples also inherited an initial bank of −0.172° from simulation 02;
simulations 04 and 05 start wings-level, and so now do the examples and the
``F16Plant`` default.

With all four in place the trim agrees with the NASA reference simulations
that hold altitude, at every F-16 trim point in the check-case set:

.. list-table::
   :header-rows: 1
   :widths: 22 16 16 16 16

   * - Scenario
     - 0.14.1
     - Now
     - NASA sim 04
     - NASA sim 05
   * - 11  α
     - 2.65609°
     - 2.63894°
     - 2.63873°
     - 2.63893°
   * - 12  α
     - −0.73376°
     - −0.74156°
     - −0.74158°
     - −0.74158°
   * - 15  α
     - 2.68904°
     - 2.68721°
     - 2.68710°
     - 2.68722°
   * - 16  α
     - 2.68153°
     - 2.66540°
     - 2.66529°
     - 2.66540°
   * - 11  F\ :sub:`Z` at t = 0
     - −20 537.4 lbf
     - −20 401.3 lbf
     - −20 401.3 lbf
     - −20 401.3 lbf
   * - 12  F\ :sub:`Z` at t = 0
     - −20 526.6 lbf
     - −20 193.7 lbf
     - −20 193.8 lbf
     - −20 193.8 lbf
   * - 11  max \|Δh\|, 180 s open loop
     - 88.9 ft
     - 0.1 ft
     - 0.1 ft
     - 0.1 ft
   * - 12  max \|Δh\|, 180 s open loop
     - 714 ft
     - 0.6 ft
     - 0.9 ft
     - 0.1 ft
   * - 11  heading at 180 s
     - 43.97°
     - 45.47°
     - 45.53°
     - 45.53°
   * - 12  heading at 180 s
     - 45.46°
     - 46.14°
     - 46.17°
     - 46.17°

.. warning::

   **NASA simulation 02 is not a trim reference.**  The 2.643° figure quoted
   throughout earlier versions of this page is the initial pitch of
   ``Atmos_11_sim_02.csv``.  That simulation is itself out of trim against the
   rotating-Earth terms: its body-Z force at t = 0 carries only part of the
   relief (three quarters of it in Scenario 11, a third in Scenario 12), and
   within 180 s it wanders 45 ft off altitude in Scenario 11 and 459 ft in
   Scenario 12, where simulations 04 and 05 stay within a foot.  Matching
   simulation 02's α therefore means reproducing part of its error.  Compare
   trim quantities against simulations 04 and 05.

One term is deliberately left out of the initial body rates: the rhumb-line
part of the transport rate, :math:`-V_E\tan\varphi/(N+h)` about the vertical.
Wings-level flight follows a great circle, along which the heading drifts on its
own, and the term is singular at the pole.  NASA simulation 05 includes it and
simulation 04 does not; their headings agree to 0.003° after 180 s, so it does
not matter.

Physics Model
-------------

The simulation assembles the following policy combination, defined in
:file:`Aetherion/FlightDynamics/Policies/F16/F16Types.h`:

.. code-block:: cpp

   using F16VF = RigidBody::VectorField<
       FlightDynamics::J2GravityPolicy,   // WGS-84 J₂ oblateness gravity
       FlightDynamics::F16AeroPolicy,     // DAVE-ML six-coeff aero model
       FlightDynamics::F16PropPolicy,     // DAVE-ML thrust table
       FlightDynamics::ConstantMassPolicy // fixed fuel state
   >;

   using F16Stepper = RigidBody::SixDoFStepper<F16VF>;

F16AeroPolicy
^^^^^^^^^^^^^

:cpp:class:`F16AeroPolicy` wraps :cpp:class:`DAVEMLAeroModel` and is the
aerodynamic counterpart of the simpler :cpp:struct:`DragOnlyAeroPolicy` used
in spherical drop tests.  At each integration stage it:

1. Computes the **atmosphere-relative velocity** in the body frame,
   accounting for Earth's rotation:

   .. math::

      \mathbf{v}_{\text{rel}} = \mathbf{v}_B
                               - R^T \!\cdot\! (\boldsymbol{\omega}_E \times \mathbf{r}_{\text{ECI}})

2. Derives the **aerodynamic angles and true airspeed**:

   .. math::

      \alpha = \arctan\!\left(\frac{w}{u}\right), \quad
      \beta  = \arcsin\!\left(\frac{v}{V_T}\right), \quad
      V_T    = \|\mathbf{v}_{\text{rel}}\|

3. Computes the **geometric altitude** using the first-order WGS-84
   flattening correction (avoids the 4 km systematic error of the naive
   :math:`|\mathbf{r}| - a_{\text{eq}}` formula at mid-latitudes):

   .. math::

      h \approx |\mathbf{r}| - a \left(1 - f \sin^2\lambda_c\right)

   where :math:`\lambda_c = \arcsin(r_z / |\mathbf{r}|)` is the geocentric
   latitude.

4. Evaluates :cpp:class:`DAVEMLAeroModel` with
   :math:`\{V_T, \alpha, \beta, p, q, r, \delta_e, \delta_a, \delta_r\}` →
   :math:`\{C_X, C_Y, C_Z, C_l, C_m, C_n\}`.

5. Converts to **dimensional forces and moments in SI**, applying the
   AC-to-CG moment transfer described above:

   .. math::

      F_X &= C_X \, q \, S \cdot k_{\text{lbf→N}}  \\
      F_Z &= C_Z \, q \, S \cdot k_{\text{lbf→N}}  \\
      M_{y,\text{CG}} &= \left(C_m \, q \, S \, \bar{c}
                               + x_{\text{CG/AC}} \cdot C_Z \, q \, S\right) \cdot k_{\text{ft·lbf→N·m}}  \\
      M_{x} &= C_l \, q \, S \, b \cdot k_{\text{ft·lbf→N·m}}  \\
      M_{z} &= C_n \, q \, S \, b \cdot k_{\text{ft·lbf→N·m}}

F16PropPolicy
^^^^^^^^^^^^^

:cpp:class:`F16PropPolicy` wraps :cpp:class:`DAVEMLPropModel`.  At each
stage it:

1. Computes atmosphere-relative TAS using the same Earth-rotation correction
   as :cpp:class:`F16AeroPolicy`.
2. Derives altitude (flattening-corrected) and Mach number from the US 1976
   atmosphere.
3. Evaluates the DAVE-ML propulsion model:
   :math:`F_{EX}(\mathrm{pwr},\, h,\, \text{Mach})` → thrust in N.
4. Evaluates propulsion moments directly from the DAVE-ML model (TEM = 0;
   thrust line passes through the CG for the F-16).

.. code-block:: cpp

   // At trim:
   //   pwr   = 13.90 %,   alt = 10 013 ft,   Mach = 0.525
   //   F_EX  = 9 032 N  (2 030 lbf)
   //   F_Y   = F_Z = 0  (aligned engine, symmetric)
   //   M_x   = M_y = M_z = 0  (TEM = 0 in DML)

CppAD Compatibility
^^^^^^^^^^^^^^^^^^^

All three model classes — :cpp:class:`DAVEMLAeroModel`,
:cpp:class:`DAVEMLPropModel`, and the two policy wrappers — are templated
on the scalar type ``S`` and support ``S = CppAD::AD<double>``.

The flight itself uses the explicit DOP853 and needs no derivatives.  The trim
solver does, and so does the implicit Radau IIA integrator, which records a CppAD
tape through the complete VectorField (gravity + aero + prop).  The two
critical compatibility fixes required for the DAVE-ML lookup tables are:

* **Index selection** — the breakpoint segment index is a step function
  of the input and cannot be differentiated.  It is found by comparing the
  AD input with the breakpoints; CppAD records those comparisons, so the
  index is a constant of the tape and the tape reports (through
  ``compare_change_number()``) when a later evaluation falls in another
  segment, at which point the Newton evaluator re-records it.  Reducing
  the input to a ``double`` first, as was done until v0.17.2, recorded
  nothing, and a step whose stages crossed a breakpoint was solved on the
  wrong segment (pre-DOI audit finding F01).  All six F-16 scenarios (11, 12,
  13.1--13.4) were rerun after the change with the run parameters stated in
  this chapter: no checkpoint value in their tables moves by more than one
  unit in the sixth significant figure, so the tables stand as printed.
* **Interpolation weight** — the weight :math:`w = (x - b_i)/(b_{i+1} - b_i)`
  *must* be computed from the original AD variable ``input`` (not from the
  frozen double) so that ``d(weight)/d(input) = 1/\text{span}`` is correctly
  propagated through the tape.

Architecture
------------

.. code-block:: text

   Simulation::Application                      (base — Template Method)
       └── F16SteadyFlightApplication
               prepareSimulation()
                   load inertia from F16_inertia.dml
                   load aero model from F16_aero.dml
                   load prop model from F16_prop.dml
                   run TrimSolver (Stage 1: alpha,el  Stage 2: throttle)
                   log propulsive wrench at trim
                   build ECI initial state
                   construct F16SteadyFlightSimulator

   Simulation::ISimulator<F16VF, Snapshot1>
       └── F16SteadyFlightSimulator
               step()                DOP853 RKMK (explicit, order 8)
               snapshot()            state → Snapshot1 (ECI → geodetic, US1976)
               snapshot2()           Snapshot1 → Snapshot2 (31-col NASA format)
               currentTheta()        θ(t) = θ₀ + ωE · t

   FlightDynamics::TrimSolver
       solveStage1()   2D CppAD Newton   (α, δe) from Fz=0, My_CG=0
       solveStage2()   1D bisection      pwr from F_EX(pwr, h, Ma) = F_EX_req

The three DAVE-ML model objects are heap-allocated once and shared via
``std::shared_ptr<const T>`` between the trim solver and the two policies;
no redundant file I/O or table construction occurs.

Configuration
-------------

Unlike earlier scenarios, **no JSON config file is read at runtime**.  All
aircraft parameters come from the DAVE-ML files; flight-condition constants
and the CG offset are compile-time definitions in
:file:`src/Examples/F16SteadyFlight/F16SteadyFlight.cpp`:

.. code-block:: cpp

   constexpr double kLat_deg      =  36.01917;   // Kitty Hawk, NC
   constexpr double kLon_deg      = -75.67444;
   constexpr double kAlt_ft       =  10013.0;
   constexpr double kHeading_deg  =  45.0;        // NE course
   constexpr double kRoll_deg     =   0.0;         // wings-level, as NASA sims 04/05
   constexpr double kTAS_fps      =  565.685;      // 335.15 KTAS

   // CG distance aft of the aerodynamic reference centre (AC).
   // (35% − 25%) / 100 × 11.32 ft × 0.3048 m/ft = 0.345 m
   constexpr double kXcgFromAC_m  =  (35.0 - 25.0) / 100.0 * 11.32 * 0.3048;

   constexpr double kEngineZ_m    =  0.0;          // confirmed: thrust line ≈ CG

Running
-------

Build the target and run the 180-second simulation:

.. code-block:: bash

   cmake --build out/build/windows-debug --target F16SteadyFlight
   ./F16SteadyFlight \
       --timeStep 0.01 --startTime 0 --endTime 180 \
       --writeInterval 10 \
       --outputFileName f16_s11.csv

Expected startup log:

.. code-block:: text

   Loading inertia from '.../F16_inertia.dml'
     mass = 9298.6439 kg  (637.1596 slug)
     Ixx=12874.8  Iyy=75673.6  Izz=85552.1  Ixz=1331.4  [kg·m²]
   Loading aero model from '.../F16_aero.dml'
   Loading prop model from '.../F16_prop.dml'
   Running trim solver  (W = 20423.0 lbf, V = 565.68 ft/s, h = 10013 ft) ...
   Trim converged:
     alpha = 2.6391 deg      ← NASA sims 04 / 05: 2.6387 / 2.6389 deg
     el    = -3.2325 deg
     pwr   = 13.8738 %
     |r|   = 4.3e-07 lbf
   Propulsive wrench at trim:
     Fx = 9032 N  (2030 lbf)
     Fy = 0.0000 N,  Fz = 0.0000 N
     My = 0.00 N·m  (0.00 ft·lbf)


Step-size convergence
---------------------

Case 11 is an **open-loop** trim simulation.  A convergence study over
dt ∈ {0.1, 0.05, 0.02, 0.01} s confirms full numerical convergence already
at dt = 0.1 s.  The study used a separate 200 s run (``--endTime 200``), 20 s
longer than the 180 s validation run above, so its altitude column is the
200 s value: at 180 s the same dt = 0.01 run reads 10 012.87 ft (−0.13 ft).

.. list-table::
   :header-rows: 1
   :widths: 10 15 12 12 12

   * - dt [s]
     - alt @ 200 s [ft]
     - Δ vs t = 0 [ft]
     - pitch [°]
     - roll [°]
   * - 0.1
     - 10 012.85
     - −0.15
     - 2.6388
     - −0.080
   * - 0.05
     - 10 012.85
     - −0.15
     - 2.6388
     - −0.080
   * - 0.02
     - 10 012.85
     - −0.15
     - 2.6388
     - −0.080
   * - 0.01
     - 10 012.85
     - −0.15
     - 2.6388
     - −0.080

The vehicle is released open-loop and stays within **0.15 ft** of the trim
altitude for the whole 200 s, with pitch constant to 0.0001° — the signature of
a trim that is a genuine equilibrium of the equations being integrated.  Up to
release 0.14.1 the same run climbed 96 ft (and sat 45 ft above NASA simulation
02, which climbs 51 ft itself); see :ref:`trim_rotating_earth` for what was
missing.  NASA simulations 04 and 05 hold altitude to 0.1 ft over their 180 s.
The slow roll to −0.08° is physical — the spiral mode answering the Coriolis
acceleration — and simulation 05 shows the same (−0.073° at 180 s, against
−0.078° here).

Initial Condition Verification
-------------------------------

At :math:`t = 0`, Aetherion's initial conditions against NASA reference
simulation 05 (simulation 02, plotted below, is not in trim — see
:ref:`trim_rotating_earth`):

.. list-table::
   :header-rows: 1
   :widths: 36 32 32

   * - Quantity
     - Aetherion (:math:`t = 0`)
     - NASA reference
   * - Pitch :math:`\theta`
     - 2.6391°
     - 2.6389°
   * - Yaw :math:`\psi`
     - 45.000°
     - 45.000°
   * - Roll :math:`\phi`
     - 0.000°
     - 0.000° (simulation 02: −0.172°)
   * - TAS
     - 172.42 m/s
     - 172.37 m/s (335.16 kt)
   * - Mach
     - 0.5251
     - 0.5251
   * - Altitude
     - 3 051.96 m
     - 3 051.97 m (10 013 ft)
   * - :math:`M_{y,\text{CG}}` (aero)
     - 23 100 N·m
     - 23 120 N·m (23 120 ft·lbf)
   * - :math:`F_Z` (aero, lift)
     - −90 749 N (−20 401.2 lbf)
     - −90 749 N (−20 401.3 lbf)
   * - Inertial body rates :math:`p, q`
     - +0.00250, −0.00394 °/s
     - +0.00253, −0.00394 °/s  (Earth rate + transport rate)

Validation figures
------------------

.. figure:: /_static/f16_s11/fig_overview.png
   :width: 100%
   :alt: Case 11 simulation overview

   Scenario 11 simulation overview.
   Aetherion (blue dashed) vs NASA Atmos_11_sim_05 (red).

.. figure:: /_static/f16_s11/fig_flight_envelope.png
   :width: 100%
   :alt: Case 11 flight envelope (altitude, TAS, Mach)

   Scenario 11 flight envelope — altitude, TAS, Mach.
   Aetherion (blue dashed) vs NASA Atmos_11_sim_05 (red).

.. figure:: /_static/f16_s11/fig_attitude.png
   :width: 100%
   :alt: Case 11 Euler attitude angles

   Scenario 11 Euler attitude angles — pitch, roll, yaw.
   Aetherion (blue dashed) vs NASA Atmos_11_sim_05 (red).

.. figure:: /_static/f16_s11/fig_body_rates.png
   :width: 100%
   :alt: Case 11 body angular rates

   Scenario 11 body angular rates — roll, pitch, yaw rates.
   Aetherion (blue dashed) vs NASA Atmos_11_sim_05 (red).

.. figure:: /_static/f16_s11/fig_position.png
   :width: 100%
   :alt: Case 11 geodetic position

   Scenario 11 geodetic position — altitude, latitude, longitude.
   Aetherion (blue dashed) vs NASA Atmos_11_sim_05 (red).

.. figure:: /_static/f16_s11/fig_ned_velocity.png
   :width: 100%
   :alt: Case 11 NED velocity components

   Scenario 11 NED velocity components — North, East, Down.
   Aetherion (blue dashed) vs NASA Atmos_11_sim_05 (red).

.. figure:: /_static/f16_s11/fig_aero_forces.png
   :width: 100%
   :alt: Case 11 aerodynamic body forces

   Scenario 11 aerodynamic body forces — X, Y, Z.
   Aetherion (blue dashed) vs NASA Atmos_11_sim_05 (red).

.. figure:: /_static/f16_s11/fig_aero_moments.png
   :width: 100%
   :alt: Case 11 aerodynamic body moments

   Scenario 11 aerodynamic body moments — L, M, N.
   Aetherion (blue dashed) vs NASA Atmos_11_sim_05 (red).

.. figure:: /_static/f16_s11/fig_atmosphere.png
   :width: 100%
   :alt: Case 11 atmosphere

   Scenario 11 atmosphere — temperature, density, pressure.
   Aetherion (blue dashed) vs NASA Atmos_11_sim_05 (red).
