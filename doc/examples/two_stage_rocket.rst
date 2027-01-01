.. ------------------------------------------------------------------------------
.. Project: Aetherion
.. Copyright (c) 2025-2026, Onur Tuncer, PhD, Istanbul Technical University
..
.. SPDX-License-Identifier: MIT
.. License-Filename: LICENSE
.. ------------------------------------------------------------------------------

.. _NASA TM-2015-218675: https://ntrs.nasa.gov/citations/20150001263

.. _example_two_stage_rocket:

Two-Stage Rocket to Orbit (NASA TM-2015-218675 Atmospheric Scenario 17)
========================================================================

**Reference:** `NASA TM-2015-218675`_,
*Atmospheric and Space Flight Vehicle Equations of Motion*,
Appendix B, Section B.1.17 — Atmospheric Simulation 17.

**DAVE-ML data files:** :file:`data/TwoStageRocket_S119_source/twostage_aero.dml`,
:file:`twostage_inertia.dml`, :file:`twostage_prop.dml`
(authored by E. M. Queen and B. Jackson, NASA Langley Research Center, 2013).

Scenario Overview
-----------------

This is the most complex atmospheric example in the NASA reference: a full
six-degree-of-freedom simulation of an **open-loop two-stage rocket ascending
to orbit** from the equatorial prime meridian.  Unlike the F-16 scenarios,
the vehicle is not trimmed — it follows a **gravity-turn** trajectory dictated
entirely by its initial attitude and the physical forces acting on it.

Three new phenomena distinguish this example from all earlier scenarios:

1. **Variable mass** — propellant is consumed continuously, shrinking the total
   mass and shifting the centre of gravity (CG) along the body axis.
2. **Stage separation** — when Stage 1 propellant is exhausted the first-stage
   hardware (35 000 kg) is jettisoned instantaneously; Stage 2 ignites
   immediately.
3. **CG–MRC offset** — the DAVE-ML aerodynamic and inertia models define moments
   about a fixed Moment Reference Centre (MRC) while gravity and inertia forces
   act at the (moving) CG; the equations of motion must correct for this offset.

The vehicle is based on Eric Queen's conceptual two-stage-to-orbit design
(source document: *twostagetoorbit.pptx*, NASA LaRC, 2013).

Physics Model
-------------

The simulation composes four physics policies into a single ``VectorField``:

.. code-block:: cpp

   using TwoStageRocketVF = RigidBody::VectorField<
       FlightDynamics::J2GravityPolicy,  // J₂ gravity at the CG; VectorField moves it to the MRC
       RocketAeroPolicy,                 // DAVE-ML CL/CD/CY/Cm/Cn, wind-to-body
       FlightDynamics::AxialThrustPolicy,// body +x thrust from propulsion DML
       FlightDynamics::LinearBurnPolicy  // variable mdot, updated each step (ZOH)
   >;

   using Stepper = RigidBody::SixDoFStepper<TwoStageRocketVF>;

All four policies are evaluated at every stage evaluation of the Radau IIA
RKMK integrator.  The mass properties (inertia matrix, CG offset) and
propulsion state (thrust, mass flow rate) are refreshed once per integration
*step* using a zero-order-hold (ZOH) scheme.

.. _atmos17_inertia_model:

Inertia Model — ``twostage_inertia.dml``
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

The inertia model computes five outputs as piecewise-linear functions of the
cumulative fuel consumed in each stage and a binary staging flag.

**Inputs**

.. list-table::
   :header-rows: 1
   :widths: 30 15 55

   * - Variable ID
     - Unit
     - Description
   * - ``stagedFlag``
     - —
     - 0 = Stage 1 active; > 0 = Stage 2 active (S1 jettisoned)
   * - ``stg1fuelUsed``
     - kg
     - Cumulative Stage-1 propellant consumed
   * - ``stg2fuelUsed``
     - kg
     - Cumulative Stage-2 propellant consumed

**Reference constants**

.. list-table::
   :header-rows: 1
   :widths: 35 15 15 35

   * - Quantity
     - Stage 1 (ignition)
     - Stage 1 (burnout)
     - Notes
   * - Mass :math:`m` [kg]
     - 314 000
     - 134 000
     - Fuel capacity: 180 000 kg
   * - :math:`x_{CG}` [m aft of nose]
     - 16.919
     - 9.422
     - CG travels 7.50 m forward as S1 burns
   * - :math:`I_{xx}` [kg·m²]
     - 353 250
     - 150 750
     - Roll (axial) inertia
   * - :math:`I_{yy} = I_{zz}` [kg·m²]
     - 33 501 637
     - 10 886 637
     - Pitch / yaw inertia (axisymmetric)
   * - MRC position [m aft of nose]
     - 16.919
     - 16.919
     - Fixed during Stage 1

.. list-table::
   :header-rows: 1
   :widths: 35 15 15 35

   * - Quantity
     - Stage 2 (ignition)
     - Stage 2 (burnout)
     - Notes
   * - Mass :math:`m` [kg]
     - 99 000
     - 19 000
     - Fuel capacity: 80 000 kg
   * - :math:`x_{CG}` [m aft of nose]
     - 4.798
     - 3.947
     - CG travels 0.85 m forward as S2 burns
   * - :math:`I_{xx}` [kg·m²]
     - 111 375
     - 21 375
     - Roll inertia (S2 only)
   * - :math:`I_{yy} = I_{zz}` [kg·m²]
     - 941 064
     - 212 385
     - Pitch / yaw inertia (S2 only)
   * - MRC position [m aft of nose]
     - 4.798
     - 4.798
     - Fixed during Stage 2

**Fuel fraction and linear interpolation**

The DML first computes a *remaining fuel fraction* for each stage:

.. math::

   f_i = \frac{C_i - m_{f,i}^{\text{used}}}{C_i}, \qquad f_i \in [0,\,1]

where :math:`C_1 = 180\,000\ \text{kg}` and :math:`C_2 = 80\,000\ \text{kg}`
are the propellant capacities.  :math:`f_i = 1` when the stage is full;
:math:`f_i = 0` at burnout.

Every mass property :math:`P` is then linearly interpolated between its
ignition value :math:`P_{\text{ign}}` and its burnout value
:math:`P_{\text{bo}}`:

.. math::

   P = P_{\text{bo}} + (P_{\text{ign}} - P_{\text{bo}})\,f_i

This single formula covers mass, :math:`x_{CG}`, :math:`I_{xx}`,
:math:`I_{yy}`, and :math:`I_{zz}`.  The active stage is selected by the
piecewise condition on ``stagedFlag``:

.. math::

   P =
   \begin{cases}
     P_{\text{bo,1}} + \Delta P_1\,f_1 & \text{if } \texttt{stagedFlag} = 0 \\
     P_{\text{bo,2}} + \Delta P_2\,f_2 & \text{if } \texttt{stagedFlag} > 0
   \end{cases}

**CG–MRC offset (DXCG)**

The aerodynamic lookup tables define moments about the Moment Reference Centre
(MRC).  Because the CG shifts as propellant is consumed, the DML tracks the
signed offset:

.. math::

   \text{DXCG} = x_{\text{MRC}} - x_{CG}  \quad \text{[m, positive forward]}

During Stage 1, the MRC is fixed at 16.919 m aft of the nose.  As propellant
burns, :math:`x_{CG}` decreases (moves forward), so DXCG grows from 0 m
(at liftoff, where CG ≅ MRC) to +7.50 m at S1 burnout.  During Stage 2 the
MRC shifts to 4.798 m aft of the nose.

All products of inertia (:math:`I_{xz}`, :math:`I_{xy}`, :math:`I_{yz}`) are
identically zero — the vehicle is axisymmetric.

.. figure:: /_static/atmos17/mass_properties_stage1.png
   :alt: Stage 1 mass properties vs. fuel consumed
   :align: center
   :width: 95%

   Stage 1 mass, CG position, roll inertia :math:`I_{xx}`, and pitch/yaw
   inertia :math:`I_{yy}` as functions of cumulative fuel consumed.  All
   quantities vary linearly with fuel fraction :math:`f_1`.

.. figure:: /_static/atmos17/mass_properties_stage2.png
   :alt: Stage 2 mass properties vs. fuel consumed
   :align: center
   :width: 95%

   Stage 2 mass properties after separation.  The much smaller inertias
   (note the axis scales) reflect the slender upper-stage geometry.

.. figure:: /_static/atmos17/cg_mrc_offset.png
   :alt: CG and MRC positions vs. fuel consumed
   :align: center
   :width: 90%

   CG position (solid line) and fixed MRC (dashed) for each stage.  The
   shaded band is the DXCG offset that enters the gravity moment-transfer
   correction.  At Stage 1 liftoff the CG and MRC nearly coincide (DXCG ≈ 0);
   by burnout DXCG has grown to ~7.5 m, creating a substantial gravity moment.

.. _atmos17_prop_model:

Propulsion Model — ``twostage_prop.dml``
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

**Inputs**

.. list-table::
   :header-rows: 1
   :widths: 25 10 65

   * - Variable ID
     - Unit
     - Description
   * - ``stg1firing``
     - —
     - > 0 when Stage 1 is burning
   * - ``stg2firing``
     - —
     - > 0 when Stage 2 is burning

**Engine constants**

.. list-table::
   :header-rows: 1
   :widths: 35 20 20 25

   * - Quantity
     - Stage 1
     - Stage 2
     - Notes
   * - Maximum thrust :math:`T` [N]
     - 17 000 000
     - 5 000 000
     - Constant during burn (no throttle model)
   * - Specific impulse :math:`I_{sp}` [s]
     - 360
     - 390
     - S2 is more efficient (higher-altitude vacuum Isp)

**Thrust (piecewise constant)**

.. math::

   T =
   \begin{cases}
     17\,000\,000\ \text{N} & \text{if } \texttt{stg1firing} > 0 \\
     5\,000\,000\ \text{N}  & \text{if } \texttt{stg2firing} > 0 \\
     0                      & \text{otherwise}
   \end{cases}

Thrust acts solely along the body :math:`+x` axis (nose direction); lateral
and axial moment components from thrust are identically zero:

.. math::

   \mathbf{F}_{\text{thrust}}^B = [T,\ 0,\ 0]^\top, \qquad
   \mathbf{M}_{\text{thrust}}^B = [0,\ 0,\ 0]^\top

**Propellant mass flow rate (Tsiolkovsky)**

The propellant consumption rate follows directly from the rocket equation
definition of specific impulse:

.. math::

   \dot{m} = \frac{T}{I_{sp}\,g_0}, \qquad g_0 = 9.806\,6\ \text{m/s}^2

Numerically:

.. list-table::
   :header-rows: 1
   :widths: 20 20 20 40

   * - Stage
     - :math:`T` [N]
     - :math:`I_{sp}` [s]
     - :math:`\dot{m}` [kg/s]
   * - 1
     - 17 000 000
     - 360
     - :math:`\approx 4\,810.5`
   * - 2
     - 5 000 000
     - 390
     - :math:`\approx 1\,307.3`

At these rates, Stage 1 exhausts its 180 000 kg propellant in
:math:`180\,000 / 4810.5 \approx 37.4\ \text{s}`, and Stage 2 exhausts
its 80 000 kg in :math:`80\,000 / 1307.3 \approx 61.2\ \text{s}`.

.. figure:: /_static/atmos17/propulsion_constants.png
   :alt: Propulsion constants per stage
   :align: center
   :width: 70%

   Maximum thrust and derived propellant mass flow rate for each stage.
   Stage 1 produces 3.4× more thrust and burns propellant 3.7× faster than
   Stage 2; Stage 2 compensates with a 8.3% higher specific impulse.

**Staging event**

When ``RocketStageModel::advance()`` detects that the cumulative
Stage-1 fuel consumed equals the capacity :math:`C_1 = 180\,000\ \text{kg}`,
it sets the staging flag and returns ``true``.  The simulator then applies
a discrete mass drop of :math:`\Delta m = 35\,000\ \text{kg}` to the ODE
state, representing the jettison of the empty Stage-1 hardware:

.. math::

   m^+ = m^- - \Delta m_{\text{S1 dry}}, \qquad
   \Delta m_{\text{S1 dry}}
     = m_{\text{S1 burnout}} - m_{\text{S2 ignite}}
     = 134\,000 - 99\,000
     = 35\,000\ \text{kg}

The MRC immediately shifts from 16.919 m (S1 reference) to 4.798 m
(S2 reference) and the spatial inertia matrix is rebuilt for the S2-only
configuration.

.. _atmos17_aero_model:

Aerodynamic Model — ``twostage_aero.dml``
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

The aerodynamic model receives two scalar inputs — angle of attack
:math:`\alpha` and sideslip angle :math:`\beta` (both in degrees) — and
returns five force/moment coefficients.  All moments are defined about the
current MRC.

**Reference geometry**

.. list-table::
   :header-rows: 1
   :widths: 45 20 35

   * - Quantity (DAVE-ML ID)
     - Value
     - Description
   * - Reference area :math:`S_{\text{ref}}` (``sref``)
     - 7.0 m²
     - Approximate frontal area of the rocket base
   * - Longitudinal ref. length :math:`\bar{c}` (``cbar``)
     - 3.0 m
     - Used to non-dimensionalise pitching moment
   * - Lateral ref. length :math:`b` (``bspan``)
     - 3.0 m
     - Used to non-dimensionalise yawing moment

**Total angle of attack**

Before the drag table lookup the DML computes a *total* angle of attack that
combines both the pitch and sideslip contributions:

.. math::

   \alpha_T = \sqrt{\alpha^2 + \beta^2}

This makes :math:`C_D` symmetric with respect to the direction of incidence
rather than purely pitch-plane.

**Lookup tables and breakpoints**

*Force coefficients* — 11-point tables, extrapolation clamped to ±10°:

.. list-table::
   :header-rows: 1
   :widths: 14 8 8 8 8 8 8 8 8 8 8 8

   * - α (β) [°]
     - −10
     - −8
     - −6
     - −4
     - −2
     - 0
     - +2
     - +4
     - +6
     - +8
     - +10
   * - :math:`C_L(\alpha)`
     - −1.60
     - −1.00
     - −0.73
     - −0.49
     - −0.24
     - 0
     - +0.24
     - +0.49
     - +0.73
     - +1.00
     - +1.60
   * - :math:`C_D(\alpha_T)`
     - 0.48
     - 0.38
     - 0.31
     - 0.25
     - 0.23
     - **0.21**
     - 0.23
     - 0.25
     - 0.31
     - 0.38
     - 0.48
   * - :math:`C_Y(\beta)`
     - +1.60
     - +1.00
     - +0.73
     - +0.49
     - +0.24
     - 0
     - −0.24
     - −0.49
     - −0.73
     - −1.00
     - −1.60

Observations: :math:`C_L(\alpha)` and :math:`C_Y(\beta)` are
**odd functions** (antisymmetric); :math:`C_D(\alpha_T)` is an **even
function** with a minimum value of 0.21 at zero incidence, rising to 0.48
at ±10°.

*Moment coefficients* — 3-point linear tables, range ±20°:

.. list-table::
   :header-rows: 1
   :widths: 30 20 20 20 10

   * - Coefficient
     - α (β) = −20°
     - 0°
     - +20°
     - Slope
   * - :math:`C_m(\alpha)`
     - +0.60
     - 0
     - −0.60
     - −0.03 / deg
   * - :math:`C_n(\beta)`
     - −0.60
     - 0
     - +0.60
     - +0.03 / deg

Both moment tables are linear and pass through zero at zero incidence.
:math:`C_m` is statically stable in pitch (negative slope → restoring moment
for positive :math:`\alpha`); :math:`C_n` is statically stable in yaw.
The rolling moment coefficient is identically zero (axisymmetric vehicle).

.. figure:: /_static/atmos17/aero_force_coefficients.png
   :alt: Aerodynamic force coefficients
   :align: center
   :width: 95%

   Lift (:math:`C_L`), drag (:math:`C_D`), and sideforce (:math:`C_Y`)
   coefficients from the DAVE-ML lookup tables.  Filled circles mark the
   11 breakpoint values; the solid lines are the piecewise-linear
   interpolant used by the simulator.  :math:`C_D` uses the *total* angle
   of attack :math:`\alpha_T = \sqrt{\alpha^2+\beta^2}` as its independent
   variable.

.. figure:: /_static/atmos17/aero_moment_coefficients.png
   :alt: Aerodynamic moment coefficients
   :align: center
   :width: 70%

   Pitching (:math:`C_m`) and yawing (:math:`C_n`) moment coefficients.
   The 3-breakpoint linear tables give a constant slope of ±0.03 /deg,
   reflecting a simple static stability model.  :math:`C_l = 0` (axisymmetric).

**Dynamic pressure**

The atmosphere-relative airspeed and dynamic pressure are computed at each
integrator stage evaluation:

.. math::

   \mathbf{v}_{\text{rel}}^B
     = \mathbf{v}_B - R_{BI}\,(\boldsymbol{\omega}_E \times \mathbf{r})

where :math:`\mathbf{r}` is the ECI position vector,
:math:`\boldsymbol{\omega}_E = [0,\,0,\,\omega_E]^\top` in ECI with
:math:`\omega_E = 7.292\,115 \times 10^{-5}\ \text{rad/s}`, and
:math:`R_{BI}` rotates ECI to body frame.  The atmosphere-relative speed is:

.. math::

   V_T = \lVert \mathbf{v}_{\text{rel}}^B \rVert

and the dynamic pressure:

.. math::

   \bar{q} = \tfrac{1}{2}\,\rho(h)\,V_T^2

where :math:`\rho(h)` is the density at the current geodetic altitude
(*Atmosphere Model* below).

**Aerodynamic angles**

From the atmosphere-relative velocity components
:math:`(u, v, w)` in the body frame:

.. math::

   \alpha = \arctan\!\left(\frac{w}{u}\right), \qquad
   \beta  = \arcsin\!\left(\frac{v}{V_T}\right)

Both angles are passed to the DAVE-ML model in **degrees**.  Table lookups
are clamped at ±10° for force coefficients and ±20° for moment coefficients
(no extrapolation).

**Wind-to-body force transform**

Force coefficients are defined in the **wind frame**
:math:`\mathbf{F}_w = [-C_D,\;C_Y,\;-C_L]^\top \bar{q}S`
(drag opposing motion, lift perpendicular to drag, sideforce positive
starboard).  The wind-to-body rotation matrix is:

.. math::

   R_{BW} = R_y(\alpha)\,R_z(\beta)

Expanding :math:`\mathbf{F}_B = R_{BW}\,\mathbf{F}_w` with
:math:`c_\alpha = \cos\alpha`, :math:`s_\alpha = \sin\alpha`,
:math:`c_\beta  = \cos\beta`,  :math:`s_\beta  = \sin\beta`:

.. math::

   F_x^B &= (-C_D\,c_\alpha c_\beta - C_Y\,c_\alpha s_\beta + C_L\,s_\alpha)\,\bar{q}S \\
   F_y^B &= (-C_D\,s_\beta         + C_Y\,c_\beta                           )\,\bar{q}S \\
   F_z^B &= (-C_D\,s_\alpha c_\beta - C_Y\,s_\alpha s_\beta - C_L\,c_\alpha )\,\bar{q}S

.. figure:: /_static/atmos17/wind_body_transform.png
   :alt: Wind-to-body force transform convention
   :align: center
   :width: 70%

   Sign convention for aerodynamic angle of attack :math:`\alpha` and the
   wind-to-body force transform.  Drag :math:`D` opposes the velocity vector;
   lift :math:`L` is perpendicular (upward in the body :math:`-z` direction for
   positive :math:`\alpha`).  The moment axis :math:`y_B` points into the page.

**Aerodynamic moments (about MRC)**

The DML moment outputs are already defined about the MRC so no transfer
correction is required here:

.. math::

   M_x^B &= 0                          \quad \text{(axisymmetric — no roll moment)} \\
   M_y^B &= C_m\,\bar{q}\,S\,\bar{c}   \quad \text{(pitching moment about MRC)} \\
   M_z^B &= C_n\,\bar{q}\,S\,b         \quad \text{(yawing moment about MRC)}

.. _atmos17_gravity_policy:

Gravity Policy — J₂ with CG–MRC Moment Transfer
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

The simulator integrates the Newton–Euler equations about the MRC, but
gravity acts at the CG.  When these two points do not coincide, gravity
produces an additional moment.

The gravitational acceleration in the ECI frame uses the J₂ zonal harmonic:

.. math::

   \mathbf{g}(\mathbf{r}) = -\frac{\mu}{r^3}\,\mathbf{r}
   + \frac{3\,\mu\,J_2\,R_e^2}{2\,r^5}
     \!\left[
       \left(5\frac{r_z^2}{r^2} - 1\right)\mathbf{r}
       - 2\,r_z\,\hat{\mathbf{z}}_I
     \right]

where :math:`\mu = 3.986\,004\,418 \times 10^{14}\ \text{m}^3/\text{s}^2`,
:math:`R_e = 6\,378\,137\ \text{m}`, and
:math:`J_2 = 1.082\,626\,68 \times 10^{-3}`.

The gravitational force in the body frame is:

.. math::

   \mathbf{F}_{\text{grav}}^B = R_{BI}\,m\,\mathbf{g}(\mathbf{r})

The CG lies at position
:math:`\mathbf{r}_{CG}^B = [x_{CG},\,0,\,0]^\top = [\text{DXCG},\,0,\,0]^\top`
forward of the MRC (DXCG ≥ 0 with the sign convention in the DML).
The additional moment that gravity produces about the MRC is:

.. math::

   \mathbf{M}_{\text{grav}}^{\text{MRC}}
     = \mathbf{r}_{CG}^B \times \mathbf{F}_{\text{grav}}^B

Expanding with :math:`r_y = r_z = 0` (axisymmetric CG, so CG lies on
the body :math:`x`-axis):

.. math::

   M_x &= 0 \\
   M_y &= -x_{CG}\,F_z^B \\
   M_z &= +x_{CG}\,F_y^B

The gravity policy, ``FlightDynamics::J2GravityPolicy``, returns the wrench
at the CG — force only.  ``RigidBody::VectorField`` moves it to the MRC and
adds exactly this moment, with :math:`\mathbf{r}_{CG}^B` taken from the
inertial parameters the simulator refreshes (DXCG) at the start of every
integration step.  The rocket once carried this transfer in a gravity policy
of its own; it now applies to every vehicle whose centre of mass is off the
body origin.

.. _atmos17_spatial_inertia:

Spatial Inertia Matrix
^^^^^^^^^^^^^^^^^^^^^^

The six-DoF integrator uses Featherstone's **spatial inertia** formulation.
The body origin is the MRC; the DML's ``XIXX``, ``XIYY``, ``XIZZ`` are AIAA
S-119 standard variables and therefore the inertia :math:`\mathbf{I}_C`
**about the centre of mass**, and ``DXCG`` is the centre of mass forward of
the MRC, :math:`\mathbf{c} = [x_{CG},\,0,\,0]^\top`.  The spatial inertia
about the MRC shifts the tensor there (parallel-axis theorem):

.. math::

   \mathbf{M} =
   \begin{bmatrix}
     \mathbf{I}_C + m\,[\mathbf{c}]_\times[\mathbf{c}]_\times^\top & m\,[\mathbf{c}]_\times \\
     m\,[\mathbf{c}]_\times^\top & m\,\mathbf{1}_{3}
   \end{bmatrix}
   \in \mathbb{R}^{6\times 6}

where :math:`[\mathbf{c}]_\times` is the skew-symmetric matrix of
:math:`\mathbf{c}`.  For this axisymmetric vehicle (:math:`c_y = c_z = 0`):

.. math::

   \mathbf{M} =
   \begin{bmatrix}
     I_{xx}  & 0        & 0        & 0        & 0                & 0       \\
     0        & I_{yy} + m\,x_{CG}^2  & 0        & 0        & 0                & -m\,x_{CG}\\
     0        & 0       & I_{zz} + m\,x_{CG}^2   & 0        & m\,x_{CG}        & 0       \\
     0        & 0       & 0        & m        & 0                & 0       \\
     0        & 0       & m\,x_{CG}& 0        & m                & 0       \\
     0        & -m\,x_{CG}& 0      & 0        & 0                & m
   \end{bmatrix}

The shift is not small for this vehicle: at lift-off :math:`m\,x_{CG}^2`
is of the order of :math:`10^7\ \text{kg·m}^2` against
:math:`I_{yy} \approx 3\times 10^7\ \text{kg·m}^2`.  It does not touch the
ballistic trajectory (a force through the centre of mass accelerates the
body without rotation whatever the rotational block is), but it sets the
pitch and yaw response to the aerodynamic moments.  Until v0.17.2 the tensor
was placed in the rotational block without the shift (pre-DOI audit finding
F02); ``RigidBody::VectorField::setInertialParameters`` now builds
:math:`\mathbf{M}` through ``Spatial::Inertia``.

The matrix is rebuilt (together with its inverse :math:`\mathbf{M}^{-1}`)
before each integration step from the current DML-interpolated values of
:math:`m`, :math:`I_{xx}`, :math:`I_{yy}`, and DXCG.

Initial Conditions
------------------

All initial conditions for Scenario 17 are defined in
:file:`src/Examples/TwoStageRocket/TwoStageRocket.cpp`.

**Launch site and attitude**

.. list-table::
   :header-rows: 1
   :widths: 35 30 35

   * - Parameter
     - Value
     - Notes
   * - Geodetic latitude
     - 0.0°
     - Equatorial launch site
   * - Geodetic longitude
     - 0.0°
     - Prime meridian
   * - Altitude (MSL)
     - 0.0 m
     - Sea-level launch pad
   * - Azimuth (heading)
     - 90.0°
     - Due East — maximises the benefit of Earth's rotation for orbit insertion
   * - Pitch (from horizontal)
     - 55.22°
     - Zenith angle = 34.78° from vertical
   * - Roll
     - 0.0°
     -

**Body rates and velocity (ECEF-relative)**

.. list-table::
   :header-rows: 1
   :widths: 35 20 45

   * - Parameter
     - Value
     - Notes
   * - NED velocity (N, E, D)
     - [0, 0, 0] m/s
     - Stationary on the launch pad
   * - Body rates (roll, pitch, yaw)
     - [0, 0, 0] rad/s
     - ECEF-relative; Earth rotation (~7.29 × 10⁻⁵ rad/s pitch-rate) is
       implicitly present in the ECI frame

**Liftoff mass and inertia**

The initial inertial parameters are read from the inertia DML with
``stg1fuelUsed = 0`` and ``stagedFlag = 0``:

.. list-table::
   :header-rows: 1
   :widths: 35 25 40

   * - Parameter
     - Value
     - Notes
   * - Total mass :math:`m_0`
     - 314 000 kg
     - Full Stage-1 + Stage-2 stack
   * - :math:`I_{xx}`
     - 353 250 kg·m²
     - Roll inertia at liftoff
   * - :math:`I_{yy} = I_{zz}`
     - 33 501 637 kg·m²
     - Pitch/yaw inertia at liftoff
   * - :math:`x_{CG}` (aft of nose)
     - 16.919 m
     - Nearly coincides with MRC at liftoff (DXCG ≈ 0)

**Earth Rotation Angle**

The initial Earth Rotation Angle (ERA) is computed as:

.. math::

   \theta_0 = \omega_E\,t_0, \qquad \omega_E = 7.292\,115 \times 10^{-5}\ \text{rad/s}

For the default start time :math:`t_0 = 0` this gives :math:`\theta_0 = 0`.

Per-Step Integration Loop
-------------------------

The ``TwoStageRocketSimulator`` employs a **zero-order-hold (ZOH)** scheme to
couple the variable-mass state with the fixed-structure Radau IIA RKMK
integrator.  The sequence for each time step of size :math:`h` is:

1. **Propulsion query** — evaluate ``twostage_prop.dml`` at the current
   staging/fuel state to obtain :math:`T` [N] and :math:`\dot{m}` [kg/s].
   Update ``AxialThrustPolicy::thrust_N`` and ``LinearBurnPolicy::mdot_kgs``
   in the VectorField.

2. **Inertia rebuild** — evaluate ``twostage_inertia.dml`` to obtain current
   :math:`m`, :math:`I_{xx}`, :math:`I_{yy}`, :math:`I_{zz}`, and DXCG.
   Rebuild the 6×6 spatial inertia matrix :math:`\mathbf{M}` and its inverse.
   The same DXCG sets the moment ``VectorField`` adds when it moves the
   gravity wrench from the CG to the MRC.

3. **Integration** — advance the 13-component ODE state
   :math:`(\mathbf{q},\,\mathbf{p},\,\boldsymbol{\nu}_B,\,m)` by one step
   :math:`h` using the 3-stage Radau IIA RKMK integrator.  The VectorField
   is evaluated multiple times per step (6 function evaluations for a
   3-stage implicit Runge-Kutta method) but the inertia and propulsion
   parameters are held **constant** throughout the step (ZOH).

4. **Fuel advance** — call ``RocketStageModel::advance(h, mdot)`` to
   integrate fuel consumption: :math:`m_{f,i}^{\text{used}} \mathrel{+}= \dot{m}\,h`.

5. **Staging check** — if Stage 1 fuel is exhausted, apply the discrete mass
   drop and rebuild the inertia matrix for the S2-only configuration:

   .. math::

      m_{\text{state}}^+ = m_{\text{state}}^- - \Delta m_{\text{S1 dry}}

Atmosphere Model
----------------

The rocket flies in ``Environment::GroundToSpaceAtmosphere`` (:ref:`adr-0022`):
the **US Standard Atmosphere 1976** up to 90 km, the **Marshall Engineering
Thermosphere** from 120 km, and a smooth mixture between.  The thermosphere has
average solar activity (F10.7 = 128.8, ap = 15.7) on 20 November 2007, as in NASA's
orbital check cases; Scenario 17 itself has no date.  Below 90 km, where the
air decides the flight, no date enters.

The NASA runs are no reference above 86 km.  Sims 04 and 05 have no air at all
there, with zero density, temperature and speed of sound.  Sim 06 keeps the temperature of
86 km and lets the density decay, as ``US1976Atmosphere`` does.

.. list-table:: What the air above 86 km changes, against ``US1976Atmosphere`` (Δt = 0.01 s)
   :header-rows: 1
   :widths: 20 20 20 20 20

   * - t [s]
     - Altitude [km]
     - Density, before → now [kg/m³]
     - Altitude [m]
     - Pitch [°]
   * - 100
     - 109
     - 9.7e-8 → 1.1e-7
     - 0.004
     - −0.004
   * - 131.8
     - 138
     - 4.7e-10 → 4.3e-9
     - 0.007
     - −0.016
   * - 200
     - 248
     - 1.0e-18 → 7.1e-11
     - −85
     - −0.048

The drag is far too small to matter.  The air turns the rocket a little during
the coast, and the second stage then burns in a direction that is 0.016° lower.

To fly in ``US1976Atmosphere`` alone, or in other solar activity, call ``setAtmosphere()`` on the
simulator before the first step:

.. code-block:: cpp

   simulator.setAtmosphere(nullptr);   // US 1976 alone

The layers of the lower model:

.. list-table::
   :header-rows: 1
   :widths: 35 30 35

   * - Layer (altitude range)
     - Temperature lapse rate
     - Notes
   * - Troposphere (0–11 km)
     - −6.5 K/km
     - Below the tropopause; most of ascent occurs here
   * - Tropopause (11–20 km)
     - Isothermal, 216.65 K
     - Roughly 11–20 km
   * - Stratosphere lower (20–32 km)
     - +1.0 K/km
     - Density drops below 0.1 kg/m³ here

At the launch pad (sea level, 288.15 K):

.. math::

   \rho_0 = 1.225\ \text{kg/m}^3, \qquad
   p_0    = 101\,325\ \text{Pa}

The altitude is the geodetic height above the WGS-84 ellipsoid.

Output Format
-------------

Each row of the output CSV corresponds to one
:cpp:struct:`Aetherion::Simulation::Snapshot2` (31 columns).  The schema is
compatible with the NASA Scenario 17 reference CSV
(:file:`data/TwoStageRocket_S119_source/Atmos_17_sim_06.csv`).

Key columns specific to Scenario 17 compared to earlier snapshots:

.. list-table::
   :header-rows: 1
   :widths: 35 20 45

   * - Column group
     - Columns
     - Description
   * - Propellant state
     - ``stg1fuelUsed_kg``, ``stg2fuelUsed_kg``
     - Cumulative fuel consumed per stage [kg]
   * - Staging flag
     - ``staged``
     - 0 before separation; 1 after Stage 1 jettison
   * - Vehicle mass
     - ``mass_kg``
     - Total mass from ODE state [kg]

Staging Sequence and S2 Ignition Timing
----------------------------------------

The NASA TM-2015-218675 reference notes that "this case required some external
logic to calculate fuel burn, initiate staging, and detect burnout."  In
particular, the reference simulation does **not** ignite Stage 2 immediately
after Stage 1 burnout.  Instead there is a coast phase of approximately 96 s
during which the rocket follows a ballistic arc, followed by a late S2 ignition
timed so that S2 burns exactly until near the end of the 200-second simulation:

.. math::

   t_{\text{S2 ign}} = t_{\text{end}} - \Delta t_{\text{coast}} - t_{\text{S2 burn}}

where :math:`t_{\text{S2 burn}} = C_2 / \dot{m}_2 \approx 61.2\ \text{s}` is
the Stage-2 burn duration and :math:`\Delta t_{\text{coast}} \approx 5\ \text{s}`
is a brief post-S2-burnout observation period at the end of the simulation.

For the tuned values (:math:`t_{\text{end}} = 200\ \text{s}`,
:math:`\Delta t_{\text{coast}} = 7\ \text{s}`):

.. math::

   t_{\text{S2 ign}} = 200 - 7 - 61.2 \approx 131.8\ \text{s}

This timing is computed automatically by ``TwoStageRocket.cpp`` at startup from
the propulsion DML output:

.. code-block:: text

   S2 ignition time: 131.807 s  (burn duration: 61.193 s, post-burn coast: 7.0 s)

The complete mission sequence is therefore:

.. list-table::
   :header-rows: 1
   :widths: 20 20 60

   * - Phase
     - Duration [s]
     - Notes
   * - S1 powered ascent
     - 0 – 37.4
     - 17 MN thrust; CG shifts forward 7.5 m; DXCG grows 0 → 7.5 m
   * - Coast (ballistic arc)
     - 37.4 – 131.8
     - S1 jettisoned; no thrust; altitude ~138 km at S2 ignition
   * - S2 powered ascent
     - 131.8 – 193.0
     - 5 MN thrust; S2 CG shifts 0.85 m forward
   * - Free flight (observation)
     - 193.0 – 200.0
     - Both stages exhausted; coasting on highly elliptical orbit

**Sensitivity note** — As the NASA TM warns, this scenario is highly sensitive
to integration step size.  The three bundled reference runs diverge by 7% in
final altitude (sim_04/05 at 251 km vs sim_06 at 234 km), purely from step-size
differences.  Aetherion at :math:`\Delta t = 0.001\ \text{s}` (the TM-recommended
value) reproduces the trajectory to 0.16% (0.163% peak) through the entire coast phase and
ends within 0.9% of NASA Sim 06 — placing it in the same fine-step cluster.

Building and Running
--------------------

CMake injects the three DML file paths at configure time.  The NASA TM
recommends :math:`\Delta t \leq 0.001\ \text{s}` for this scenario; the
``--writeInterval 100`` flag produces output at 0.1 s intervals matching the
reference CSV cadence:

.. code-block:: bash

   cmake --build --preset release --target TwoStageRocket

   ./TwoStageRocket \
       --outputFileName twostage_output.csv \
       --endTime        200.0               \
       --timeStep       0.001               \
       --writeInterval  100

The run takes some minutes, most of them for the derivatives of the implicit integrator.  The flight is not stiff, and
the explicit one gives the same answer to 1 mm at Δt = 0.01 s in 1/47 of the time.  The
simulator takes it as a template argument:

.. code-block:: cpp

   using Explicit = ODE::RKMK::Integrators::ExplicitDop853_RKMK_ProductSE3<
       RigidBody::KinematicsXiField, TwoStageRocketVF, 7>;
   TwoStageRocketSimulator<7, Explicit> simulator(/* the same arguments */);

The DML files are read from
:file:`data/TwoStageRocket_S119_source/` at configure time and their absolute
paths are embedded into the binary via ``-DTWOSTAGE_INERTIA_FILE``,
``-DTWOSTAGE_PROP_FILE``, and ``-DTWOSTAGE_AERO_FILE`` compile definitions.

Architecture
------------

The TwoStageRocket example departs from the ``ISimulator`` template used in
earlier scenarios because the discontinuous stage-separation mass drop requires
direct write access to the ODE state vector.  Instead, it owns the state
directly:

.. code-block:: text

   Simulation::Application                (base — defines run() loop)
       └── TwoStageRocketApplication
               prepareSimulation()         load DML engines → build ECI state
               writeInitialSnapshot()      write t=0 row
               stepAndRecord()             advance by Δt, write CSV row
               logFinalSummary()           print final altitude, speed, mass

   TwoStageRocketSimulator                (owns state directly — no ISimulator)
       ├── SixDoFStepper<TwoStageRocketVF>   Radau IIA RKMK integrator
       ├── RocketStageModel                  fuel tracker + DML engine wrapper
       │       ├── twostage_inertia.dml      mass properties interpolation
       │       └── twostage_prop.dml         thrust / mdot selection
       └── RocketAeroPolicy                  DAVE-ML aero (twostage_aero.dml)

Comparison Plots
----------------

The figures below compare Aetherion output against **NASA Sim 06**
(:file:`Atmos_17_sim_06.csv`).  Each panel shows both trajectories on the
primary axis and the absolute difference (Aetherion − Sim 06) on the
secondary axis.  Phase boundaries are marked with dotted verticals at
S1 burnout (t = 37.4 s) and S2 ignition (t = 131.8 s).

**Overview dashboard** — key quantities on a single figure:

.. figure:: /_static/atmos17/overview_dashboard.png
   :alt: Overview comparison dashboard
   :align: center
   :width: 100%

   Side-by-side comparison of Aetherion vs. NASA Sim 06 for all key output
   quantities over the 200-second two-stage ascent.

**Altitude** — :math:`h(t)` with phase markers (final 247.6 km; Sim 04 251.5 km, Sim 06 234.5 km):

.. figure:: /_static/atmos17/altitudeMsl_m.png
   :alt: Altitude MSL comparison
   :align: center
   :width: 90%

**Euler pitch angle** — gravity-turn nose-down rotation (final 18.9°; Sim 04 22.3°, Sim 06 12.2°):

.. figure:: /_static/atmos17/eulerAngle_rad_Pitch.png
   :alt: Euler pitch angle comparison
   :align: center
   :width: 90%

**True airspeed** — atmosphere-relative speed (final 8 363 m/s; Sim 04 8 336 m/s, Sim 06 8 381 m/s):

.. figure:: /_static/atmos17/trueAirspeed_m_s.png
   :alt: True airspeed comparison
   :align: center
   :width: 90%

**Mach number** and **dynamic pressure** — show S1 max-q and the high-altitude
near-vacuum regime after ~80 km.  Above 86 km the Mach numbers part: the thermosphere is
hot, about 900 K, and its sound is fast, while Sim 06 stays at 187 K.  Neither number has an effect
on the flight there:

.. figure:: /_static/atmos17/mach.png
   :alt: Mach number comparison
   :align: center
   :width: 90%

.. figure:: /_static/atmos17/dynamicPressure_Pa.png
   :alt: Dynamic pressure comparison
   :align: center
   :width: 90%

**Earth-relative velocity components** (NED East is the dominant component for
this equatorial, eastward launch):

.. figure:: /_static/atmos17/feVelocity_m_s_Y.png
   :alt: Earth-relative East velocity comparison
   :align: center
   :width: 90%

.. figure:: /_static/atmos17/feVelocity_m_s_Z.png
   :alt: Earth-relative Down velocity comparison
   :align: center
   :width: 90%

**Altitude rate** — upward velocity shows S1 and S2 powered ascent clearly:

.. figure:: /_static/atmos17/altitudeRateWrtMsl_m_s.png
   :alt: Altitude rate comparison
   :align: center
   :width: 90%

**Body pitch rate** (ECI-relative) — shows gravity-turn weathervaning and the
coast-phase decay:

.. figure:: /_static/atmos17/bodyAngularRateWrtEi_rad_s_Pitch.png
   :alt: Body pitch rate comparison
   :align: center
   :width: 90%

**Aerodynamic pitching moment** — large during S1 max-q, decays to near-zero
above ~70 km:

.. figure:: /_static/atmos17/aero_bodyMoment_Nm_M.png
   :alt: Aerodynamic pitching moment comparison
   :align: center
   :width: 90%

**Atmospheric state** (US Standard Atmosphere 1976 to 90 km, thermosphere from 120 km;
Sim 06 stays at the temperature of 86 km):

.. figure:: /_static/atmos17/ambientTemperature_K.png
   :alt: Ambient temperature comparison
   :align: center
   :width: 90%

.. figure:: /_static/atmos17/airDensity_kg_m3.png
   :alt: Air density comparison
   :align: center
   :width: 90%

.. figure:: /_static/atmos17/speedOfSound_m_s.png
   :alt: Speed of sound comparison
   :align: center
   :width: 90%

**Local gravitational acceleration** (J₂ model):

.. figure:: /_static/atmos17/localGravity_m_s2.png
   :alt: Local gravity comparison
   :align: center
   :width: 90%

**3-D trajectory** — East–Up projection from the equatorial launch site.
Trajectory segments are colour-coded by mission phase (S1 burn red,
ballistic coast blue, S2 burn purple, final coast green).  The dashed grey
line is NASA Sim 06 and the dash-dot amber line NASA Sim 04.  Mission events are annotated with vertical drop lines
to the ground plane:

.. figure:: /_static/atmos17/trajectory_3d.png
   :alt: 3D rocket trajectory — Aetherion vs. NASA Sim 06
   :align: center
   :width: 95%

   3-D trajectory of the two-stage rocket.  The ground plane (altitude = 0)
   is shown as a translucent blue surface.  Phase boundaries at S1 burnout
   (t = 37.4 s), S2 ignition (t = 131.8 s), and S2 burnout (t = 193 s) are
   marked with annotated drop-lines.  Aetherion ends at 248 km, between the two
   NASA implementations (Sim 04: 251 km, Sim 06: 234 km), at a speed within
   0.4 % of both (8 363 vs 8 336 and 8 381 m/s).

The NASA TM bundle contains three independent reference runs of Scenario 17,
all produced by the original check-case code but with different step sizes:

* ``Atmos_17_sim_04.csv`` — sampled at 0.01 s (no true-airspeed column)
* ``Atmos_17_sim_05.csv`` — sampled at 0.01 s
* ``Atmos_17_sim_06.csv`` — sampled at 0.1 s

The three runs agree closely through the first-stage burn and coast, but
diverge sharply after S2 ignition: at :math:`t = 200\ \text{s}` sims 04/05
end **17 km above** sim_06 with a **10.6°** pitch difference.  The reference
envelope for this scenario is therefore about 1.7 × 10⁴ m wide — an order of
magnitude wider than Aetherion's deviation from the closest run.

Aetherion at :math:`\Delta t = 0.001\ \text{s}` (Radau IIA RKMK) ends at
**248 km**, between the two implementations.  The NASA TM recommends an integration time step of :math:`\Delta t \leq
0.001\ \text{s}` for this scenario.

**The table below gives Sim 04 and Sim 06 side by side (Sim 05 is the same
implementation as Sim 04 at a finer step and agrees with it to 7 m); the
prose quotes errors against both.  Until v0.17.2 these numbers were quoted
against Sim 06 only, and the end state agreed with it to 0.9 % because an
inertia error (pre-DOI audit finding F02) cancelled the modelling
difference described under *Known Modelling Differences*.**

Validation Results
------------------

The table below compares Aetherion output against **NASA Sim 04** and
**NASA Sim 06** (:file:`data/Atmos_17_TwoStageRocketToOrbit/`).
Run with :math:`\Delta t = 0.001\ \text{s}`, ``--writeInterval 100``,
``--endTime 200``.

.. list-table::
   :header-rows: 1
   :widths: 13 10 10 10 8 8 8 10 10 10

   * - :math:`t` [s]
     - Alt\ :sub:`Aetherion` [m]
     - Alt\ :sub:`Sim 04` [m]
     - Alt\ :sub:`Sim 06` [m]
     - Pitch\ :sub:`Aeth.` [°]
     - Pitch\ :sub:`Sim 04` [°]
     - Pitch\ :sub:`Sim 06` [°]
     - TAS\ :sub:`Aetherion` [m/s]
     - TAS\ :sub:`Sim 04` [m/s]
     - TAS\ :sub:`Sim 06` [m/s]
   * - 0
     - 0.0
     - 0.0
     - 0.0
     - 55.22
     - 55.22
     - 55.22
     - 0.00
     - 0.10
     - 0.10
   * - 5
     - 448.5
     - 449.0
     - 449.5
     - 54.26
     - 54.25
     - 54.24
     - 242.75
     - 242.83
     - 242.75
   * - 10
     - 1 828.2
     - 1 828.6
     - 1 829.3
     - 43.42
     - 43.27
     - 43.24
     - 509.87
     - 509.95
     - 509.85
   * - 20
     - 7 254.0
     - 7 249.4
     - 7 248.4
     - 39.68
     - 39.59
     - 39.63
     - 1 132.77
     - 1 132.84
     - 1 132.62
   * - 30
     - 16 650.2
     - 16 634.2
     - 16 628.3
     - 37.03
     - 36.86
     - 36.82
     - 1 926.78
     - 1 926.78
     - 1 926.31
   * - 37.4 (S1 burnout)
     - 26 789.5
     - 26 759.5
     - 26 747.1
     - 36.23
     - 36.25
     - 36.13
     - 2 700.77
     - 2 700.76
     - 2 700.39
   * - 50 (coast)
     - 46 100.5
     - 46 051.9
     - 46 027.1
     - 34.29
     - 34.28
     - 33.97
     - 2 624.17
     - 2 625.88
     - 2 625.50
   * - 100 (coast)
     - 109 288.0
     - 109 185.3
     - 109 110.6
     - 29.12
     - 30.93
     - 29.17
     - 2 382.76
     - 2 384.98
     - 2 384.75
   * - 131.8 (S2 ignites)
     - 138 479.1
     - 138 345.0
     - 138 238.7
     - 25.41
     - 28.58
     - 24.72
     - 2 264.56
     - 2 267.03
     - 2 266.91
   * - 150 (S2 burn)
     - 155 227.1
     - 154 455.7
     - 153 859.6
     - 23.35
     - 27.21
     - 22.08
     - 3 254.64
     - 3 097.49
     - 3 105.22
   * - 175 (S2 burn)
     - 189 358.8
     - 189 142.4
     - 184 730.7
     - 20.83
     - 25.09
     - 17.91
     - 5 356.57
     - 5 072.55
     - 5 098.14
   * - 200 (end)
     - 247 606.7
     - 251 450.8
     - 234 477.0
     - 18.91
     - 22.26
     - 12.16
     - 8 363.40
     - 8 335.71
     - 8 380.79

Through the **S1 burn phase** (t = 0–37.4 s) the altitude difference is below
**1.3 m** for the first 6.5 s (the altitude itself is still under 770 m there,
so a relative error is not yet meaningful) and then within **0.11 %** of
Sim 04 and **0.16 %** of Sim 06 to burnout; the speed stays within
**0.1 m/s** of Sim 04 and **0.6 m/s** of Sim 06.  The pitch rate reverses
twice during the burn, under the aerodynamic moment, and Aetherion follows
Sim 06 through both reversals (e.g. +0.85 °/s against +1.10 °/s at t = 20 s,
−0.58 against −0.44 °/s at t = 25 s).  Through the **coast phase**
(t = 37.4–131.8 s) the altitude offset stays at 0.10–0.11 % (Sim 04) and
0.16–0.18 % (Sim 06), as it must for ballistic flight, and the pitch at
t = 100 s is **29.12°** against 29.17° (Sim 06) and 30.93° (Sim 04): the
two NASA implementations leave the burn with different pitch rates
(−0.097 and −0.163 °/s) and Aetherion's −0.139 °/s lies between them.  At
S2 ignition (t = 131.8 s) the altitude is within 0.10 % / 0.18 % and the
pitch is 25.4° against 28.6° / 24.7°.

Through the **S2 burn** the three diverge.  Both NASA implementations let the
pitch rate grow as the stage empties (to −0.20 and −0.39 °/s at t = 200 s),
while Aetherion's stays constant (see *Known Modelling Differences*), and the
NASA runs end 17 km and 10° apart from each other.  The final state at
t = 200 s:

* Altitude: **247.6 km** — −1.5 % against Sim 04 (251.5 km), +5.6 % against
  Sim 06 (234.5 km); between the two.
* TAS: **8 363 m/s** — +0.33 % against Sim 04 (8 336 m/s), −0.21 % against
  Sim 06 (8 381 m/s).
* Pitch: **18.91°** — −3.4° against Sim 04 (22.26°), +6.7° against Sim 06
  (12.16°); between the two.

Known Modelling Differences
---------------------------

.. list-table::
   :header-rows: 1
   :widths: 30 70

   * - Item
     - Explanation
   * - **Angular momentum of a burning stage**
     - The spatial inertia is rebuilt before every step (zero-order hold)
       and the body rate :math:`\boldsymbol{\omega}` is kept through the
       rebuild, so the pitch rate stays constant in vacuum.  The NASA
       reference runs do something else, and not the same thing as each
       other: through the S2 burn, over which :math:`I_{yy}` falls by a
       factor 4.4, the pitch rate of Sims 04/05 grows 2.1-fold (−0.10 to
       −0.20 °/s) and that of Sim 06 2.4-fold (−0.16 to −0.39 °/s).

       The complete variable-mass equation (Thomson) is
       :math:`\mathbf{I}\dot{\boldsymbol{\omega}} = \mathbf{M}_\text{ext}
       - \dot{\mathbf{I}}\boldsymbol{\omega} - \dot{m}\,\rho_e^2\,\boldsymbol{\omega}`:
       the inertia-relief term :math:`-\dot{\mathbf{I}}\boldsymbol{\omega}`
       raises the rate as the tensor shrinks, and the jet-damping term lowers
       it, with :math:`\rho_e` the nozzle's distance from the centre of mass.
       Keeping :math:`\boldsymbol{\omega}` is the case
       :math:`\rho_e = k`, the propellant's radius of gyration about the
       centre of mass -- the propellant leaves with the angular momentum it had
       where it sat; the DML gives :math:`k^2 = \Delta I/\Delta m =
       9.1\ \text{m}^2`, :math:`k \approx 3\ \text{m}`.  Relief alone
       (:math:`\rho_e = 0`, i.e. conserving
       :math:`\mathbf{I}_C\boldsymbol{\omega}`) would raise the rate
       4.4-fold; it was tried and ends at 3.4° of pitch, outside the reference
       spread.  A real second stage has its nozzle well beyond :math:`k`
       (here some 5--6 m behind the centre of mass), so jet damping outweighs
       relief and the pitch rate should *fall* through the burn, with a time
       constant :math:`I/(\dot m \rho_e^2)` of order 10 s.  The DML does not
       give the nozzle position, so that term is not modelled; the reference
       runs do not model it either, and their growth is a convention of how
       their codes handle :math:`\dot{\mathbf{I}}`, not an effect that can
       be derived from the vehicle data.  Keeping :math:`\boldsymbol{\omega}`
       is therefore retained as the closer of the two available limits to the
       physics.  This is the largest contributor to the end-state spread, both
       between Aetherion and the references and among the references
       themselves (see below).
