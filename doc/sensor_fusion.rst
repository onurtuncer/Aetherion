.. ------------------------------------------------------------------------------
.. Project: Aetherion
.. Copyright (c) 2025-2026, Onur Tuncer, PhD, Istanbul Technical University
..
.. SPDX-License-Identifier: MIT
.. License-Filename: LICENSE
.. ------------------------------------------------------------------------------

.. _sensor-fusion:

Sensor Fusion: Approach
=======================

.. contents::
   :local:
   :depth: 2

This chapter describes how Aetherion will estimate the state of a flight
vehicle from IMU, GNSS and barometer measurements: how the work is split
with the Hemerion flight software, the filter form, the navigation frame,
how the error state is built, and how the filter will be validated against
truth. It records decisions as they are taken. Where a decision is still
open, both options are given with their consequences.

.. note::

   **Status (v0.19.0).** Step 2 (block scheme, vehicle configuration, log
   contract) is implemented in ``Aetherion/Estimation/Blocks.h``,
   ``Configuration.h`` and ``LogContract.h``. Step 5 is complete:
   ``SE23.h`` (the group), ``LCIFrame.h`` (the navigation frame and
   gravity), ``EstimationState.h`` (state, retract and error in both
   conventions), ``ProcessModel.h`` (strapdown propagation, error dynamics,
   discrete transition) and ``MeasurementModels.h`` (GNSS position and
   velocity, barometer, with their innovation Jacobians in both
   conventions). Of step 6, ``EKF.h`` -- the reference invariant EKF,
   ``InvariantEKF<S, C>``, Joseph form, NEES/NIS -- and the replay harness
   (``Replay/``, ``EkfReplay``) are in and validated on an analytic truth
   and on synthetic logs in Hemerion's formats, and the first real Hemerion
   log sets (check case 11, calm and in turbulence) replay consistently once
   Hemerion's GPS epoch stamp is corrected. The working plan is ``TODO-sensor-fusion.md`` at the
   repository root.


Scope and ownership
-------------------

Sensor fusion is split between two repositories.

.. list-table::
   :header-rows: 1
   :widths: 20 40 40

   * -
     - Aetherion (MIT)
     - Hemerion (GPL-3.0)
   * - Owns
     - Truth (plant FMUs, environment), estimator mathematics: state blocks,
       process and measurement models, a double-precision reference filter,
       the code generator, consistency analysis.
     - Everything a sensor touches: sensor FMUs (GPS, IMU, BMP390,
       MMC5983MA, radar altimeter), drivers, arrival time-stamping, the
       flight computer, co-simulation hosts.
   * - Produces
     - Generated plain C for :math:`f`, :math:`h` and their Jacobians, a
       configuration header, golden test vectors.
     - Co-simulation logs: decoded sensor samples and plant truth.

**Dependency direction.** Aetherion never depends on Hemerion. It replays
the logs that Hemerion's co-simulation hosts write. Generated code flows
from Aetherion to Hemerion; sensor code never flows back. This keeps the
licences compatible and means the estimator can be developed and validated
without the flight software in the build.

**Steps.** The work is ordered in numbered steps shared by both
repositories' TODO files:

.. list-table::
   :header-rows: 1
   :widths: 10 20 70

   * - Step
     - Repository
     - Content
   * - 2
     - Aetherion
     - Block scheme, vehicle configuration, configuration hash, log contract.
   * - 3, 4
     - Hemerion
     - Sensor FMUs publish realised bias values; filter rates.
   * - 5
     - Aetherion
     - Process and measurement models, scalar-templated and AD-friendly.
   * - 6
     - Aetherion
     - Reference EKF (double precision), replay harness, time base,
       delayed GNSS measurements, NEES/NIS.
   * - 7, 7b
     - Aetherion
     - Tuning and observability on the check cases; float32 and covariance
       form.
   * - 8
     - Aetherion
     - Code generation (CppADCodeGen) and golden vectors.
   * - 9
     - Hemerion
     - Replay equivalence of the embedded filter against the golden vectors.


.. _sensor-fusion-filter-form:

Filter form
-----------

The estimator is an invariant extended Kalman filter (IEKF)
:cite:`barrau2017iekf,barrau2018invariant` on the group of extended poses,
with Euclidean bias states appended.

State space
^^^^^^^^^^^

The navigation core is one element of :math:`\SE_2(3)`, the group of
*extended poses* (rotation plus two vectors) :cite:`barfoot2017stateEstimation`:

.. math::

   X =
   \begin{bmatrix}
     R & v & p \\
     0_{1\times 3} & 1 & 0 \\
     0_{1\times 3} & 0 & 1
   \end{bmatrix},
   \qquad R \in \SO(3),\quad v, p \in \R^3,

with :math:`R \equiv {}^{L}\!R_{B}` the attitude (body :math:`B` to
navigation frame :math:`L`, see :ref:`sensor-fusion-frame`), and
:math:`v, p` the inertial velocity and position resolved in :math:`L`.
Composition is matrix multiplication,

.. math::

   X_1 X_2 = (R_1 R_2,\; R_1 v_2 + v_1,\; R_1 p_2 + p_1).

The group has dimension 9. A tangent vector is
:math:`\xi = (\phi, \nu, \rho) \in \R^9`, with hat map

.. math::

   \xi^\wedge =
   \begin{bmatrix}
     [\phi]_\times & \nu & \rho \\
     0_{2\times 3} & 0 & 0
   \end{bmatrix}.

The exponential map has a closed form built from the :math:`\SO(3)`
exponential and left Jacobian :math:`J_l(\phi)`,

.. math::

   \Exp(\xi) = \big(\Exp(\phi),\; J_l(\phi)\,\nu,\; J_l(\phi)\,\rho\big),

so it reuses ``Math/Lie/SO3.h`` (see :ref:`group-exp-log` for the
:math:`\SE(3)` case). The inverse and, away from the :math:`\SO(3)` cut
locus, the logarithm are

.. math::

   X^{-1} = \big(R^{\mathsf T},\; -R^{\mathsf T} v,\; -R^{\mathsf T} p\big),
   \qquad
   \Log(X) = \big(\phi,\; J_l(\phi)^{-1} v,\; J_l(\phi)^{-1} p\big),
   \quad \phi = \Log(R).

The tangent coordinates :math:`\nu, \rho` are not the physical differences
:math:`v - \hat v`, :math:`p - \hat p`; how they relate depends on the error
convention (below). The column order :math:`(R, v, p)` follows
``SE23.h``; some of the literature swaps :math:`v` and :math:`p`, which
permutes every block matrix below.

The full state is :math:`\SE_2(3) \times \R^7`: the navigation core plus a
gyro bias :math:`b_g \in \R^3`, an accelerometer bias :math:`b_a \in \R^3`
and a barometer bias :math:`b_p \in \R`.

Kinematics and the group-affine property
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

With :math:`\tilde\omega, \tilde a` the gyro and accelerometer readings,
the strapdown kinematics in the inertial frame :math:`L` are

.. math::

   \dot R = R\,[\tilde\omega - b_g]_\times, \qquad
   \dot v = R\,(\tilde a - b_a) + g_L(p), \qquad
   \dot p = v,
   \qquad \dot b_g = w_g,\quad \dot b_a = w_a,\quad \dot b_p = w_p,

(white noise on the readings omitted). A system :math:`\dot X = f_u(X)` is
*group-affine* :cite:`barrau2017iekf` if, for all :math:`X_1, X_2`,

.. math::

   f_u(X_1 X_2) = f_u(X_1)\,X_2 + X_1\,f_u(X_2) - X_1\,f_u(I)\,X_2 .

For constant gravity the navigation kinematics above are group-affine. The
consequence is that the left- and right-invariant errors defined below obey
dynamics that do **not** depend on the state estimate. The
linearisation is then exact for the navigation error, a poor initial
attitude does not corrupt the propagation Jacobian, and in the
deterministic setting the filter is a locally stable observer
:cite:`barrau2017iekf`.

Two things break the property in this filter, both mildly:

* **Gravity varies with position.** :math:`g_L(p)` is evaluated with the
  WGS-84 model (:ref:`sensor-fusion-frame`). Its gradient
  :math:`G = \partial g_L / \partial p` is of order
  :math:`\mu / r^3 \approx 1.5\times 10^{-6}\,\mathrm{s^{-2}}` (the square
  of the Schuler frequency). It adds an estimate-dependent term that is
  negligible over flights of minutes: a 100 m position error gives about
  :math:`10^{-4}\,\mathrm{m/s^2}`.
* **Biases.** Bias states do not fit the group structure. They are kept as
  Euclidean states (the "imperfect IEKF" of :cite:`hartley2020contact`),
  and their coupling into the navigation error is where the two error
  conventions differ (below).

Error convention
^^^^^^^^^^^^^^^^

.. note::

   The default is **left-invariant with a covariance reset** since 2026-12-28
   (:ref:`adr-0009`), before that right-invariant without reset. Both stay
   available. The rest of this section is how the question was approached.

.. important::

   **The choice never blocked the implementation.** Step 5 is written
   with the convention as a *template parameter* of the process and
   measurement models, so both filters exist from the first commit and the
   decision is taken on evidence (:ref:`sensor-fusion-convention-evidence`),
   not in advance. The configuration descriptor of step 2 names the
   convention, so each choice has its own configuration hash; the
   implementation carried ``right-invariant`` as a provisional value until
   the decision. Only the configuration that is generated for the flight computer
   (step 8) has to commit to one.

The two candidate errors on the navigation core, with :math:`\hat X` the
estimate and :math:`\zeta = b - \hat b` the bias error, are

.. math::

   \text{right-invariant:}\quad \eta_R = X \hat X^{-1} = \Exp(\xi),
   \qquad X \approx (I + \xi^\wedge)\,\hat X,

.. math::

   \text{left-invariant:}\quad \eta_L = \hat X^{-1} X = \Exp(\xi),
   \qquad X \approx \hat X\,(I + \xi^\wedge).

To first order, the right-invariant components are world-frame quantities,
:math:`v - \hat v = \nu + [\phi]_\times \hat v` (and likewise for
:math:`p`). The left-invariant ones are body-frame quantities,
:math:`v - \hat v = \hat R\,\nu`.

**Propagation.** With :math:`\hat\omega = \tilde\omega - \hat b_g` and
:math:`\hat a = \tilde a - \hat b_a`, and constant gravity (the full form,
with the gravity gradient, every bias block and the noise input, is under
:ref:`sensor-fusion-filter-equations`):

.. math::

   \text{RI:}\quad
   \dot\xi =
   \underbrace{\begin{bmatrix}
     0 & 0 & 0 \\ [g]_\times & 0 & 0 \\ 0 & I & 0
   \end{bmatrix}}_{A_R}\xi
   \;-\; \Ad_{\hat X}
   \begin{bmatrix} \zeta_g \\ \zeta_a \\ 0 \end{bmatrix},
   \qquad
   \Ad_{\hat X} =
   \begin{bmatrix}
     \hat R & 0 & 0 \\
     [\hat v]_\times \hat R & \hat R & 0 \\
     [\hat p]_\times \hat R & 0 & \hat R
   \end{bmatrix},

.. math::

   \text{LI:}\quad
   \dot\xi =
   \underbrace{\begin{bmatrix}
     -[\hat\omega]_\times & 0 & 0 \\
     -[\hat a]_\times & -[\hat\omega]_\times & 0 \\
     0 & I & -[\hat\omega]_\times
   \end{bmatrix}}_{A_L(\hat\omega,\,\hat a)}\xi
   \;-\;
   \begin{bmatrix} \zeta_g \\ \zeta_a \\ 0 \end{bmatrix}.

In the RI form the navigation block is constant, but the bias coupling and
the process noise (:math:`\Ad_{\hat X}\, Q\, \Ad_{\hat X}^{\mathsf T}`)
depend on the estimate. In the LI form the navigation block depends on the
IMU readings, but not on the estimate, and the bias coupling is constant.

**Measurements.** A GNSS position fix is :math:`Y = p + V`; in the group's
terms, :math:`Y = X b` with :math:`b = (0, 0, 1)`, which
:cite:`barrau2017iekf` calls a *left-invariant observation*. GNSS velocity
is the same with :math:`b = (0, 1, 0)`. A magnetometer reading
:math:`Y = R^{\mathsf T} m` is a *right-invariant observation*,
:math:`Y = X^{-1} b`. The innovation Jacobians on the navigation core are:

.. list-table::
   :header-rows: 1
   :widths: 25 35 40

   * - Measurement
     - RI: :math:`H` on :math:`(\phi, \nu, \rho)`
     - LI: :math:`H` on :math:`(\phi, \nu, \rho)`
   * - GNSS position
     - :math:`[\,-[\hat p]_\times,\; 0,\; I\,]`
     - :math:`[\,0,\; 0,\; I\,]`, innovation
       :math:`\hat R^{\mathsf T}(Y - \hat p)`
   * - GNSS velocity
     - :math:`[\,-[\hat v]_\times,\; I,\; 0\,]`
     - :math:`[\,0,\; I,\; 0\,]`, innovation
       :math:`\hat R^{\mathsf T}(Y - \hat v)`
   * - Barometer :math:`h(p) + b_p`
     - :math:`\nabla h^{\mathsf T}[\,-[\hat p]_\times,\; 0,\; I\,]`
     - :math:`\nabla h^{\mathsf T}[\,0,\; 0,\; \hat R\,]`
   * - Magnetometer :math:`R^{\mathsf T} m + b_m`
     - :math:`[\,[m]_\times,\; 0,\; 0\,]`, innovation
       :math:`\hat R Y - m`
     - :math:`[\,[\hat R^{\mathsf T} m]_\times,\; 0,\; 0\,]`

For the magnetometer the code keeps the innovation in body axes in both
conventions, :math:`Y - \hat R^{\mathsf T} m - \hat b_m`, so that the bias enters as
:math:`I` and the noise stays diagonal. The right-invariant Jacobian is then
:math:`\hat R^{\mathsf T}[m]_\times`, the constant one of the table rotated.

Each pairing (world-frame measurement with LI, body-frame measurement with
RI) gives a constant Jacobian; the other pairing gives one that depends on
the estimate. The barometer is a nonlinear function of position and depends
on the estimate either way.

**Trade-off for this filter.**

.. list-table::
   :header-rows: 1
   :widths: 34 33 33

   * -
     - Right-invariant
     - Left-invariant
   * - Navigation error dynamics
     - Constant (gravity only)
     - IMU-dependent, estimate-independent
   * - Bias coupling
     - :math:`-\Ad_{\hat X}`, estimate-dependent
     - :math:`-I`, constant
   * - GNSS position / velocity :math:`H`
     - Estimate-dependent
     - Constant
   * - Magnetometer :math:`H`
     - Constant
     - Estimate-dependent
   * - Size of the coupling terms in LCI
     - :math:`[\hat p]_\times` with :math:`\lVert\hat p\rVert` up to
       :math:`\sim 10^5` m: 1 mrad of :math:`\phi` maps to
       :math:`\sim 100` m in :math:`\rho`
     - Bounded by :math:`\lVert\hat R\rVert = 1`

The first configuration is updated by world-frame measurements only (GNSS
position, GNSS velocity, barometric altitude) and carries biases, which
points to LI on structural grounds. The RI form keeps the navigation block
constant and anticipates the magnetometer. The structural arguments do not
settle the question, so it is settled on evidence (below).

First-order equivalence
^^^^^^^^^^^^^^^^^^^^^^^

The two errors are related exactly by the adjoint of the estimate,
:math:`\eta_R = \hat X \eta_L \hat X^{-1}`, so
:math:`\xi_R = \Ad_{\hat X}\,\xi_L` and
:math:`P_R = \Ad_{\hat X} P_L \Ad_{\hat X}^{\mathsf T}`. Pushing this map
through every step of the filter: the propagation matrices, the bias
couplings and the process noise map onto each other exactly, and so do the
measurement Jacobians (:math:`H_R \Ad_{\hat X} = H_L`, up to the rotation of
the innovation by :math:`\hat R^{\mathsf T}`), the gains and the corrected
state (because :math:`\hat X \Exp(\xi) \hat X^{-1} = \Exp(\Ad_{\hat X}\xi)`).
The one place they differ is **after an update**: the estimate jumps from
:math:`\hat X^-` to :math:`\hat X^+`, each filter keeps its covariance
unchanged, and the two are then no longer related by
:math:`\Ad_{\hat X^+}` but differ by about
:math:`\Ad_{\Exp(\delta)} \approx I + \ad_\delta`. The difference is
second order in the correction :math:`\delta`: negligible for small
corrections, decisive for large ones.

So the conventions differ in two respects only: behaviour under **large
corrections** (initial heading error, onset of heading observability,
reacquisition after an outage) and **numerics** (the coordinates the
covariance is stored in).

.. _sensor-fusion-convention-evidence:

Evidence: Monte Carlo prototype
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

``scripts/iekf_convention_mc.py`` is a NumPy prototype of the first
configuration with the convention as a switch. Both conventions see the same
truth, the same sensor samples and the same initial error (paired runs), so
every difference is the convention's.

* **Model.** LCI frame, point-mass gravity with its gradient, MEMS-class IMU
  (gyro 5·10⁻⁵ rad/s/√Hz, accelerometer 7·10⁻⁴ m/s²/√Hz, random-walk
  biases), GNSS position (1.5 m horizontal, 3 m vertical) and velocity
  (0.1 m/s) at 5 Hz, barometric height with random-walk bias at 10 Hz, IMU at
  50 Hz. Truth is an F-16-like flight at 250 m/s: 30 s straight, then S-turns
  up to about 35° of bank, with light turbulence; or straight throughout.
  Initial covariance is given in physical coordinates and mapped to each
  convention, so both start equivalent. Joseph-form update, no covariance
  reset after updates (standard IEKF practice).
* **Not modelled.** Geodetic and ECEF mapping, latency, lever arm. These are
  the same for both conventions.
* **Verification.** Every entry of :math:`F` and :math:`H` in both
  conventions was checked against central finite differences of the full
  nonlinear propagation and measurement functions. This check found that RI
  needs :math:`F` averaged over the step: its bias coupling
  :math:`-\Ad_{\hat X}` contains :math:`[\hat p]_\times \hat R`, which changes
  within one IMU step at a rate of about :math:`\lVert\hat p\rVert
  \lVert\omega\rVert`, so a start-of-step :math:`F` is only first-order
  accurate (an error of about :math:`\tfrac12\, dt\, \lVert\hat p\rVert
  \lVert\omega\rVert` in that entry). LI is second-order either way, because
  the corresponding variation sits inside :math:`A_L`. With a trapezoidal
  :math:`F` both match the finite differences to :math:`O(dt^2)`. This is an
  implementation requirement for step 5.

Results, 30 paired runs per scenario, 300 s each (``--runs 30 --seed 1``).
ANEES is averaged over the last two thirds of the run (1 is consistent);
"converged" is the median time after which the yaw error stays below 1°;
"failed" counts runs whose covariance lost positive definiteness.

.. list-table::
   :header-rows: 1
   :widths: 24 8 12 12 14 14 8

   * - Scenario
     - Conv.
     - ANEES
     - Final yaw RMS [°]
     - Final pos. RMS [m]
     - Converged [s]
     - Failed
   * - Nominal (yaw σ 2°)
     - LI / RI
     - 1.06 / 1.00
     - 0.052 / 0.052
     - 0.31 / 0.31
     - 30 / 30
     - 0 / 0
   * - Heading error 45°
     - LI / RI
     - 20.1 / 1.26
     - 0.058 / 0.051
     - 0.32 / 0.31
     - 77 / 37
     - 0 / 0
   * - Heading error 120°
     - LI / RI
     - 2.8·10⁴ / 13.3
     - 0.53 / 0.054
     - 2.7 / 0.32
     - 80 (2 never) / 48
     - 0 / 0
   * - GNSS outage 100–160 s
     - LI / RI
     - 1.07 / 0.97
     - 0.049 / 0.049
     - 0.34 / 0.34
     - 30 / 30
     - 0 / 0
   * - 158 km out, straight, yaw σ 10°, float64
     - LI / RI
     - 7.3 / 14.9
     - 45 / 57
     - 0.31 / 0.31
     - never / never
     - 0 / 0
   * - Same, float32 covariance
     - LI / RI
     - 7.3 / 1.8·10¹⁴
     - 45 / 80
     - 0.31 / 5.4·10⁴
     - never / never
     - 0 / 30
   * - Nominal, float32 covariance
     - LI / RI
     - 1.06 / 7.5·10⁸
     - 0.052 / 48
     - 0.31 / 300
     - 30 / never
     - 0 / 30

During the outage the maximum position error was 59 m (LI) and 51 m (RI);
ANEES in the 20 s after reacquisition was 1.06 and 0.96.

.. figure:: _static/iekf_convention_mc.png
   :alt: Yaw RMS and ANEES against time for LI and RI in seven scenarios
   :align: center
   :width: 95%

   Yaw RMS (left) and ANEES (right) against time, LI blue, RI red; grey band
   is the GNSS outage.

**Findings.**

1. **Equivalent in normal operation**, as the first-order argument predicts:
   same final accuracy, same behaviour through a 60 s GNSS outage and at
   reacquisition.
2. **RI handles large corrections better.** With 45° and 120° of initial
   heading error RI converges about twice as fast and stays close to
   consistent. LI becomes badly overconfident when heading first becomes
   observable, and with 120° two LI runs never converge. The effect is
   visible even in the nominal case: at the first turn (t = 30 s), when
   heading becomes observable, LI's ANEES spikes to about 30 and takes some
   70 s to recover, while RI stays at 1.
3. **LI is robust in float32; RI is not.** With a plain Joseph-form
   covariance in float32, RI loses positive definiteness in every run: at
   the first update when 158 km from the origin, and within 3–10 s (at
   :math:`\lVert\hat p\rVert` of 1–2.5 km) in the nominal case, after which
   the estimate diverges. LI in float32 reproduces its float64 results to
   every printed digit. This confirms the conditioning argument above: RI
   stores world-frame coordinates coupled through :math:`[\hat p]_\times`
   and :math:`[\hat v]_\times`.
4. **Long unobservable yaw: both overconfident.** In 300 s of straight
   flight, yaw and the vertical gyro bias are unobservable and the yaw error
   grows to about 50°. Both filters become overconfident, RI more so (ANEES
   14.9 against 7.3).

**Follow-up: square-root covariance and a rocket ascent (2026-12-03).**
``scripts/iekf_sqrt_f32.py`` adds a float32 square-root covariance (QR
time update, Kailath pre-array measurement update; equivalent in conditioning
to UD) to the same paired runs, 20 seeds per scenario. Second-half RMS and
ANEES, float32; LI with Joseph and with square-root covariance agree to the
digit shown.

.. list-table::
   :header-rows: 1

   * - Scenario
     - LI yaw° / tilt° / ANEES
     - RI + Joseph
     - RI + square-root
   * - Nominal
     - 0.05 / 0.069 / 16.3
     - fails 20/20
     - 0.05 / 0.068 / 15.5
   * - GNSS outage
     - 0.10 / 0.083 / 18.9
     - fails 20/20
     - 0.09 / 0.079 / 16.0
   * - 45° heading error
     - 0.07 / 0.212 / 283
     - fails 20/20
     - 0.05 / 0.071 / 18.4
   * - 120° heading error
     - 0.21 / 1.22 / 28 500
     - fails 20/20
     - 0.06 / 0.141 / 150
   * - 150 km out, straight, weak yaw
     - 32 / 0.86 / 94
     - fails 20/20
     - 41 / 1.40 / 6 363
   * - Rocket ascent (Scenario 17, 0 to 200 s)
     - 0.42 / 0.911 / 319
     - fails 20/20
     - 0.28 / 0.323 / 15.3

(ANEES here is the mean NEES; about 16 is consistent for the 16-state
filter.) The rocket case takes the Aetherion Scenario 17 velocity profile as
truth, with body x along the specific force, pad-surveyed initial attitude
(1° yaw, 0.2° tilt), GNSS only and the same MEMS-class sensors.

* RI fails with the Joseph form in every scenario; with the square-root
  form it is as good as LI in normal operation and clearly better under
  large heading error (finding 2).
* On the rocket ascent LI is about twenty times overconfident and RI is
  consistent. Thrust and gravity-turn acceleration keep yaw observable, so
  the weak-yaw failure of RI seen in 150 km straight flight does not appear.
* RI is still worse in long, non-accelerating flight far from the origin
  (the 150 km row), so LI remains the better choice for coast phases.

.. warning::

   **Correction (2026-12-27).** The LI figures for the ascent and for the 45°
   and 120° heading errors, here and in the first study, are not a property of
   the convention. The prototype's truth jumps in attitude within single 20 ms
   steps (0.81 rad at the first turn, up to 2.3 rad at staging), where the
   second-order :math:`\Phi` of the left-invariant filter is invalid; the
   right-invariant :math:`F` does not contain :math:`\omega` and does not
   notice. With an exact :math:`\Phi` the ascent gives 15.4 (LI) against 15.3
   (RI) and the 45° case 15.5 against 18.4. The findings and the decision below
   are kept as the record of what was concluded at the time. See
   :ref:`sensor-fusion-covariance-reset-evidence`.

**Decision (2026-12-03).** The convention stays a template parameter. The
default for the rocket is right-invariant with a square-root covariance; the
covariance form is part of the configuration descriptor. Caveats: NumPy
prototype, idealised thrust-aligned attitude, no Earth rotation, MEMS-grade
sensors, and a flight computer with a double-precision FPU could use a
Joseph-form float64 covariance instead.

**Caveats (first study).** One trajectory family and one sensor grade; no covariance
reset after updates; float32 tested only with the Joseph form. A covariance
reset (re-anchoring :math:`P` with :math:`\Ad_{\Exp(\delta)}` or the
corresponding Jacobian after each update) acts exactly on the second-order
term where the conventions differ, and may narrow finding 2. A UD or
square-root covariance may rescue RI in float32 (finding 3). Both are the
next experiments.

**Implications.** The evidence does not pick a single winner. It frames the
decision as **robustness to large heading errors (RI) against
single-precision robustness (LI)**:

* Without a magnetometer, initial heading is the hard part of the first
  configuration outside simulation, which favours RI.
* If the flight computer runs the filter in float32, RI needs a
  square-root or UD covariance at least, and that is unproven; LI works with
  the Joseph form.
* Remaining experiments, in order: covariance reset in both conventions
  (done 2026-12-27, next section); RI
  with UD / square-root covariance in float32 (done 2026-12-03); a sweep of initial heading
  error (5°, 10°, 20°) to find where LI stops being consistent, since a
  heading initialiser only needs to beat that bound; a second trajectory
  family (the rocket ascent).

Step 5 keeps both conventions behind the template parameter until these are
done.

.. _sensor-fusion-covariance-reset-evidence:

Evidence: covariance reset (2026-12-27)
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

``scripts/iekf_reset_mc.py`` repeats the paired runs of the follow-up study
(float32 square-root factor, 20 seeds) with two switches: the covariance
reset, and an exact :math:`\Phi = \exp(\bar F h)` in place of the
second-order one. The full table is in :ref:`adr-0009`. In short:

* With an exact :math:`\Phi` and the reset, the two conventions give the same
  NEES to within 0.1 in every scenario but the last.
* With an exact :math:`\Phi` alone they already agree on the ascent. The
  factor of twenty reported on 2026-12-03 came from the truncated
  :math:`\Phi`, not from the convention and not from the missing reset.
* The C++ left-invariant filter now has a closed-form :math:`\Phi`
  (:ref:`sensor-fusion-discretisation`), which reproduces the exact-:math:`\Phi`
  results.
* The reset is what large corrections need. With 120° of heading error and no
  reset, the mean NEES is 9 470 (LI) and 150 (RI); with it, 19.9 and 19.8.
* The last scenario (150 km out, straight, yaw unobservable) is inconsistent
  in both conventions, and the reset does not help. RI is much worse than LI
  there, because of numerics and discretisation at a long lever arm.

**The ascent in the C++ filter (2026-12-27).** ``RocketAscentEkf`` runs the
reference filter on the NASA Scenario 17 rocket itself, not on an attitude
reconstructed from its velocity. In double both conventions are consistent,
and with the reset they agree within 0.2 % in every run. A float32 covariance
leaves LI unchanged and makes RI report about a quarter of its true attitude
uncertainty at burnout. A float32 *state* fails in both conventions. Set-up,
table and figure: :doc:`examples/rocket_ascent_ekf`.

.. _sensor-fusion-step5:

Implementation (step 5)
^^^^^^^^^^^^^^^^^^^^^^^

``Aetherion/Estimation/ProcessModel.h`` implements the model above with the
convention as a template parameter of ``errorJacobians<C>()`` and
``step<C>()``, and ``EstimationState.h`` the matching ``retract<C>()`` /
``error<C>()`` pair (:math:`X \leftarrow \Exp(\delta)\hat X` or
:math:`\hat X \Exp(\delta)`; :math:`\xi = \Log(X\hat X^{-1})` or
:math:`\Log(\hat X^{-1}X)`). Gravity is evaluated at the estimated position
in the LCI frame (``LCIFrame.h``, WGS-84 central + J2); its gradient enters
the error dynamics with the central term only. For RI the discrete
transition is :math:`\Phi = I + \bar F\,dt + \tfrac12(\bar F\,dt)^2` with
:math:`\bar F` the average of :math:`F` at the start and the end of the step, as
the prototype required. For LI it is the closed-form derivative of the
nonlinear step (since 2026-12-27; :ref:`sensor-fusion-discretisation`). The
LI figures in the next paragraph are those of the second-order series it
replaced.

The C++ repeats the prototype's finite-difference check in
``tests/Estimation/test_ProcessModel.cpp``, as a convergence test rather
than a tolerance: the analytic :math:`\Phi` and the linearisation of the
nonlinear step are both second-order one-step maps, so their difference
must fall by :math:`2^3` when :math:`dt` is halved. It does (7.9 RI, 7.4
LI), and with a start-of-step :math:`F` the RI ratio is 4.00 -- the
first-order error described above. The same test caught a first-order
inconsistency in the nonlinear step itself: rotating the specific force by
the start-of-step attitude gives a map whose linearisation has no
:math:`\partial v/\partial b_g` term, while :math:`\Phi` carries
:math:`\tfrac12 dt^2 [a]_\times` there. The propagation therefore rotates
the velocity increment by the mid-step attitude :math:`\hat R\,\Exp(\omega\,dt/2)`.
Finally, the same map is differentiated by CppAD through Eigen and the
``CondExp`` branches of :math:`\Exp` and :math:`\Log` and agrees with the
finite differences to :math:`10^{-9}` (RI) and :math:`10^{-7}` (LI): the
path the code generator takes is exercised now, not in step 8.

Propagation accuracy (open)
^^^^^^^^^^^^^^^^^^^^^^^^^^^

The step above is a second-order scheme. It is not the exact solution for
constant inputs, and it does not use the RKMK integrators of
:ref:`rkmk-product-manifolds`. Two alternatives are on record for a later
comparison; neither is implemented in the estimator.

**Exact constant-input step.** With :math:`\omega, a` (bias-corrected) and
gravity :math:`g` held constant over a step of length :math:`h`, and
:math:`\phi = \omega h`, the kinematics integrate in closed form
(the same structure underlies IMU preintegration on :math:`\SE_2(3)`
:cite:`barrau2020preintegration`):

.. math::

   R^+ = R\,\Exp(\phi), \qquad
   v^+ = v + g h + R\,h\,J_l(\phi)\,a, \qquad
   p^+ = p + v h + \tfrac12 g h^2 + R\,h^2 J_2(\phi)\,a,

.. math::

   J_2(\phi) = \int_0^1 (1-s)\,\Exp(s\phi)\,ds
             = \tfrac12 I + \tfrac16 [\phi]_\times
               + \tfrac1{24} [\phi]_\times^2 + \cdots .

:math:`J_2` is not :math:`J_l`. The step is exact only under its
assumptions: inputs held constant over the interval, and constant gravity.
With position-dependent gravity and the replay's averaged readings it is
another approximation, if a better one in fast rotation.

**RKMK** :cite:`muntheKaas1998`. Written as :math:`\dot X = X\,u(t, X)^\wedge` with the
body-trivialised field

.. math::

   u(t, X) = \big(\omega,\; a + R^{\mathsf T} g_L(p),\; R^{\mathsf T} v\big),

and :math:`X(t) = X_n \Exp(\Omega(t))`, the local coordinates obey
:math:`\dot\Omega = \dexp^{-1}_{-\Omega}\big(u(t, X_n\Exp(\Omega))\big)`
with :math:`\dexp^{-1}_{-\Omega} u = u + \tfrac12[\Omega, u]
+ \tfrac1{12}[\Omega,[\Omega, u]] + \cdots` (the sign is the one fixed in
:ref:`rkmk-product-manifolds`; the opposite sign passes the usual tests and
caps the order at two). The bracket on :math:`\Lie{se}_2(3)`, for
:math:`\xi = (\phi, \nu, \rho)` and :math:`\eta = (\psi, \mu, \sigma)`, is

.. math::

   [\xi, \eta] = \big(\phi\times\psi,\;
                      \phi\times\mu - \psi\times\nu,\;
                      \phi\times\sigma - \psi\times\rho\big).

A fourth-order state step is not a fourth-order filter: :math:`\Phi` and
:math:`Q_d` would have to be made consistent with it, by the same
convergence test as above. A fair comparison runs the present step, the
exact constant-input step and RKMK4 on the same input reconstruction, and
compares NEES/NIS and cost as well as state error. RKMK4 cannot beat the
exact step when the inputs really are constant over each interval.


.. _sensor-fusion-frame:

Navigation frame: launch-centred inertial
-----------------------------------------

Definition
^^^^^^^^^^

The navigation frame :math:`L` is **launch-centred inertial** (LCI). Its
origin is the launch or take-off point and its axes are the local NED axes
at the initial time :math:`t_0`, frozen in inertial space from then on (they
do not rotate with the Earth). With :math:`W` the ECI frame, :math:`E` ECEF
and :math:`N` local NED (notation of :doc:`frames_notation` and
:doc:`launch_initialization`):

.. math::

   r_{W,0} = {}^{W}\!R_{E}(t_0)\, r_E(\varphi_0, \lambda_0, h_0),
   \qquad
   {}^{W}\!R_{L} = {}^{W}\!R_{E}(t_0)\; {}^{E}\!R_{N}(\varphi_0, \lambda_0),

.. math::

   p = {}^{L}\!R_{W}\,\big(r_W - r_{W,0}\big), \qquad
   v = {}^{L}\!R_{W}\,\dot r_W, \qquad
   g_L(p) = {}^{L}\!R_{W}\; g_W\!\big(r_{W,0} + {}^{W}\!R_{L}\, p\big).

:math:`L` differs from ECI by a constant rotation and translation, so it is
inertial. The origin :math:`(\varphi_0, \lambda_0, h_0)` is read from the
run-configuration sidecar of the replayed log (``lat0_deg``, ``lon0_deg``,
``alt0_ft``).

Why not local NED or ECEF
^^^^^^^^^^^^^^^^^^^^^^^^^

**Local NED** about a fixed origin, with Earth rate neglected, is exactly
group-affine under its own model. But Aetherion's truth runs in ECI and the
IMU measures inertial rates and specific force, so that model is wrong by:

* Earth rate, :math:`15^\circ/\mathrm{h}`. It rotates with attitude in the
  body frame, so the gyro bias state cannot absorb it; over 10 min of weakly
  observable yaw this is about :math:`2.5^\circ`.
* Coriolis, :math:`2\,\omega_\oplus \times v`: about 3.6 mg at 250 m/s, the
  size of a MEMS accelerometer bias.
* Gravity direction: at distance :math:`d` from the origin the local
  vertical is tilted by :math:`d/R_\oplus` (:math:`0.45^\circ` at 50 km),
  which the filter would read as tilt error.

It also cannot carry the rocket to orbit.

**ECEF** loses the group-affine property. Applying the test above to the
ECEF strapdown model (Earth rate, Coriolis, centrifugal) with
:math:`\Omega = -[\omega_\oplus]_\times`, the rotation and position rows
pass, but the velocity row leaves the residual

.. math::

   (\Omega R_1 - R_1 \Omega)\,(v_2 + \Omega\, p_2) \neq 0 .

ECEF (or ECI) positions are also about :math:`6.4\times 10^6` m, which
float32 resolves to only about 0.5 m, the same as one 500 Hz integration
step at 250 m/s.

In LCI there are no Earth-rate or Coriolis terms, the only violation of the
group-affine property is the gravity gradient, truth and IMU are compared
like with like, the same frame serves the rocket, and positions stay around
:math:`10^5` m (float32 resolution of a few centimetres).

Costs
^^^^^

* Gravity is evaluated at the estimated position, not taken as constant.
* GNSS measurements are mapped through the time-dependent rotation
  :math:`{}^{W}\!R_{E}(t)`:

  .. math::

     Y_p = {}^{L}\!R_{W}\big({}^{W}\!R_{E}(t)\, r_E(\varphi, \lambda, h) - r_{W,0}\big),
     \qquad
     Y_v = {}^{L}\!R_{W}\; {}^{W}\!R_{E}(t)\,
           \big({}^{E}\!R_{N}(\varphi,\lambda)\, v_{N} + \omega_\oplus \times r_E\big).

  GNSS velocity is Earth-relative; the transport term
  :math:`\omega_\oplus \times r_E` (up to 465 m/s) makes it inertial.
* **Time base.** A timing error :math:`\delta t` rotates the ECEF-to-LCI
  mapping by :math:`\omega_\oplus\,\delta t`, about 0.47 m per millisecond at
  the Earth's radius. The replay time-base calibration (step 6) must leave a
  residual well below 1 ms.
* Heading and yaw covariance are reported by rotating into the current local
  NED frame.


Error-state composition
-----------------------

Blocks
^^^^^^

The error state is composed from named **blocks**, each with a fixed
dimension, units, frame and process model (``Aetherion/Estimation/Blocks.h``):

.. list-table::
   :header-rows: 1
   :widths: 16 8 22 10 18 10

   * - Block
     - Dim
     - Units
     - Frame
     - Process model
     - Rank
   * - ``nav_core``
     - 9
     - rad, m/s, m (:math:`\phi, \nu, \rho`)
     - LCI
     - strapdown
     - 0
   * - ``gyro_bias``
     - 3
     - rad/s
     - body
     - random walk
     - 1
   * - ``accel_bias``
     - 3
     - m/s²
     - body
     - random walk
     - 2
   * - ``baro_bias``
     - 1
     - m of pressure altitude
     - --
     - random walk
     - 3

The block's position in the error vector is fixed by its **rank**, never by
the order a configuration lists blocks, so the navigation core is always
first and two configurations that share a block agree on its layout. The
barometer bias is a random walk, not a constant: a temperature offset gives a
pressure-altitude error that grows with height, so the bias drifts in a
climb.

Vehicle configuration
^^^^^^^^^^^^^^^^^^^^^

A **configuration** (``Configuration.h``) selects blocks and measurements at
build time. Each measurement declares the blocks it depends on, and a
configuration that selects a measurement without its blocks is rejected.
Whether a measurement is available at run time (no GNSS fix, barometer below
its rated floor) is handled by skipping updates, never by resizing the
state.

The first configuration, ``kNavBaroGnss16``, carries all four blocks
(16 error states) and the updates GNSS position, GNSS velocity and
barometer. It has no magnetometer and no GNSS antenna lever arm.

The second, ``kNavBaroGnssMag19``, adds the magnetometer: a bias block
``mag_bias`` (3, µT, body axes, random walk) after the barometer bias, and the
update ``magnetometer`` (3). The rest of the layout, and so the first
configuration's hash, generated code and golden vectors, is unchanged. The
hash of the second is ``0x1e66518a95f456f1`` in the default filter, and ``0x2a3fc7a1274420d5``
right-invariant without reset.

* The bias is what a calibration leaves of the hard iron, plus the sensor's
  own offset. Without a state for it, a constant error of 1 µT would enter as
  white noise and the filter would be sure of a heading that is up to 3° wrong
  (the horizontal field is some 20 µT).
* The bias and the heading are told apart only when the vehicle turns. In
  straight flight the heading is as good as the bias is known, and the
  covariance says so (``tests/Estimation/test_Magnetometer.cpp``).
* The reference field is an input, in LCI: the caller evaluates a field model at
  the estimated position. The dependence of the field on the position error is
  left out of :math:`H`; it is some 0.03 µT per kilometre.
* Soft iron is not a state. The caller corrects the reading for it.
* The replay harness refuses this configuration: the log contract has no
  magnetometer log yet.

Configuration hash
^^^^^^^^^^^^^^^^^^

Every configuration has a canonical text **descriptor** and a 64-bit FNV-1a
hash of it. The descriptor names the group, the error convention, the covariance form
and the navigation frame, then the blocks in rank order and the measurements with
their block dependencies::

   aetherion.estimation/1
   group=SE2(3)
   error=left-invariant
   covariance=square-root
   transition=closed-form
   reset=full
   gnss_update=relinearised
   frame=LCI
   block=nav_core,9,rad[3],m/s[3],m[3],LCI,strapdown
   block=gyro_bias,3,rad/s[3],body,random_walk
   block=accel_bias,3,m/s^2[3],body,random_walk
   block=baro_bias,1,m[1],none,random_walk
   meas=gnss_position,3,nav_core
   meas=gnss_velocity,3,nav_core
   meas=barometer,1,nav_core+baro_bias

(This is the default filter since 2026-12-28, :ref:`adr-0009` and :ref:`adr-0010`;
the convention, the reset and the GNSS update stay template parameters. A
right-invariant filter has no ``transition`` line, one without reset no ``reset``
line, one with single-pass GNSS updates no ``gnss_update`` line. ``covariance=square-root`` is the covariance form, also a template
parameter of ``InvariantEKF``; see the follow-up study above. The descriptor
text and hash changed on 2026-12-03 when this line was added.)
Generated code and golden vectors carry the hash, so the flight software can
reject a mismatch. The hash of the first configuration is pinned in
``tests/Estimation/test_Configuration.cpp``: changing a block, a measurement
or the filter form fails that test until the pin is updated together with
the generated artefacts.

A filter with the covariance reset has the extra line ``reset=full`` after
``covariance=``, and so its own hash. A descriptor without a ``reset=`` line
means no reset, which leaves every earlier hash valid. A left-invariant
filter has the line ``transition=closed-form`` in the same place
(:ref:`sensor-fusion-discretisation`); a left-invariant descriptor without it is
the filter before 2026-12-27.


Measurement models
------------------

Measurement models (step 5) are written against what Hemerion's drivers
decode, not against idealised quantities:

* **GNSS position** from UBX-NAV-PVT latitude, longitude and height. The
  height is ellipsoidal (NAV-PVT ``height``), mapped to LCI as above.
* **GNSS velocity** from UBX-NAV-PVT ``velN``, ``velE``, ``velD``, made
  inertial and mapped to LCI as above.
* **Barometer**: compensated pressure converted to pressure altitude by
  inverting the standard atmosphere, modelled as
  :math:`y = h(p) + b_p + v`. Constant offsets between pressure altitude and
  ellipsoidal height (geoid, non-standard sea-level pressure) are absorbed by
  :math:`b_p`.

The first configuration assumes the GNSS antenna is at the IMU (no lever
arm). The models are scalar-templated, in the same style as the dynamics, so
one definition serves the double-precision reference filter (via CppAD
Jacobians, :cite:`cppad`) and the code generator.

Implementation (step 5). ``Aetherion/Estimation/MeasurementModels.h``
provides the raw-to-LCI mappings (``gnssPositionLCI``, ``gnssVelocityLCI``
with the transport term, ``nedToLCI`` for the receiver's NED accuracies,
all through the Earth rotation angle at the fix's time,
``LCIFrame::earthRotationAngle``), the pressure-altitude inversion
``pressureAltitude_m`` (the exact layer-by-layer inverse of
``US1976Atmosphere``, including the geopotential conversion and the
above-ceiling decay), and the linearised updates ``gnssPosition<C>``,
``gnssVelocity<C>``, ``barometer<C>`` returning innovation, Jacobian and
the measurement covariance in the convention's innovation coordinates
(rotated by :math:`\hat R^{\mathsf T}` for LI). The barometer's height is
``Environment::GeometricAltitude_m`` of the estimated position (height
above the ellipsoid to 0.1 m below 15 km), with an analytic gradient; the
iterative ``ECEFToGeodeticWGS84`` is not used because it is compiled for
``double`` only and cannot be taped. Every Jacobian is checked against
central differences of the nonlinear maps in both conventions, and the
barometer's again through CppAD, in
``tests/Estimation/test_MeasurementModels.cpp``.


.. _sensor-fusion-filter-equations:

Filter equations
----------------

This section collects the complete filter: noise model, error dynamics with
every block, discretisation, update, initialisation, and the consistency
and observability arguments the validation relies on. Every matrix is the
one the code evaluates (``ProcessModel.h``, ``MeasurementModels.h``,
``EKF.h``, ``EstimationState.h``). The block matrices are written for
``kNavBaroGnss16``, with the error vector ordered by rank,

.. math::

   \xi = (\phi,\ \nu,\ \rho,\ \zeta_g,\ \zeta_a,\ \zeta_p) \in \R^{16},
   \qquad \zeta_\bullet = b_\bullet - \hat b_\bullet,

that is, offsets 0, 3, 6, 9, 12, 15. Another configuration drops the rows
and columns of the blocks it does not carry. The code never hard-codes
these offsets; it reads them from ``Configuration::offset``.

The filter cycle
^^^^^^^^^^^^^^^^

The estimate is :math:`\hat x = (\hat X, \hat b_g, \hat b_a, \hat b_p)` and
:math:`P` is the covariance of :math:`\xi` in the chosen convention
:math:`C`:

1. **Predict** over each IMU interval :math:`h` with the readings
   :math:`u = (\tilde\omega, \tilde a)`:
   :math:`\hat x \leftarrow \mathrm{propagate}(\hat x, u, h)`,
   :math:`P \leftarrow \Phi P \Phi^{\mathsf T} + Q_d`.
2. **Update** for each measurement at its validity time:
   :math:`z, H, R` from the measurement model;
   :math:`S = H P H^{\mathsf T} + R`, :math:`K = P H^{\mathsf T} S^{-1}`;
   :math:`\hat x \leftarrow \hat x \boxplus_C K z`;
   :math:`P \leftarrow (I - KH) P (I - KH)^{\mathsf T} + K R K^{\mathsf T}`.
3. **Score** against truth, where it is available:
   NEES :math:`= e^{\mathsf T} P^{-1} e` with :math:`e = \hat x \boxminus_C x`,
   and NIS :math:`= z^{\mathsf T} S^{-1} z` from each update.

The retraction :math:`\boxplus_C` and its inverse :math:`\boxminus_C` are
the only places where the convention touches the state (``retract<C>``,
``error<C>``):

.. math::

   \hat x \boxplus_R \delta = \big(\Exp(\delta_{\mathrm{nav}})\,\hat X,\ \hat b + \delta_b\big),
   \qquad
   \hat x \boxplus_L \delta = \big(\hat X\,\Exp(\delta_{\mathrm{nav}}),\ \hat b + \delta_b\big),

.. math::

   \hat x \boxminus_R x = \big(\Log(X \hat X^{-1}),\ b - \hat b\big),
   \qquad
   \hat x \boxminus_L x = \big(\Log(\hat X^{-1} X),\ b - \hat b\big).

They are exact inverses of each other, and the code tests that they are.

Noise model
^^^^^^^^^^^

The IMU readings are the true inertial rate and specific force (body frame)
plus a bias and white noise. Each bias is a random walk:

.. math::

   \tilde\omega = \omega + b_g + n_g, \qquad
   \tilde a = a + b_a + n_a, \qquad
   \dot b_g = w_g, \quad \dot b_a = w_a, \quad \dot b_p = w_p .

The noise vector :math:`n = (n_g, n_a, w_g, w_a, w_p) \in \R^{13}` has the
diagonal power spectral density

.. math::

   Q_c = \operatorname{diag}\big(\sigma_g^2 I_3,\ \sigma_a^2 I_3,\
         \sigma_{bg}^2 I_3,\ \sigma_{ba}^2 I_3,\ \sigma_{bp}^2\big),

with the densities of ``ProcessNoise``: :math:`\sigma_g` in
rad/s/√Hz, :math:`\sigma_a` in m/s²/√Hz, :math:`\sigma_{bg}` in rad/s²/√Hz,
:math:`\sigma_{ba}` in m/s³/√Hz and :math:`\sigma_{bp}` in m/s/√Hz. The noise
layout follows the configuration: the IMU white noise comes first, then one
random-walk driver per carried bias block in rank order
(``noiseDimension``, ``noiseOffset``).

The bias random walks model slow drift, not a constant offset that is
merely unknown. A bias that really is constant gives a bias-block NEES
below its dimension: the walk keeps the filter's variance above the true
error variance. The barometer block shows exactly this on synthetic logs,
where the drawn pressure bias is constant. Its ANEES per dimension is 0.70,
the mean over seeds 1--20 in both conventions, as recorded in
``test_Replay.cpp`` (2026-11-13).

Error dynamics
^^^^^^^^^^^^^^

**Why the navigation error is autonomous.** Write the navigation
kinematics of :ref:`sensor-fusion-filter-form` as a vector field on the
group, with :math:`\omega, a` the true rate and specific force:

.. math::

   f_u(X) =
   \begin{bmatrix}
     R\,[\omega]_\times & R\,a + g & v \\
     0 & 0 & 0 \\
     0 & 0 & 0
   \end{bmatrix} .

Substituting :math:`X = \eta\hat X` (right-invariant) or
:math:`X = \hat X\eta` (left-invariant) into
:math:`\dot X = f_u(X)`, :math:`\dot{\hat X} = f_{\hat u}(\hat X)`, the
group-affine identity removes :math:`\hat X` from the error dynamics. With
:math:`u = \hat u` (no bias error, no noise) they reduce to

.. math::

   \text{RI:}\quad \dot\eta = f_u(\eta) - \eta\, f_u(I)
   \quad\Longrightarrow\quad
   \dot R_\eta = 0,\quad
   \dot v_\eta = g - R_\eta\, g,\quad
   \dot p_\eta = v_\eta,

.. math::

   \text{LI:}\quad \dot\eta = f_u(\eta) - f_u(I)\,\eta .

The RI error does not depend on the estimate or on the IMU readings. The LI
error depends on the readings but not on the estimate. For group-affine
dynamics :cite:`barrau2017iekf` the error obeys the
**log-linear property**: if :math:`\eta_0 = \Exp(\xi_0)` and
:math:`\dot\xi = A\,\xi` with the :math:`A` obtained by linearising these
equations, then :math:`\eta_t = \Exp(\xi_t)` exactly, for errors of any
size. The linearised propagation of the navigation error is therefore not
an approximation. Gravity that varies with position and the bias
couplings below are what make it one, in this filter: they are the
"imperfect" part of the imperfect IEKF.

**Full first-order dynamics.** Expanding about the estimate with
:math:`\hat\omega = \tilde\omega - \hat b_g`,
:math:`\hat a = \tilde a - \hat b_a`, :math:`g = g_L(\hat p)`,
:math:`G = \partial g_L/\partial p\,(\hat p)` and

.. math::

   \Ad_{\hat X} =
   \begin{bmatrix}
     \hat R & 0 & 0 \\
     [\hat v]_\times \hat R & \hat R & 0 \\
     [\hat p]_\times \hat R & 0 & \hat R
   \end{bmatrix},

the error obeys :math:`\dot\xi = F\,\xi + \Gamma\,n` (:math:`\Gamma` is
``G`` in the code). Rows and columns are ordered
:math:`(\phi, \nu, \rho, \zeta_g, \zeta_a, \zeta_p)` and the noise columns
:math:`(n_g, n_a, w_g, w_a, w_p)`:

.. math::

   F_R =
   \begin{bmatrix}
     0 & 0 & 0 & -\hat R & 0 & 0 \\
     [g]_\times - G[\hat p]_\times & 0 & G & -[\hat v]_\times \hat R & -\hat R & 0 \\
     0 & I & 0 & -[\hat p]_\times \hat R & 0 & 0 \\
     0 & 0 & 0 & 0 & 0 & 0 \\
     0 & 0 & 0 & 0 & 0 & 0 \\
     0 & 0 & 0 & 0 & 0 & 0
   \end{bmatrix},
   \qquad
   \Gamma_R =
   \begin{bmatrix}
     \hat R & 0 & 0 & 0 & 0 \\
     [\hat v]_\times \hat R & \hat R & 0 & 0 & 0 \\
     [\hat p]_\times \hat R & 0 & 0 & 0 & 0 \\
     0 & 0 & I & 0 & 0 \\
     0 & 0 & 0 & I & 0 \\
     0 & 0 & 0 & 0 & 1
   \end{bmatrix},

.. math::

   F_L =
   \begin{bmatrix}
     -[\hat\omega]_\times & 0 & 0 & -I & 0 & 0 \\
     -[\hat a]_\times & -[\hat\omega]_\times & \hat R^{\mathsf T} G \hat R & 0 & -I & 0 \\
     0 & I & -[\hat\omega]_\times & 0 & 0 & 0 \\
     0 & 0 & 0 & 0 & 0 & 0 \\
     0 & 0 & 0 & 0 & 0 & 0 \\
     0 & 0 & 0 & 0 & 0 & 0
   \end{bmatrix},
   \qquad
   \Gamma_L =
   \begin{bmatrix}
     I & 0 & 0 & 0 & 0 \\
     0 & I & 0 & 0 & 0 \\
     0 & 0 & 0 & 0 & 0 \\
     0 & 0 & I & 0 & 0 \\
     0 & 0 & 0 & I & 0 \\
     0 & 0 & 0 & 0 & 1
   \end{bmatrix}.

In the RI form the bias coupling and the noise input are the first two
column blocks of :math:`\Ad_{\hat X}`. The barometer bias couples to
nothing in propagation; it enters only through the barometer's :math:`H`.

*Derivation of the RI rows.* With :math:`\eta = X\hat X^{-1} \approx
I + \xi^\wedge`, the physical errors are
:math:`\delta v = \nu - [\hat v]_\times\phi` and
:math:`\delta p = \rho - [\hat p]_\times\phi`, and the true inputs are
:math:`\omega = \hat\omega - \zeta_g - n_g`,
:math:`a = \hat a - \zeta_a - n_a`. Differentiating
:math:`R\hat R^{\mathsf T}` gives
:math:`\dot\phi = -\hat R(\zeta_g + n_g)`. The velocity component of
:math:`\eta` is :math:`v - R\hat R^{\mathsf T}\hat v`, whose derivative is

.. math::

   \dot\nu = R(a - \hat a) + g_L(p) - (I + [\phi]_\times)\,g_L(\hat p)
             + [\hat v]_\times\dot\phi
           = \big([g]_\times - G[\hat p]_\times\big)\phi + G\rho
             - [\hat v]_\times\hat R\,\zeta_g - \hat R\,\zeta_a + \text{noise},

and :math:`\dot\rho = \nu + [\hat p]_\times\dot\phi` in the same way.
*LI rows.* With :math:`\eta = \hat X^{-1}X`, the physical errors are
:math:`\delta v = \hat R\nu` and :math:`\delta p = \hat R\rho`.
Differentiating :math:`\hat R^{\mathsf T}R` and using
:math:`[\phi]_\times[\hat\omega]_\times - [\hat\omega]_\times[\phi]_\times
= -[\hat\omega\times\phi]_\times` gives the
:math:`-[\hat\omega]_\times` diagonal. The specific-force term
:math:`\hat R^{\mathsf T}R\,a - \hat a \approx -[\hat a]_\times\phi -
\zeta_a` gives the :math:`(\nu, \phi)` block, and
:math:`\hat R^{\mathsf T}G\,\delta p` gives :math:`\hat R^{\mathsf T}G\hat R`.

The noise enters with a minus sign in the derivation and with a plus sign
in :math:`\Gamma`. The sign does not matter: :math:`n` is zero-mean and
white, so only :math:`\Gamma Q_c \Gamma^{\mathsf T}` reaches the
covariance. Both :math:`F` matrices were checked entry by entry against
central differences of the full nonlinear step, first in the prototype and
again in ``test_ProcessModel.cpp`` (:ref:`sensor-fusion-step5`).

**The gravity gradient.** In the LCI frame,
:math:`G \approx (\mu/r^3)\,(3\hat r\hat r^{\mathsf T} - I)` (central
term; ``LCIFrame::gravityGradient`` omits J2 in the gradient, though not in
:math:`g` itself). Its largest eigenvalue, :math:`2\mu/r^3 \approx
3\times10^{-6}\,\mathrm{s^{-2}}`, belongs to the vertical direction and is
positive: a height error feeds a growing velocity error, the classical
vertical-channel instability, with a time constant of about 10 min. GNSS
and the barometer bound it long before that. The negative horizontal
eigenvalues give the Schuler oscillation (84 min period). Over the
flights considered here both are small. They are kept because they cost
nothing and because the RI :math:`(\nu, \phi)` block
:math:`-G[\hat p]_\times` grows with distance from the origin.

.. _sensor-fusion-discretisation:

Discretisation
^^^^^^^^^^^^^^

Over an IMU interval of length :math:`h`, the readings are held at the
average of the two bounding samples. The two conventions are discretised
differently.

**Right-invariant.** The code uses

.. math::

   \bar F = \tfrac12\big(F(\hat x_k, u) + F(\hat x_{k+1}, u)\big), \qquad
   \bar\Gamma = \tfrac12\big(\Gamma(\hat x_k) + \Gamma(\hat x_{k+1})\big),

.. math::

   \Phi = I + \bar F h + \tfrac12(\bar F h)^2, \qquad
   Q_d = \bar\Gamma\, Q_c\, \bar\Gamma^{\mathsf T} h .

Averaging :math:`F` over the step is required for RI, not optional (see
:ref:`sensor-fusion-convention-evidence`). :math:`\Phi` is then a
second-order one-step map, consistent with the second-order nonlinear
step. ``test_ProcessModel.cpp`` verifies this as a convergence order, not
as a tolerance.

**Left-invariant.** Here :math:`F` contains :math:`-[\omega]_\times`, and the
series is wrong by about :math:`(\lVert\omega\rVert h)^3/6` in the rotation
blocks. That is :math:`2\times 10^{-7}` at 1 rad/s and 100 Hz, but 9 % when the
vehicle turns by 0.8 rad within a step. ``leftInvariantTransition()``
therefore gives :math:`\Phi` as the derivative of the nonlinear step
``propagate()`` itself. With :math:`E = \Exp(-\omega h)`, the specific force
:math:`c = \Exp(\omega h/2)\,\hat a` that the step integrates, and
:math:`G_b = \hat R^{\mathsf T} G \hat R`,

.. math::

   \Phi = \operatorname{blockdiag}(E, E, E, I)
   \begin{bmatrix}
     I & 0 & 0 & -h J_l(\omega h) & 0 \\
     -h[c]_\times & I & h G_b
       & \tfrac{h^2}{2}[c]_\times J_l(\tfrac{\omega h}{2}) & -h \Exp(\tfrac{\omega h}{2}) \\
     -\tfrac{h^2}{2}[c]_\times & h I & I + \tfrac{h^2}{2} G_b
       & \tfrac{h^3}{4}[c]_\times J_l(\tfrac{\omega h}{2}) & -\tfrac{h^2}{2}\Exp(\tfrac{\omega h}{2}) \\
     0 & 0 & 0 & I & 0 \\
     0 & 0 & 0 & 0 & I
   \end{bmatrix}

in the order :math:`\phi, \nu, \rho, b_g, b_a`; further bias blocks are
identity. It holds for any rotation within the step. The one approximation is
that :math:`G` keeps the central gravity term only. The covariance is then
propagated with the linearisation of the map that moves the mean, which is
not the same as :math:`\exp(Fh)`: the two differ by the truncation of the step
itself. ``test_ProcessModel.cpp`` compares :math:`\Phi` with CppAD's derivative
of ``propagate()`` from 0 to 2.3 rad per step; they agree to
:math:`2\times 10^{-10}` at 50 Hz, which is the J2 part of :math:`G`. The matching noise input :math:`\Gamma` is constant for LI, so
:math:`\bar\Gamma = \Gamma`.

RI keeps the series: golden vectors rest on it, and its :math:`F` does not
contain :math:`\omega`.

:math:`Q_d` is the rectangle rule. The exact discrete noise is

.. math::

   Q_d^{\mathrm{exact}} = \int_0^h e^{\bar F s}\, \bar\Gamma Q_c \bar\Gamma^{\mathsf T}\,
                          e^{\bar F^{\mathsf T} s}\, ds
   = \bar\Gamma Q_c \bar\Gamma^{\mathsf T} h
     + \tfrac12\big(\bar F \bar\Gamma Q_c \bar\Gamma^{\mathsf T}
                    + \bar\Gamma Q_c \bar\Gamma^{\mathsf T} \bar F^{\mathsf T}\big) h^2
     + O(h^3) .

The dropped :math:`h^2` term is mostly the cross-covariance that the
attitude noise builds in velocity (through :math:`[g]_\times` or
:math:`-[\hat a]_\times`) and that the velocity noise builds in position
(through :math:`I`) within one step. It affects consistency only, not the
mean. Unlike :math:`\Phi`, :math:`Q_d` is not covered by the convergence
test. Van Loan's method :cite:`vanloan1978` would give the exact integral
for constant :math:`\bar F` if step 7 shows the difference matters.

Update
^^^^^^

Each measurement model returns the innovation :math:`z`, the Jacobian
:math:`H` on the full error vector and the measurement covariance
:math:`R`, all in the convention's innovation coordinates (table in
:ref:`sensor-fusion-filter-form`). Written on the 16-dimensional error
vector:

.. list-table::
   :header-rows: 1
   :widths: 18 18 64

   * - Measurement
     - Conv.
     - :math:`z`; :math:`H` on :math:`(\phi, \nu, \rho, \zeta_g, \zeta_a, \zeta_p)`; :math:`R`
   * - GNSS position
     - RI
     - :math:`y - \hat p`;
       :math:`[\,-[\hat p]_\times,\ 0,\ I,\ 0,\ 0,\ 0\,]`;
       :math:`\Sigma_L`
   * -
     - LI
     - :math:`\hat R^{\mathsf T}(y - \hat p)`;
       :math:`[\,0,\ 0,\ I,\ 0,\ 0,\ 0\,]`;
       :math:`\hat R^{\mathsf T}\Sigma_L\hat R`
   * - GNSS velocity
     - RI
     - :math:`y - \hat v`;
       :math:`[\,-[\hat v]_\times,\ I,\ 0,\ 0,\ 0,\ 0\,]`;
       :math:`\Sigma_L`
   * -
     - LI
     - :math:`\hat R^{\mathsf T}(y - \hat v)`;
       :math:`[\,0,\ I,\ 0,\ 0,\ 0,\ 0\,]`;
       :math:`\hat R^{\mathsf T}\Sigma_L\hat R`
   * - Barometer
     - RI
     - :math:`y - h(\hat p) - \hat b_p`;
       :math:`[\,-\nabla h^{\mathsf T}[\hat p]_\times,\ 0,\ \nabla h^{\mathsf T},\ 0,\ 0,\ 1\,]`;
       :math:`\sigma_b^2`
   * -
     - LI
     - same :math:`z`;
       :math:`[\,0,\ 0,\ \nabla h^{\mathsf T}\hat R,\ 0,\ 0,\ 1\,]`;
       :math:`\sigma_b^2`

:math:`\Sigma_L` is the receiver's NED covariance rotated into LCI
(``nedToLCI``). :math:`\nabla h` is the analytic gradient of the
ellipsoidal height (``ellipsoidalHeightGradient``). The rows follow from
the first-order physical errors given above:
:math:`\delta p = \rho - [\hat p]_\times\phi` (RI) or :math:`\hat R\rho`
(LI). For LI the GNSS innovation and its covariance are both rotated by
:math:`\hat R^{\mathsf T}`. This is the same information as the
world-frame innovation, and the NIS
:math:`z^{\mathsf T}S^{-1}z` is unchanged by the rotation. The rotation is
what makes :math:`H` constant.

The gain and covariance update are the standard ones,

.. math::

   S = H P H^{\mathsf T} + R, \qquad K = P H^{\mathsf T} S^{-1}, \qquad
   \delta = K z,

.. math::

   \hat x^+ = \hat x \boxplus_C \delta, \qquad
   P^+ = (I - KH)\,P\,(I - KH)^{\mathsf T} + K R K^{\mathsf T}.

This is the Joseph form of the covariance update, the ``Joseph`` option of
``CovarianceForm``; the default ``SquareRoot`` form is described in
:ref:`sensor-fusion-sqrt-covariance` and gives the same result in exact
arithmetic. The Joseph form is algebraically equal to :math:`(I - KH)P` for the
optimal gain. It stays symmetric and positive semi-definite for *any*
:math:`K`, including one perturbed by rounding, which is why it was chosen
and why it is the baseline for the float32 question of step 7b. :math:`S`
is factorised once (LDLᵀ) and reused for :math:`K` and the NIS. The
guards against a non-finite or indefinite :math:`R`, and against an
:math:`S` that does not factorise, are described under
:ref:`sensor-fusion-reference-filter`.

The correction is applied through the group, not added. For RI it
multiplies on the left, :math:`\hat X^+ = \Exp(\delta_{\mathrm{nav}})\hat
X`. A large correction (a heading error tens of degrees wide becoming
observable) is therefore applied as a rotation of the whole extended pose,
which carries velocity and position with it. Without the covariance reset
below, this is where the two conventions part company
(:ref:`sensor-fusion-convention-evidence`).

.. _sensor-fusion-sqrt-covariance:

Square-root covariance
^^^^^^^^^^^^^^^^^^^^^^

``InvariantEKF<S, C, Form, Reset>`` carries the covariance in one of two forms,
selected by the third template parameter ``CovarianceForm`` (default
``kCovarianceForm`` in ``Configuration.h``, currently ``SquareRoot``). The
form is part of the configuration descriptor (``covariance=square-root`` or
``covariance=joseph``) and therefore of the hash, so goldens and generated
code generated for one form are refused by a build expecting the other.

``Joseph``
   :math:`P` is stored and updated as written above.

``SquareRoot``
   A factor :math:`F` with :math:`P = F F^{\mathsf T}` is stored; :math:`P`
   is only formed as a cached product for scoring and read-back.

   *Initialisation.* :math:`F_0` is a factor of :math:`P_0`
   (``covariance_detail::psdFactor``, below).

   *Predict.* With :math:`L_q` a factor of :math:`Q_d`, the QR
   decomposition

   .. math::

      \begin{bmatrix} (\Phi F)^{\mathsf T} \\ L_q^{\mathsf T}\end{bmatrix}
      = Q \begin{bmatrix} F^{+\mathsf T} \\ 0 \end{bmatrix}

   gives the new factor :math:`F^{+}` without ever forming
   :math:`\Phi P \Phi^{\mathsf T} + Q_d`, so the condition number seen by the
   arithmetic is that of :math:`F`, the square root of that of :math:`P`.

   *Update.* The Kailath pre-array: with :math:`R = L_r L_r^{\mathsf T}`,
   triangularise :math:`\begin{bmatrix} L_r & H F \\ 0 & F \end{bmatrix}`
   (rows signed so the diagonal is positive). The blocks give the factor of
   :math:`S`, :math:`\bar K = P H^{\mathsf T} L_e^{-\mathsf T}` and the new
   :math:`F^{+}`; the gain is :math:`K = \bar K L_e^{-1}`. The result is
   positive semi-definite by construction for any rounding in the factors.

Why it is the default. In single precision the right-invariant :math:`P` of
the rocket ascent has a condition number near :math:`10^{13}` (world-frame
coordinates coupled through :math:`[\hat p]_\times` and :math:`[\hat v]_\times`).
Joseph loses positive definiteness there; the square-root form does not
(:ref:`sensor-fusion-convention-evidence`, follow-up of 2026-12-03).

``psdFactor``: equilibration and a rank-revealing factorisation
""""""""""""""""""""""""""""""""""""""""""""""""""""""""""""""""

``covariance_detail::psdFactor`` returns :math:`F` with :math:`F F^{\mathsf T} = M`
for a symmetric positive semi-definite :math:`M`. It factors :math:`P_0`,
:math:`Q_d` and :math:`R`. Any new code that factors a covariance must go
through it, never through a bare ``Eigen::LDLT`` or ``Eigen::LLT``. Two
properties of the inputs shape it, and each one was learnt from a defect.

*Scale.* :math:`Q_d` and :math:`P_0` mix entries many orders of magnitude
apart (position variances of :math:`10^{4}` beside bias-walk variances of
:math:`10^{-14}`). Elimination error scales with the *largest* entries, so
on such a matrix it swamps the small pivots, and a clamp of negative pivots
then discards them. ``psdFactor`` therefore equilibrates first: with
:math:`D_s = \mathrm{diag}(\sqrt{M_{ii}})` it factorises
:math:`D_s^{-1} M D_s^{-1}`, whose diagonal is one, and multiplies :math:`D_s`
back into the factor.

*Rank.* :math:`Q_d = G Q_c G^{\mathsf T} \Delta t` with :math:`G` of size
:math:`16 \times 13` has rank 13 by construction, so three pivots of any
factorisation are rounding. The factorisation must notice that and stop.
``psdFactor`` is a pivoted Cholesky with complete diagonal pivoting and a
rank cutoff (LAPACK ``pstrf``): every step eliminates on the largest
remaining diagonal, and once that is below :math:`n\,\varepsilon` (the
equilibrated diagonal is one) the rest is zero. :math:`F` is a row
permutation of the lower-triangular factor, which the QR steps do not mind.

How it was found. Until v0.19.0 ``psdFactor`` was an unscaled pivoted LDLᵀ
whose negative pivots were clamped to zero. The 60 s replay
(``generate_golden_vectors --duration 60 --convention ri``) disagreed between
the square-root and the Joseph form, while Hemerion's Potter-form skeleton
(float32, double and long double) agreed with Joseph. A recursion in
``__float128`` (Joseph form, the recorded :math:`\Phi`, :math:`Q_d`, :math:`H`,
:math:`R`) decided it: the accelerometer-bias :math:`z` variance (index 14)
after 60 s was :math:`6.567\cdot10^{-7}` in quad, :math:`6.5\cdot10^{-7}` in
Joseph and :math:`1.06\cdot10^{-6}` in the square-root form. Equilibration
fixed that symptom (:math:`6.566\cdot10^{-7}`) but not the cause underneath:
``Eigen::LDLT`` is not rank-revealing. On the right-invariant :math:`Q_d` it
sometimes took a pivot of :math:`3\cdot10^{-16}` while unit pivots remained;
dividing by it produced a later pivot of :math:`-4.1`, the clamp dropped it,
and the factor rebuilt the position block of :math:`Q_d` up to four times too
large. That happened in 154 of the 1500 predicts of
``test_CovarianceForm.cpp``, whose right-invariant check then failed on every
CI platform by different amounts (the replay of the generated C against the
golden vectors failed too: rounding-level differences in :math:`Q_d` changed
which wrong factor came out). The same ``__float128`` recursion on the test
scenario measured the damage, as the largest error of :math:`P` relative to
:math:`\sqrt{P_{ii} P_{jj}}`:

.. list-table::
   :header-rows: 1
   :widths: 50 25 25

   * - Right-invariant, double, against ``__float128`` Joseph
     - 15 s
     - 60 s
   * - square-root, equilibrated LDLᵀ (the intermediate state)
     - :math:`7.0\cdot10^{-5}`
     - :math:`2.6\cdot10^{-3}`
   * - square-root, pivoted Cholesky with rank cutoff (v0.19.1)
     - :math:`3.4\cdot10^{-13}`
     - :math:`5.0\cdot10^{-12}`
   * - Joseph
     - :math:`6.0\cdot10^{-11}`
     - :math:`3.1\cdot10^{-9}`

An eigendecomposition of the equilibrated matrix and the structured factor
:math:`G\,\sqrt{Q_c \Delta t}` (no factorisation at all) did as well as the
pivoted Cholesky; the pivoted Cholesky was chosen because it needs neither an
iterative solver nor :math:`G` at the call site. The left-invariant :math:`Q_d` has exact zeros
where the right-invariant one has rounding, so no pivot was ever clamped and
both forms were within :math:`10^{-13}` of quad throughout. On the committed
60 s replay (9300 records) the reference is now within :math:`3.6\cdot10^{-12}`
of the quad recursion at every record and the index-14 variance is
:math:`6.476091\cdot10^{-7}` in the square-root form, in Joseph and in quad
(a different trajectory from the numbers above: the gains, and with them the
recorded :math:`\Phi`, depend on the covariance). ``test_CovarianceForm.cpp``
now holds both conventions to the same limits, about a hundred times the
observed differences.

The lesson for later changes to the covariance code: a disagreement between
two correct-looking forms is settled by a higher-precision recursion on the
same :math:`\Phi`, :math:`Q_d`, :math:`H`, :math:`R`, not by deciding which
form is more trustworthy, and not by loosening the test tolerance. A fix is
finished when the higher-precision recursion agrees, not when the symptom
that started the search is gone. The golden vectors were regenerated after
each fix.

Initial covariance
^^^^^^^^^^^^^^^^^^

Initial uncertainty is naturally stated in physical coordinates: a
world-frame attitude error :math:`\delta\theta` (with
:math:`R = \Exp(\delta\theta)\hat R`), :math:`\delta v`, :math:`\delta p`
and the biases. ``covarianceFromPhysical`` maps it to first order,
:math:`P = J P_{\mathrm{phys}} J^{\mathsf T}`, with

.. math::

   J_R =
   \begin{bmatrix}
     I & 0 & 0 & 0 \\
     [\hat v]_\times & I & 0 & 0 \\
     [\hat p]_\times & 0 & I & 0 \\
     0 & 0 & 0 & I_7
   \end{bmatrix},
   \qquad
   J_L = \operatorname{blockdiag}\big(\hat R^{\mathsf T},\ \hat R^{\mathsf T},\
                                      \hat R^{\mathsf T},\ I_7\big).

:math:`J_R` follows from :math:`\nu = \delta v + [\hat v]_\times\delta\theta`
and :math:`\rho = \delta p + [\hat p]_\times\delta\theta`. :math:`J_L`
follows from :math:`\phi = \hat R^{\mathsf T}\delta\theta`,
:math:`\nu = \hat R^{\mathsf T}\delta v` and
:math:`\rho = \hat R^{\mathsf T}\delta p`. Starting both conventions from
the same :math:`P_{\mathrm{phys}}` is what makes paired comparisons fair.
At the origin of LCI with :math:`\hat v = 0`, :math:`J_R = I`. At
:math:`\lVert\hat p\rVert = 10^5` m, the :math:`[\hat p]_\times` block
turns 1 mrad of attitude uncertainty into 100 m of :math:`\rho`
uncertainty. That is the conditioning cost of RI in single precision.

.. _sensor-fusion-covariance-reset:

Covariance reset
^^^^^^^^^^^^^^^^

After an update the estimate moves by :math:`\delta`, but :math:`P^+` still
describes the error about the *prior* estimate's linearisation. The
error about the new estimate is, to first order in the residual error
:math:`e`,

.. math::

   \text{RI:}\quad \xi^+ = \Log\big(\Exp(\delta + e)\Exp(-\delta)\big)
                  \approx J_l(\delta)\,e
                  = \big(I + \tfrac12\ad_\delta + \dots\big)\,e,

.. math::

   \text{LI:}\quad \xi^+ = \Log\big(\Exp(-\delta)\Exp(\delta + e)\big)
                  \approx J_l(-\delta)\,e
                  = \big(I - \tfrac12\ad_\delta + \dots\big)\,e,

with :math:`J_l(\delta) = \sum_k \ad_\delta^k/(k+1)!` the left Jacobian of
:math:`\Lie{SE}_2(3)` (``SE23::LeftJacobian``, closed form) and the adjoint of :math:`\Lie{se}_2(3)` (from the bracket given under
:ref:`sensor-fusion-filter-form`)

.. math::

   \ad_\delta =
   \begin{bmatrix}
     [\delta_\phi]_\times & 0 & 0 \\
     [\delta_\nu]_\times & [\delta_\phi]_\times & 0 \\
     [\delta_\rho]_\times & 0 & [\delta_\phi]_\times
   \end{bmatrix}

acting on the navigation block. The bias blocks need no reset, because
their correction is additive. The reset is
:math:`P^+ \leftarrow J_\delta P^+ J_\delta^{\mathsf T}`, applied to the factor
as :math:`F^+ \leftarrow J_\delta F^+` in the square-root form.

Since :math:`J_l(\delta) = \Ad_{\Exp(\delta)} J_l(-\delta)`, the reset keeps
:math:`P_R = \Ad_{\hat X} P_L \Ad_{\hat X}^{\mathsf T}` through the update. The
two conventions are then the same filter in exact arithmetic, and differ only
by the discretisation of :math:`\Phi` and by rounding.

The reset is the fourth template parameter of the filter:

.. code-block:: cpp

   InvariantEKF<double, ErrorConvention::LeftInvariant,
                CovarianceForm::SquareRoot, CovarianceReset::Full> ekf(cfg, frame, noise);

This is the default since 2026-12-28, in the filter, in ``EkfReplay``, in
``generate_ekf_c`` and in ``generate_golden_vectors`` (:doc:`codegen`); each
takes ``--reset none`` or ``CovarianceReset::None`` for the filter without it.
Golden vector files with ``_reset`` in their name belong to the filter with
reset. Reasons and numbers are in :ref:`adr-0009`.

.. _sensor-fusion-relinearised:

Relinearised GNSS update
^^^^^^^^^^^^^^^^^^^^^^^^

The reset is as right as the correction it is given. When a fix moves the
estimate far, as the first one after an outage does, a linearisation at the
estimate before the fix is not right. So the filter linearises GNSS updates
twice. The first pass gives :math:`\delta_1`; with the innovation :math:`z_1`
and Jacobian :math:`H_1` evaluated at :math:`\hat x \boxplus \delta_1`, the
update is then applied from the original estimate and covariance with

.. math::

   H = H_1 J_{\delta_1}, \qquad z = z_1 + H\,\delta_1 .

The NIS in the result, and any gate on it, is that of the first pass. It is the
fifth template parameter of the filter, ``GnssUpdate``, with the default
``Relinearised``; the tools take ``--gnss-update single-pass`` for the filter
without it. Barometer and magnetometer updates are linearised once. Reasons and
numbers are in :ref:`adr-0010`.

.. _sensor-fusion-consistency:

Consistency statistics
^^^^^^^^^^^^^^^^^^^^^^

If the filter is consistent and the errors are Gaussian, the NEES of a
block of dimension :math:`n` at one instant is a draw from
:math:`\chi^2_n`, and the NIS of a measurement of dimension :math:`m` is a
draw from :math:`\chi^2_m`. Dividing by the dimension (as the replay
summary does) puts both around 1. Two facts decide how such numbers can be
read.

**Innovations are white; estimation errors are not.** For an optimal
filter the innovation sequence is white, so the average NIS over :math:`K`
updates satisfies
:math:`K m\,\overline{\mathrm{NIS}}/m \sim \chi^2_{Km}` and has a tight
interval. Consecutive estimation errors are strongly correlated (a
slowly varying tilt or bias error stays the same for many IMU steps). The
time average of one run's NEES is therefore much closer to *one*
:math:`\chi^2_n` draw than to :math:`K` of them. For a 3-dof block the
two-sided 95 % interval of one draw divided by 3 is
:math:`[0.07,\ 3.12]`; for the 9-dof navigation core it is
:math:`[0.30,\ 2.11]`.

**So a claim is carried by the mean over seeds.** With :math:`N`
independent runs (seeds), :math:`N n\,\mathrm{ANEES} \sim
\chi^2_{Nn}` in the conservative one-draw-per-run reading, and the 95 %
interval is

.. math::

   \Big[\ \tfrac{1}{Nn}\,\chi^2_{Nn}(0.025),\ \
          \tfrac{1}{Nn}\,\chi^2_{Nn}(0.975)\ \Big],
   \qquad
   N = 20,\ n = 9:\ [0.80,\ 1.22].

This is why the evidence here is quoted over seeds and the tests put loose
bounds on each seed (``test_Replay.cpp``). A single seed's ANEES
distinguishes neither a consistent filter from a slightly inconsistent
one, nor one convention from the other.

**The signature table.** Read together, the two statistics locate a fault:

.. list-table::
   :header-rows: 1
   :widths: 22 22 56

   * - NEES
     - NIS
     - Reading
   * - ≈ 1
     - ≈ 1
     - Consistent.
   * - ≫ 1
     - ≈ 1
     - Filter and measurements agree with each other but not with truth:
       a time-stamp or frame mismatch between truth and measurements
       (both real-log incidents above), or an unobservable direction
       drifting.
   * - ≫ 1
     - ≫ 1
     - Filter overconfident: :math:`Q` or :math:`R` too small, or a model
       error.
   * - ≪ 1
     - ≪ 1
     - Filter pessimistic: :math:`Q` or :math:`R` too large (barometer NIS
       0.11 at :math:`\sigma_b = 1` m, first real replay).

NEES must be computed in the filter's own coordinates,
:math:`e = \hat x \boxminus_C x`, and each block scored against its own
marginal of :math:`P` (see :ref:`sensor-fusion-validation`).

.. _sensor-fusion-observability:

Observability
^^^^^^^^^^^^^

Observability does not depend on the coordinates, so it is clearest in
physical ones. To first order, with :math:`f_L = \hat R\hat a` the
specific force in LCI,

.. math::

   \dot{\delta\theta} = -\hat R\,\zeta_g, \qquad
   \dot{\delta v} = -[f_L]_\times\,\delta\theta - \hat R\,\zeta_a
                    + G\,\delta p, \qquad
   \dot{\delta p} = \delta v .

(In RI coordinates the attitude-velocity block reads :math:`[g]_\times`
rather than :math:`-[f_L]_\times`. The reason is that
:math:`\nu = \delta v + [\hat v]_\times\phi`, and differentiating
:math:`[\hat v]_\times\phi` returns :math:`[f_L + g]_\times\phi`, which
cancels the specific-force term. The unobservable subspace is the same one,
written in different coordinates.)

GNSS position and velocity measure :math:`\delta p` and :math:`\delta v`.
Attitude and biases are seen only through how they drive
:math:`\delta v`. In flight with a constant specific force (straight,
unaccelerated, wings level) two combinations leave :math:`\delta v`
untouched:

* **Rotation about the specific force.** :math:`[f_L]_\times\,\delta\theta
  = 0` for :math:`\delta\theta \parallel f_L`. In level flight
  :math:`f_L` is vertical, so this is yaw. The gyro-bias component that
  integrates into it is unobservable with it. This is the yaw drift seen
  in calm, trimmed flight (case 11, calm) and in 300 s of straight flight
  in the prototype.
* **Tilt against accelerometer bias.** A tilt error
  :math:`\delta\theta \perp f_L` produces
  :math:`-[f_L]_\times\delta\theta`, which a body-frame accelerometer
  bias :math:`\zeta_a = -\hat R^{\mathsf T}[f_L]_\times\delta\theta`
  cancels exactly. Only the sum is observable. This is the failure of the
  first, unbanked synthetic truth (:ref:`sensor-fusion-reference-filter`).

Both directions become observable when :math:`f_L` changes direction
relative to the body and to LCI: banked turns, pull-ups and turbulence
(case 11 in turbulence gives a yaw RMS of 4–5° against 9–23° in calm
air). This is why the step-7 cases manoeuvre and why a synthetic truth
must bank in its turns. The barometer bias is observable through the
difference between barometric and GNSS height. Without GNSS (case 12),
the barometer measures only :math:`h + b_p` and the two cannot be
separated, so :math:`\sigma_{bp}` sets how fast height uncertainty grows.

Heading is not taken from GNSS course, because course differs from yaw by
the sideslip and wind angle (2.28° in a 10 m/s crosswind,
:ref:`sensor-fusion-validation`). The magnetometer of ``kNavBaroGnssMag19`` makes yaw
observable in straight flight, to within its bias. That measurement is a right-invariant
observation, the one place where RI's constant :math:`H` would pay off
(:ref:`sensor-fusion-filter-form`).


Replay and log contract
-----------------------

The reference filter runs on logs written by Hemerion's co-simulation
hosts. No new format is defined; the existing logs are the contract:

.. list-table::
   :header-rows: 1
   :widths: 22 22 56

   * - Log
     - Written by
     - Columns read
   * - ``gps_fixes.csv``
     - flight computer
     - ``host_time_s``, ``fix_type``, ``latitude_deg``, ``longitude_deg``,
       ``altitude_m``, ``horizontal_accuracy_m``, ``vertical_accuracy_m``;
       for GNSS velocity ``vel_north_mps``, ``vel_east_mps``,
       ``vel_down_mps``, ``speed_accuracy_mps`` (not yet written)
   * - ``imu_samples.csv``
     - flight computer
     - ``part_time_s``, ``host_time_s``, ``accel_{x,y,z}_mps2``,
       ``gyro_{x,y,z}_rad_s``
   * - ``baro_samples.csv``
     - flight computer
     - ``part_time_s``, ``host_time_s``, ``pressure_pa``, ``temperature_c``
   * - truth CSV
     - co-simulation host
     - ``time``, ``out.{lat_deg, lon_deg, alt_m}``,
       ``out.v_{north,east,down}_m_s``, ``out.{yaw,pitch,roll}_rad``
   * - ``<truth>.config``
     - co-simulation host
     - ``lat0_deg``, ``lon0_deg``, ``alt0_ft``, ``gps_latency_s``,
       ``realtime_factor``

``LogContract.h`` binds columns **by name** when a log is opened and reports
every missing column at once, so a rename on the Hemerion side fails loudly
instead of silently shifting a column. Which columns are required depends on
the configuration.

**Time base.** ``host_time_s`` is the flight computer's clock and equals
simulation time only when the host runs at a real-time factor of 1;
``part_time_s`` is the sensor's own clock; the truth log's ``time`` is
simulation time. The replay harness maps flight-computer time onto
simulation time with a fit over the IMU log, which carries both clocks. GNSS
fixes arrive late (``--gps-latency``) and are handled as delayed
measurements.

**The harness (step 6).** ``Aetherion/Estimation/Replay/`` and the
``EkfReplay`` executable (``src/Examples/EkfReplay``):

* ``Csv.h``, ``Logs.h``: the logs as typed records, columns bound by name
  through the contract; a log the configuration does not use is not
  required.
* ``TimeBase.h``: the least-squares line ``host = offset + scale * part``
  over the IMU log, with its residual statistics, so a wrong clock
  assumption shows as a residual rather than a silent offset.
* ``TruthState.h``: the truth row (geodetic position, Earth-relative NED
  velocity, ZYX Euler angles) as an LCI state at ``era(t) = w_e t``, and
  the inverse for reporting attitude errors in the local NED frame.
* ``Replay.h``: the loop. Each IMU interval is propagated with the readings
  held at the average of its two bounding samples; a measurement whose
  validity time falls inside an interval splits it -- predict to that
  time, apply, predict the remainder. Records are checked before anything
  uses them: an IMU or truth row with a time or field that is not finite
  is rejected, the truth is put in time order, a GNSS or barometer record
  without a finite time is dropped, the clock fit uses the valid IMU
  samples only, and each interval averages with the last *accepted*
  sample. Fewer than two valid IMU samples, or no valid truth, is an
  error. ``ReplaySummary`` counts every record that did not reach the
  filter and ``writeSummary`` prints the counts. (Until v0.17.4 nothing
  was checked: a repeated stamp averaged the skipped reading into the
  next interval, turning the final attitude by 0.5 rad in the audit's
  probe, and one NaN gyro sample made every later estimate NaN -- second
  audit, N06.) The clock conventions sit in one
  ``ReplayTiming`` struct, set from a survey of Hemerion's writers
  (``origin/main`` 7da6057, 2026-10-13): IMU samples on their
  ``part_time_s`` (simulation time unless the FMU's clock skew and jitter
  are on); barometer samples on their ``part_time_s``, which is the
  BMP390's SENSORTIME register and wraps every 512 s, unwrapped against
  the fit-mapped host time; a fix at its ``nominal_time_s`` -- the epoch in
  simulation time, index-based, so the GPS latency cancels in it (one
  fix period late in Hemerion 7da6057; see the first real replay below) --
  falling back to the mapped arrival
  time minus ``gps_latency_s`` if that column is absent. Epochs without a
  fix are written with empty fields and are skipped, as are fixes below
  3D in Hemerion's own ``fix_type`` enum (0 none, 1 2D, 2 3D -- not UBX's
  numbering). This is the replay reference, which may know the latency,
  while the flight filter must recover it from the arrival stamps
  (Hemerion step 10) and is judged against the reference by the golden
  vectors. Output: one row per IMU sample (estimate, truth, error in the
  filter's coordinates, NEES, sigmas), one per update (NIS), and a
  summary. When the truth log carries the sensors' drawn errors (optional
  columns, published since Hemerion be5a19a), NEES is reported per block
  -- navigation core (9), gyro bias (3), accelerometer bias (3), barometer
  bias (1) -- and over the full state; without them, over the navigation
  core only. The summary says which. The barometer-bias truth is the sum
  of everything that separates the noise-free pressure altitude from the
  geometric height (decided 2026-11-13): a *sensor term*, the drawn
  pressure bias in metres at the flight's ambient pressure,
  :math:`h_p(P + \delta p) - h_p(P) \approx -\delta p / (\rho g)`, and an
  *atmosphere term*, :math:`h_p(P) - h` with :math:`P` the plant's
  ``out.P_Pa`` and :math:`h` its ``out.alt_m``, so that
  :math:`b_p = h_p(P + \delta p) - h`. :math:`h_p` is ``pressureAltitude_m``,
  the inversion the filter applies to the reading, geopotential converted
  to geometric height, so the atmosphere term is zero to round-off on a
  standard day; on a non-standard day it is what the random walk on
  :math:`b_p` is for. Both terms are reported separately (summary,
  ``truth_bp_sensor_m`` and ``truth_bp_atmosphere_m`` in the states CSV);
  without ``out.P_Pa`` the truth is the sensor term only and the summary
  says so. On synthetic logs (2026-11-14, seeds 1--20, both conventions)
  the standard-day results are unchanged by the atmosphere term to
  3.4e-9 relative; on an ISA + 15 K day with the truth climbing 0.15 m/s
  (atmosphere term −175.85 to −176.74 m over 120 s) the barometer-bias
  ANEES is 0.99 mean (0.12 to 3.69), against 5.7e5 on every run with the
  sensor term alone. A faster climb outruns the 0.05 m/√s bias walk (one
  seed at 4.37 for 0.2 m/s), which is for step 7's tuning. The unmodelled IMU scale-factor error and misalignment are
  reported as the equivalent bias they put on the readings, beside the bias
  NEES.

Other facts of the logs the harness relies on, from the same survey: the
truth CSV is written by the host at one row per communication step (0.1 s
for the trim host, 0.01 s for the autopilot host) and is interpolated; the
IMU's ``host_time_s`` is the arrival of the whole burst, so the time-base
fit shows the step as a sawtooth residual and is a cross-check, not a
clock; unpaced (``realtime_factor`` 0) the polled barometer yields only a
few dozen conversions per 200 s; the GPS FMU encodes the plant's altitude
as both ``height`` and ``hMSL`` (no geoid on either side) and ``velD`` as
zero; the plant starts at Earth rotation angle zero at t = 0 and Hemerion
sets no epoch.

Validated on synthetic logs written in Hemerion's formats from the
manoeuvring analytic truth (``tests/Estimation/test_Replay.cpp``): the
time base is recovered to the stamping jitter, and both conventions are
consistent at the GNSS floor. Over 20 noise seeds (120 s each, second half;
the test pins seed 3) the two are indistinguishable: ANEES of the navigation
core 1.04 mean (0.44 to 2.04), NIS per dimension 0.91 to 1.13 for every
measurement, position 0.34 m RMS, tilt 0.43° mean for both (0.05 to 1.24°),
and neither convention has the lower tilt error in more than 11 of the 20
seeds. A single seed can suggest a convention preference: seed 3 gives
0.11° LI against 0.90° RI. Two things that test caught: applying a measurement "after
the IMU step that reaches it" lets a fix stamped microseconds after a
boundary wait a whole period, a mean lag of half an IMU period that at
120 m/s is a 0.6 m along-track bias rotating with the heading (ANEES 3.8
with every NIS at 1 -- the signature of a truth/measurement disagreement
rather than a filter fault); and holding the earlier IMU sample over the
interval, rather than the average, reads as a bias.

**First real replay (2026-10-14).** Hemerion 7da6057, check case 11 for
200 s at ``--rtf 1``, calm and in light-to-moderate turbulence (W20 = 8 m/s),
replayed with ``nav-baro-gnss``. As logged, the filter was ANEES ~1300 with
GNSS NIS at 1 and 17 m position RMS: the truth/measurement-disagreement
signature again. The fixes match the truth with no filter involved once
moved 0.100 s earlier (to 1 cm along-track; 17.2 m at 172 m/s without the
shift). Hemerion's flight computer stamps ``fix_count * fix_period`` with
``fix_count`` counted from 1, while the GPS FMU encodes the plant state at
the start of the co-simulation step, so ``nominal_time_s`` is one fix
period late. With the stamps corrected:

.. list-table::
   :header-rows: 1
   :widths: 22 10 12 12 14 12 12

   * - Run
     - Conv.
     - ANEES
     - NIS GNSS
     - Position RMS
     - Tilt RMS
     - Yaw RMS
   * - Case 11, calm
     - RI / LI
     - 1.76 / 0.74
     - 0.98
     - 0.44 m
     - 0.32° / 0.13°
     - 23° / 9°
   * - Case 11, turbulence
     - RI / LI
     - 1.17 / 1.31
     - 1.03
     - 0.46 m
     - 0.10° / 0.22°
     - 4.1° / 4.8°

Yaw drifting in calm trimmed flight is the expected weak observability
without a magnetometer; turbulence makes it observable. Barometer NIS is
0.11 in both runs, so the default 1 m pressure-altitude sigma is
pessimistic (step 7). The IMU stamps are consistent, but its 100 Hz
samples see the plant's specific force and rates held over each 0.1 s
communication step (best shift against truth −0.055 s in turbulence); the
manoeuvring cases of step 7 should run at a 0.01 s step.

**Known gaps.** Hemerion's GPS driver does not yet decode NAV-PVT velocity,
so ``kNavBaroGnss16`` does not bind against current GPS logs (a test asserts
this). The rocket truth log carries no attitude, and the rocket plant
publishes only Euler angles, which are singular at the 90° pitch of a
vertical launch; the rocket configuration needs a quaternion truth output.


.. _sensor-fusion-reference-filter:

Reference filter (step 6)
-------------------------

``Aetherion/Estimation/EKF.h`` is the reference filter,
``InvariantEKF<S, C, Form, Reset>``: ``predict()`` through ``ProcessModel::step<C>``,
``updateGnssPosition()``, ``updateGnssVelocity()``, ``updateBarometer()``
through the measurement models, with the covariance carried in the form
chosen by the ``Form`` template parameter (square-root by default, Joseph
available; :ref:`sensor-fusion-sqrt-covariance`), the state corrected by
``retract<C>`` and the covariance reset off unless ``Reset`` asks for it
(:ref:`sensor-fusion-covariance-reset`). A measurement the configuration does
not carry is skipped and the result says so. An update whose ``R`` is not
finite, symmetric and positive semi-definite is refused
(``UpdateResult::rejected``) and changes nothing; a singular ``R`` -- a
perfect measurement on one axis -- is still applied. (Until v0.17.4 only
the innovation covariance :math:`S = H P H^T + R` was checked, so
:math:`R = -0.5\,I` on :math:`P = I` passed and drove a posterior variance
to -1 -- second audit, N06.) The covariance lives in the
convention's error coordinates; ``covarianceFromPhysical()`` maps an
initial covariance given in physical coordinates into them, so both
conventions start equivalently. No
delayed-measurement handling: the replay harness owns time.

``tests/Estimation/test_EKF.cpp`` runs both conventions on an analytic
truth -- a level circle at 120 m/s with the bank swinging ±15° about the
coordinated value and the pitch ±8° -- with a MEMS-grade IMU, constant
biases, GNSS position and velocity at 5 Hz, barometer at 10 Hz, from a
start 5° off in heading, 1° in tilt, 20 m in position. After 240 s both
are consistent (NEES 0.9 and 0.8 of 16 degrees of freedom, NIS 1.03 of 3
and 1.08 of 1), position is at the GNSS floor (0.15 m), tilt within 0.35°,
and yaw -- weakly observable without a magnetometer -- is still coming down
(0.9° RI, 0.4° LI). The first version of that truth, an unbanked turn,
taught a lesson worth recording: with the attitude fixed relative to the
specific-force vector, every tilt error is indistinguishable from a
body-frame accelerometer bias, and the filter drifts along that direction
with NEES growing while GNSS keeps position and velocity perfect. The
check cases of step 7 bank in their turns; a synthetic truth must too.

.. _sensor-fusion-validation:

Validation plan
---------------

Consistency is judged against truth with the normalised estimation error
squared (NEES) and the normalised innovation squared (NIS)
:cite:`simon2006optimal`,

.. math::

   \mathrm{NEES} = e^{\mathsf T} P^{-1} e, \qquad
   \mathrm{NIS} = z^{\mathsf T} S^{-1} z,

with :math:`z` the innovation and :math:`S = H P H^{\mathsf T} + R` its
covariance. For a consistent filter their expectations are the error and
measurement dimensions. The error :math:`e` must be taken in the
convention's own coordinates (``x.error<C>(truth)``, as ``EKF.h`` does),
because that is what :math:`P` describes; a physical difference
:math:`p - \hat p` scored against an RI covariance is not a consistency
test. How to read these statistics, single runs against means over seeds,
is set out under :ref:`sensor-fusion-consistency`. Bias-state NEES needs
the realised bias values, which the sensor FMUs
publish as optional truth columns (Hemerion step 3); the bias errors are
additive, truth minus estimate, in both conventions, and each block is
scored against its own marginal covariance.

Tuning and observability (step 7) use the F-16 check cases with turbulence
on (in calm air every body rate on case 11 stays below one gyro count):

.. list-table::
   :header-rows: 1
   :widths: 15 85

   * - Case
     - Purpose
   * - 11
     - Baseline: position, velocity, tilt and bias consistency.
   * - 12
     - Degraded mode: no GNSS fix, barometer below its rated floor.
   * - 13.1
     - Barometer bias drift in the climb.
   * - 13.3, 13.4
     - Heading observability.

Without a magnetometer, yaw is only weakly observable in trimmed flight, so
yaw covariance growing on case 11 is expected, not a bug. Heading is
initialised from truth. It is **not** initialised or aided from GNSS course:
in a 10 m/s crosswind, course and yaw differ by 2.28°.

**Numerical form (step 7b).** The reference filter is rerun in float32, and
the covariance form (Joseph form, or UD / square-root) is chosen while truth
is still available. The choice is an input to the embedded implementation.
A UKF is run as a cross-check once the EKF is consistent.


.. _sensor-fusion-tuning:

Tuning and observability (step 7)
---------------------------------

This section records how the reference filter is tuned on Hemerion's logs,
the theory each step rests on, and what the first full batch showed
(2026-11-22). The tables with every figure, and the decisions still open,
are in step 7 of ``TODO-sensor-fusion.md``; this is the reasoning.

Procedure
^^^^^^^^^

The data are Hemerion's co-simulation logs of cases 11, 12, 13.1, 13.3 and
13.4, twenty seeds each, with MIL-F-8785C turbulence at
:math:`W_{20} = 8` m/s. A seed fixes every random draw: sensor noise,
turn-on biases and the gust sequence. Each log set is replayed by
``EkfReplay`` in both error conventions, and
``scripts/step7_replay_batch.py`` gathers the second-half statistics over
seeds. Four rules keep the result honest:

1. **A table before any change.** The logs are first replayed at default
   tuning. Every later figure is compared with that table, not with memory.
2. **Over seeds, never one realisation.** One run's time-averaged NEES is
   close to a single :math:`\chi^2` draw
   (:ref:`sensor-fusion-consistency`), so a change is judged on the mean
   over the twenty seeds.
3. **Every change on every case.** A setting that repairs one case is
   replayed on the other four, so it cannot cost them unseen.
4. **One command per table.** A tuning is the option list after ``--`` on
   the batch script's command line, and the table prints it.

Before any tuning, the measurements are checked against the truth log
directly, without the filter. A sensor's residual against truth shows its
noise level, its whiteness and its time alignment far more sharply than a
NIS does, and a fault found there is a fault in the log, not something for
:math:`Q` or :math:`R` to absorb.

What each statistic tunes
^^^^^^^^^^^^^^^^^^^^^^^^^

**NIS sets R.** The innovation covariance is
:math:`S = H P H^{\mathsf T} + R`. When a measurement arrives much faster
than the state it observes changes, :math:`H P H^{\mathsf T} \ll R` and the
mean NIS per dimension is the ratio of the actual to the assumed noise
variance. The corrected sigma is then

.. math::

   \sigma_{\text{new}} = \sigma_{\text{old}}\,
       \sqrt{\overline{\mathrm{NIS}}/m}\,, \qquad
   1\ \text{m} \times \sqrt{0.115} = 0.34\ \text{m}

for the barometer, which updates at 50 Hz. The direct check agrees: the
BMP390 samples minus the plant's static pressure and the drawn bias are
white with a standard deviation of 3.0 Pa. Height follows from pressure by
the hydrostatic relation, so

.. math::

   \sigma_h = \frac{\sigma_P}{\rho\,g}: \qquad
   0.34\ \text{m at 10 000 ft}, \qquad 0.67\ \text{m at 30 000 ft}.

A barometer sigma in metres is therefore right at one altitude only. Case
12 at 30 000 ft has a NIS of 0.45 with the 1 m default, where the cases at
10 000 ft have 0.115.

**Priors set the NEES of what is barely observed.** A state the
measurements hardly touch keeps its initial covariance. If the prior sigma
is :math:`k` times the spread the errors are really drawn from, that
block's NEES sits near :math:`1/k^2` however long the run. Accelerometer
bias x and y in trimmed flight are such states (the tilt ambiguity of
:ref:`sensor-fusion-observability`). The priors are therefore the sensor
model's turn-on sigmas, 1 mrad/s and 0.02 m/s², not round numbers above
them.

**Process noise sets the NEES of what is observed.** For a state the
measurements do reach, the steady covariance balances :math:`Q` against the
information arriving, and a NEES persistently above 1 with NIS at 1 asks
for more :math:`Q`. Nothing in this batch asked for it once the logs were
right.

**How many seeds may exceed a bound.** A bias error is one constant per
run, so its time-averaged NEES is one :math:`\chi^2_n` draw and

.. math::

   P\!\left(\chi^2_n / n > 2\right) =
   0.157\ (n = 1), \quad 0.112\ (n = 3), \quad 0.035\ (n = 9),
   \quad 0.010\ (n = 16).

Of twenty seeds a consistent filter is expected to show about three above
2 on the 1-dof barometer bias, two on each 3-dof block and fewer than one
on the 9-dof navigation core. "No seed above 2" is a fair test of the
navigation core and of the full state, and not of the small blocks.

A time-stamp offset on the IMU
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

The first table had every 13.x seed at a full-state ANEES near 5 while
each block alone read 1–3, with every NIS at 1. In the signature table of
:ref:`sensor-fusion-consistency` that is "filter and measurements agree
with each other but not with truth". The direct check found the cause: an
IMU sample stamped :math:`t` is the plant's specific force and angular
rate at :math:`t - \tau`, with :math:`\tau` one co-simulation step, 10 ms.

.. figure:: _static/sensor_fusion/step7_imu_stamp.png
   :width: 100%
   :align: center

   Left: standard deviation of the IMU samples minus the truth log's own
   specific force and body rate, against a shift added to the IMU stamp,
   normalised by its minimum (case 13.4, seed 2). The minimum is the
   sensor's white noise, and it is at −10 ms. Right: accelerometer-bias x
   error and the filter's ±3σ on the same run, replayed as written and
   with the stamps moved back 10 ms.

*Why a delay matters.* To first order, a sample taken late by
:math:`\tau` differs from the right one by :math:`\tau` times the
signal's rate of change,

.. math::

   \tilde\omega(t) - \omega(t) \approx -\tau\,\dot\omega(t), \qquad
   \tilde a(t) - a(t) \approx -\tau\,\dot a(t),

so the attitude the filter integrates lags by
:math:`\delta\theta \approx \tau\,\omega` and its velocity by
:math:`\tau\,\dot v`. In case 11 the roll rate is 0.013 rad/s rms, the lag
is 0.13 mrad, and nothing shows. In case 13.4 the closed loop drives the
roll rate to 0.30 rad/s rms, changing by 0.15 rad/s from one sample to the
next; the lag is 3 mrad (0.17°), more than the filter's tilt sigma.

*Why it becomes a bias.* A delay alone only shifts the dead-reckoned
trajectory in time and cannot bias it. The GNSS and barometer stamps are
right, though, so each update compares a current measurement with a
delayed prediction. The innovations then carry terms in
:math:`\tau\,\omega` and :math:`\tau\,\dot v` that are correlated with the
body's own motion, and the body-frame bias states, the only constants the
model offers, collect their mean. In 13.4 this is −0.052 m/s² on
accelerometer bias x with a matching 0.3° of pitch, three sigma each. The
mechanism is stated here as a reading; the evidence is the experiment.
With the stamps moved back 10 ms and nothing else changed, the three 13.x
cases return to nav ANEES 0.79–0.91 and full-state ANEES 0.82–0.90, no
seed above 1.7, and tilt RMS falls by a third to a half.

The remedy belongs in the log, as it did for the GNSS stamp: the sample
should carry its validity time. The replay is not changed;
``--imu-time-shift`` is a diagnostic whose default is zero.

Barometer-only flight at Mach 2 (case 12)
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

Case 12 has no GNSS fix for its whole 200 s, because the receiver's
velocity limit is exceeded, and the biases start at their turn-on values.
Its ANEES is in the hundreds to millions under every :math:`Q`,
:math:`R` and initial covariance tried. Three replays separate the
possible causes:

.. list-table::
   :header-rows: 1
   :widths: 46 54

   * - Replay (seed 2)
     - Result
   * - Noise-free IMU built from the truth columns, no updates
     - Position drift under 1 m in 200 s: the process model matches the
       plant.
   * - Same IMU, barometer on, default priors
     - Nav ANEES 149 (RI), 57 (LI).
   * - Same, priors 10 times tighter; 100 times tighter
     - 1.0 (RI), 4.6 (LI); 0.07, 0.08.

Consistency fails with the *size* of the error, which marks a
linearisation limit and not a wrong Jacobian. The limit can be written
down.

*What the barometer can see.* Tilt does not reach the vertical channel to
first order: a tilt error :math:`\theta` misdirects gravity sideways, by
:math:`g\,\theta`. The horizontal velocity error that follows does reach
it, because flight over a round, rotating Earth needs a centripetal
acceleration. In a local-level description the vertical acceleration
contains :math:`v^2/R` and the Coriolis term, so an along-track velocity
error :math:`\delta v` changes it by

.. math::

   \delta a_U = \kappa\,\delta v, \qquad
   \kappa = \frac{2v}{R} + 2\,\Omega\cos\varphi\,\sin\psi
   \approx \frac{2 \times 609}{6.37\times10^{6}}
   = 1.9\times10^{-4}\ \text{s}^{-1}

(the Eötvös effect; the launch-centred inertial frame carries the same
physics in its gravity term). A gyro-bias error :math:`b` therefore shows
in height through the chain

.. math::

   \theta = b\,t, \qquad
   \delta v = \tfrac12\,g\,b\,t^{2}, \qquad
   \delta a_U = \tfrac12\,\kappa\,g\,b\,t^{2}, \qquad
   \delta h = \tfrac{1}{24}\,\kappa\,g\,b\,t^{4}.

For :math:`b = 1` mrad/s this is 0.5 m at 50 s and 8 m at 100 s, against a
barometer averaged to centimetres. So at Mach 2 the barometer does observe
tilt and gyro bias, weakly, and the filter is right to use it.

*What the linearisation drops.* The same tilt shortens the vertical
component of the specific force, :math:`g\cos\theta \approx
g\,(1 - \theta^2/2)`. That term is second order and is absent from
:math:`F`:

.. math::

   \delta a_U^{(2)} = \tfrac12\,g\,\theta^{2} = \tfrac12\,g\,b^{2}t^{2},
   \qquad
   \frac{\delta a_U^{(2)}}{\delta a_U} = \frac{b}{\kappa}.

The ratio does not depend on time. The neglected term is smaller than the
signal only while the gyro-bias error is well below
:math:`\kappa \approx 2\times10^{-4}` rad/s; for an initial tilt
:math:`\theta_0` the corresponding ratio is
:math:`\theta_0 / (2\kappa t)`. Hemerion's turn-on bias is 1 mrad/s, five
times :math:`\kappa`. The filter then reads a second-order effect as
first-order information, and its tilt sigma falls while the tilt error
grows.

.. figure:: _static/sensor_fusion/step7_case12.png
   :width: 100%
   :align: center

   Left: tilt error and the filter's own 1σ on case 12, seed 2. After
   about 80 s the filter claims a tilt it does not have. Right: the
   first-order vertical acceleration the barometer can use and the
   second-order one the filter neglects, for three gyro-bias errors. They
   are equal at :math:`b = \kappa`; at the turn-on bias the neglected term
   is five times the signal.

The criterion agrees with the three replays above: priors of 2 mrad/s and
1 mrad/s fail, 0.2 mrad/s is marginal, 0.02 mrad/s is consistent. It also
says what degraded mode needs. With GNSS, the filter knows gyro bias x and
y to :math:`2\times10^{-5}` rad/s within a minute, a tenth of
:math:`\kappa`. An outage that begins after that is inside the linear
range; an outage from the first sample is not, whatever :math:`Q` and
:math:`R` are. The left-invariant filter is 10 to 1000 times less wrong
than the right-invariant one on this case (median nav ANEES 140 against
912 at default tuning), the largest difference between the conventions on
real logs so far.

Result and weakly observable states
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

With the IMU stamps corrected, two changes are proposed, in the plan's
order. Neither is the default yet.

.. list-table::
   :header-rows: 1
   :widths: 30 20 50

   * - Setting
     - Change
     - Reason
   * - Barometer sigma
     - 1 → 0.34 m
     - NIS 0.115 → 0.97–1.00; the sensor's 3.0 Pa at 10 000 ft.
   * - Gyro and accelerometer bias priors
     - 2 → 1 mrad/s, 0.05 → 0.02 m/s²
     - The sensor model's turn-on sigmas. Tilt RMS falls 30–40 %.
   * - IMU densities, bias walks, GNSS :math:`R`
     - none
     - NIS at 1.00 for position and velocity. The logged biases do not
       walk; the walks stay as an allowance for a real part.

Mean second-half ANEES over twenty seeds, right-invariant, with those
settings (left-invariant figures differ by at most 0.03 on the navigation
core):

.. list-table::
   :header-rows: 1
   :widths: 10 10 10 10 10 10 10 10 10 10

   * - Case
     - nav /9
     - b_g /3
     - b_a /3
     - b_p /1
     - full /16
     - NIS baro
     - pos [m]
     - tilt [°]
     - yaw [°]
   * - 11
     - 0.97
     - 0.77
     - 1.06
     - 1.11
     - 0.88
     - 0.97
     - 0.19
     - 0.10
     - 1.03
   * - 13.1
     - 0.88
     - 1.02
     - 1.34
     - 0.95
     - 0.99
     - 1.00
     - 0.19
     - 0.06
     - 0.71
   * - 13.3
     - 0.94
     - 0.55
     - 1.33
     - 1.16
     - 0.91
     - 0.98
     - 0.18
     - 0.08
     - 0.30
   * - 13.4
     - 0.88
     - 0.62
     - 1.08
     - 1.17
     - 0.86
     - 0.98
     - 0.18
     - 0.07
     - 0.35

Where the states are weakly observable, from the filter's own second-half
sigma against its prior:

* **Accelerometer bias x, y.** 0.019 m/s² against the 0.02 prior on case
  11: not observable in trimmed flight. 0.014–0.015 on the 13.x cases:
  still weak. Accelerometer bias z is known to 1 mm/s² everywhere.
* **Gyro bias z and yaw.** :math:`2.6\times10^{-4}` rad/s on case 11 and
  yaw RMS 1.0° (worst seed 4°); :math:`7\times10^{-5}` rad/s and 0.30–0.35°
  on 13.3 and 13.4, where the heading changes. Gyro bias x and y are known
  to :math:`2`–:math:`5\times10^{-5}` rad/s on every case with GNSS.
* **Barometer bias.** 0.15 m with GNSS; 9 m on case 12, where nothing
  separates it from height.


Closed-loop use (planned)
-------------------------

Replay shows that the filter is consistent on a fixed record of inputs. It
does not show that the vehicle stays acceptable when its controller flies on
the estimate: in replay an estimation error cannot change the trajectory
that produces the next measurement, and in flight it does. Both questions
need answering; neither answers the other.

**No commands in the navigation filter.** The gyro and accelerometer
measure the motion that every force and moment produces, control included,
so the strapdown kinematics above need no actuator commands, and stay
independent of aerodynamic derivatives and actuator models. Commands enter
only through model aiding (below), never by replacing measured specific
force with commanded acceleration.

**One filter, three drivers.** The same filter, driven by typed,
timestamped events, runs in offline replay (reproducibility, Jacobians,
NEES/NIS, regression), in closed-loop co-simulation with live sensor FMUs
(stability, transients, dropout and reacquisition, scheduling) and on the
flight computer (deadlines, numerics, fault response). Reading a CSV log is
an adapter around the filter, not part of it; ``InvariantEKF`` already has
this shape (``predict``, one ``update*`` per measurement, time owned by the
caller).

**Three times per measurement.** A measurement has a validity time
:math:`t_m`, an arrival time :math:`t_a` and is used at a control epoch
:math:`t_c`, normally :math:`t_m \le t_a \le t_c`. Applying a late GNSS fix
as if it were current is a time-alignment error, and in LCI also a frame
error through :math:`{}^{W}\!R_{E}(t)`. The replay reference may apply the
fix at :math:`t_m` because it reads the whole log; the flight filter keeps a
bounded history of state, covariance and IMU samples, corrects at
:math:`t_m` and repropagates to the present (Hemerion step 10). An estimate
handed to the controller at :math:`t_c` must never contain a measurement
that had not arrived by :math:`t_c`, and any dead-reckoning past the last
IMU sample is bounded and reported.

**Controller-facing contract.** At minimum: epoch, frame, state, covariance
(or a bounded quality figure), age, and a health mode -- *uninitialised*,
*aligning*, *nominal*, *degraded*, *invalid* -- each with defined control
behaviour. A GNSS outage leaves attitude usable while position uncertainty
grows; reacquisition can produce a large correction, which guidance must
not see as an unbounded step in its reference.

**Acceptance.** Mean error and consistency are necessary but not
sufficient. The closed-loop matrix varies initial yaw error, aerodynamic
uncertainty, wind and turbulence, GNSS dropout and delay, computation
overruns and manoeuvres, and judges tracking error, actuator activity and
saturation, transients at large corrections, estimate age and missed
deadlines, innovation consistency, and safe fallback. The two error
conventions are compared on these too, not on position RMS alone: they
differ precisely in how they behave under large corrections
(:ref:`sensor-fusion-convention-evidence`), and that is what a controller
feels.


Model-aided estimation (deferred)
---------------------------------

The navigation predictor is strapdown: IMU samples drive it, and the
6-DOF plant is not evaluated. Aetherion's differentiable plant could add
information in two ways, both deferred.

**Plant aiding as a measurement.** Keep the strapdown core and add the
plant as an optional source,

.. math::

   z_{\mathrm{model}} = h_{\mathrm{model}}(X, b, u_c, \hat\theta)
                        + \epsilon_{\mathrm{model}},
   \qquad \operatorname{Cov}(\epsilon_{\mathrm{model}}) = R_{\mathrm{model}},

for example on air-relative velocity or a slowly varying parameter.
:math:`R_{\mathrm{model}}` must cover aerodynamic, actuator and wind
uncertainty and the model's validity envelope. If the model output was
computed from an IMU sample or measurement the filter has already used, the
errors are correlated, and treating them as independent makes the
covariance overconfident: model the correlation, augment the state with
the shared uncertainty, or leave the redundant information out. The
inertial core stays common across vehicles while the aiding blocks change
with the configuration (aerodynamics and air data for the fixed wing,
variable mass and propulsion for the rocket, mode-dependent models for the
tail-sitter).

**Plant as the process model.** The state then grows beyond
:math:`(R, v, p)` to body rates, actuator or propulsion states and model
parameters. CppAD gives :math:`A_z = \partial f/\partial z` and
:math:`B_u = \partial f/\partial u_c` of the plant, but these are not the
filter's error Jacobian: that is the derivative of the *discrete perturbed
flow*, mapped back through the retraction,

.. math::

   F_d = \frac{\partial}{\partial\xi}\,
         \mathcal R^{-1}_{\Phi_h(\hat z)}\!\Big(
         \Phi_h\big(\mathcal R_{\hat z}(\xi), u_c\big)\Big)\Big|_{\xi = 0},

which differs between :math:`\hat X\Exp(\xi)` and :math:`\Exp(\xi)\hat X`
even for identical physics. Taping that map, not the continuous
:math:`A_z`, is the AD route, and it is the same consistency requirement
step 5 met for the strapdown step. Such a filter inherits every
aerodynamic, thrust, actuator and wind modelling error, so it must be
validated against a plant that is deliberately perturbed from the
filter's model, never only against itself.


Code generation
---------------

The double-precision reference filter is the specification. For the flight
computer, a host-side generator (CppADCodeGen, step 8) emits plain C for
:math:`f`, :math:`h` and their Jacobians for one configuration, together
with a header that carries the dimension, block offsets and configuration
hash. Golden vectors (recorded inputs and outputs of the reference filter,
with tolerances and the same hash) let Hemerion verify the embedded filter
by replay (step 9). Both are checked in on the Hemerion side. The
generator, the file format and a worked case study are in :doc:`codegen`.


Deferred
--------

* Magnetometer: a soft-iron block, and a magnetometer log in the log contract so
  that the replay harness can run ``kNavBaroGnssMag19``.
* Wind block; GNSS antenna lever arm.
* Second vehicle configuration (rocket, then the tail-sitter), after step 9.
  That is the earliest point at which the block scheme is shown to be
  general.
* Optical-flow measurement; fault scenarios injected from Hemerion.


References
----------

.. bibliography::
   :filter: docname in docnames
