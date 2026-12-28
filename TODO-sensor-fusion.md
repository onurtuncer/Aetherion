# Sensor fusion — Aetherion half

Drafted 2026-10-08 against `main` at `9a80aac` (v0.16.0) and Hemerion `main` at
`55a95ce`. The Hemerion half is `TODO-sensor-fusion.md` in that repo; the step
numbers below are shared between the two files so the cross-repo order is
readable from either. Brought in line with Hemerion `main` at `be5a19a`
(PR #56, its steps 1–4 closed) on 2026-11-05.

## Where things stand

- The filter is in the tree (updated 2026-11-20; the "four 15-line
  placeholders" of the 2026-10-08 draft are gone). Steps 2 and 5 are done,
  and step 6 apart from the UKF cross-check: `Blocks.h`, `Configuration.h`,
  `LogContract.h`, `SE23.h`, `LCIFrame.h`, `EstimationState.h`,
  `ProcessModel.h`, `MeasurementModels.h`, the reference filter `EKF.h`
  (`InvariantEKF<S, C>`, both conventions) and the replay harness (`Replay/`,
  `EkfReplay`). Step 8 is complete, including the 2026-12-07 re-delivery to Hemerion.
  Step 7 remains open; step 7b is partly complete (long float32 reference
  runs and shared tolerances remain). The theory is written out in
  `doc/sensor_fusion.rst` ("Filter equations").
- `vcpkg.json` lists `cppad`; CppADCodeGen is an optional host-side feature
  (`codegen`, 2026-11-13) used only by the code-generation tests and the
  step-8 generator tool `generate_ekf_c` (2026-11-20, `doc/codegen.rst`).
- Truth and environment are done: `F16Plant`, `F16Autopilot`, `TwoStageRocket`
  FMUs with steady wind, Dryden turbulence and atmosphere offsets (v0.16.0).
- Sensor models are **not** here and are not going to be. Hemerion owns all
  five (GPS, IMU, BMP390, MMC5983MA, radar altimeter) as FMUs, together with
  the drivers and arrival stamping.

## Cross-repository status (2026-12-08)

Source: [Hemerion sensor-fusion TODO, steps 9–11](https://github.com/onurtuncer/Hemerion/blob/main/TODO-sensor-fusion.md), reporting 2026-12-07 work against Aetherion `eb787c2` (PR #137).

- Step 8 hand-off complete: generated C and golden vectors re-delivered from `eb787c2` with pinned CppADCodeGen 2.5.0, configuration hash `0x9eb76d407a6991d9`. Generated C remains Hemerion-only under the existing licensing decision.
- Hemerion step 9: fixed-size, heap-free float32 square-root skeleton and one-second golden replay pass. The corrected 60 s comparison reports 0.053 sigma maximum attitude/gyro-bias differences, 0.010 sigma accel-bias difference, at most 0.007 sigma elsewhere, and 0.0203 relative covariance difference. Its long-run test gates at 0.5 sigma; covariance is reported only. Joint float32 tolerances remain open.
- Step 10: flight-computer and GNC FMU integration, delayed-measurement rewind/replay and state/update logging exist. Linux 50-seed, 200 s case-11 Monte Carlo (W20 = 8 m/s) reports velocity ANEES 3.01 and GNSS NIS 3.03/2.98, but position ANEES 14 and yaw error 12–14 degrees with about 1 degree sigma. Similar yaw inconsistency occurs in calm air. This is an unresolved consistency defect; noise inflation is not a demonstrated remedy.
- Case 12 diverged in all seeds (baro NIS 91 with an out-of-envelope barometer and no GNSS). Hemerion owns sensor validity/gating; the accepted degraded-mode test still requires a converged initial period followed by loss of GNSS. Case 13.x GNC integration and target/fault qualification remain open.

### Next acceptance work (proposed priority)

- [ ] Investigate case-11 false observability and covariance consistency: reproduce from pinned logs; distinguish reference mathematics from embedded implementation, preprocessing, timing and model mismatch; verify covariance transport after retraction and compare LI/RI without retuning.
- [ ] Add deterministic regression for any established defect and multi-seed consistency evidence, using independent-run chi-square intervals rather than treating time samples as independent. Report yaw and position in physical coordinates as well as invariant errors.
- [ ] Complete long-duration float32 reference replay and jointly agree state, covariance and innovation tolerances with Hemerion; keep hash/provenance checks.
- [ ] Complete the corrected-timestamp case-11/13.x campaign and valid-sensor degraded-mode case 12 campaign before changing replay Q/R defaults.

## Decided (2026-10-08)

- **Ownership.** Aetherion owns truth and the estimator mathematics: state
  blocks, process model, measurement models, the double-precision reference
  filter, the code generator and the consistency analysis. Hemerion owns
  everything a sensor or a target touches.
- **Dependency direction.** Aetherion never depends on Hemerion. It replays
  the logs Hemerion's co-simulation hosts write. (Aetherion is MIT, Hemerion is
  GPL-3.0: generated code may flow into Hemerion, sensor code may not flow
  back.)
- **Filter form.** Lie group EKF. The 15-state quaternion table in Hemerion's
  `modules/gnc/README.md` is superseded.
- **The generator lives here.** Hemerion receives generated plain C plus a
  configuration hash; its planned `tools/gen_ekf_jacobians.cpp` is dropped.
- **State is composed from blocks, not frozen as one vector.** Named blocks
  with fixed dimension, units, frame and process model; a vehicle
  configuration selects blocks at build time; canonical ordering with the
  navigation core first. Availability of a measurement at run time is handled
  by skipping updates, never by resizing the state.
- **First configuration: 16 error states.** Navigation core (attitude,
  velocity, position: 9), gyro bias (3), accelerometer bias (3), barometer
  bias (1). Updates: GNSS position, GNSS velocity, barometer.
- **Barometer bias.** One state, in metres of pressure altitude, random walk
  (not a constant: a temperature offset gives an error that grows with
  height, so it drifts in a climb).
- **No magnetometer block or measurement** until Hemerion's replay
  equivalence (step 9) has passed once. It has (2026-12-03), and Onur asked for
  the magnetometer on 2026-12-24: configuration `nav-baro-gnss-mag19`, hash
  `0x2a3fc7a1274420d5`, 19 error states. `nav-baro-gnss16` is unchanged.
- **Group: SE₂(3) × ℝ⁷.** The navigation core is one SE₂(3) element
  (R, v, p; 9 error states); the strapdown kinematics are group-affine on
  it (up to the gravity gradient in the LCI frame, below). Biases (gyro 3,
  accel 3, baro 1) stay Euclidean ("imperfect IEKF"). SE₂(3) reuses the
  SO(3) exp/log and Jacobians in `ODE/RKMK/Lie/`.
- **Navigation frame: launch-centred inertial (LCI).** Origin at the launch /
  take-off point, axes equal to local NED at t₀, then frozen in inertial
  space. Related to ECI by a constant rotation and translation.
  - Inertial, so no Earth-rate or Coriolis terms; the only group-affine
    violation is the gravity gradient (Schuler scale, ~1.5e-6 s⁻²),
    negligible. ECEF was rejected: the velocity row fails the group-affine
    test, residual (W R₁ − R₁ W)(v₂ + W p₂) with W = −[Ω]×. Local NED was
    rejected: it ignores Earth rate (~15°/h, not absorbable by the gyro bias
    since it rotates with attitude), Coriolis (~3.6 mg at 250 m/s) and
    gravity-direction tilt (d/R), all of which the ECI truth and an
    inertial-rate IMU contain; and it cannot carry the rocket.
  - Matches the ECI truth and the inertial IMU directly; serves the rocket
    configuration unchanged.
  - Float32-safe: positions stay ~1e5 m (ECEF/ECI magnitudes ~6.4e6 m
    resolve only ~0.5 m in float32).
  - Costs: gravity evaluated at the estimated position (WGS84 model), not
    constant; GNSS and barometer models need the time-dependent
    C_ECEF←LCI(t); heading/yaw covariance reported via rotation into the
    current local NED.

## Decided (2026-12-24)

- **One IMU rate: 250 Hz**, in both repositories, to match PX4. GNSS stays at
  10 Hz and the co-simulation step becomes 4 ms. This supersedes the 100 Hz
  of 2026-10-19 and the 2026-11-05 baseline settings. Not implemented yet:
  the baseline and golden vectors stay at 100 Hz until they are recorded
  again. See ADR-0008 and Hemerion's ADR-0001.

## Decided (2026-11-13)

- **Generated filter C is never published from this repository.**
  CppADCodeGen is dual-licensed EPL-1.0 or GPL-3.0 and makes no statement
  about the code it generates. Rather than rely on the reading that the
  output is this project's own work, generated C and headers are not
  committed here, not installed, and not part of a release. They exist
  only in build trees, including the generator's tests, and are delivered
  to Hemerion, where they are checked in under GPL-3.0-only (Hemerion's
  `TODO-sensor-fusion.md`, "Decided (2026-11-13)"). What stays here, under
  MIT: the generator source and the golden vectors, which are data.
  - The generator takes the file banner (project, copyright, SPDX
    identifier) as input instead of hard-coding one; Hemerion supplies its
    own. The banner also names the generator's commit, CppADCodeGen's
    version and the configuration hash.
  - Install rules and CI must not pick up generated sources. A check for
    that belongs with the generator tool.
  - The generator executable is not shipped. A compiled generator contains
    the header-only CppADCodeGen, so shipping one would first need a choice
    of its licence (EPL-1.0 keeps the source MIT).
- **Barometer-bias truth for NEES is the sum: sensor plus atmosphere.** The
  single barometer state absorbs everything that separates the barometer's
  pressure altitude from geometric truth. That is (1) the sensor's pressure
  offset converted to metres, h_p(P + dp) − h_p(P), and (2) the day's
  atmosphere, h_p(P) − h with P the plant's true ambient pressure
  (`out.P_Pa`). The random-walk model was chosen for exactly that second
  term (see "Barometer bias" above). Judging the state against the sensor
  term alone would report a definition mismatch as inconsistency: on the
  +20 K hot day, about −193 m against +5 m. The replay reports both terms
  separately as diagnostics. The pressure altitude is converted to
  geometric height, as `MeasurementModels.h` does.

## Still open

- [x] **Error convention and covariance form.** Keep both conventions;
      square-root covariance is the default (2026-12-03). Historical evidence: step 5 takes it as a template parameter. Evidence so
      far: `scripts/iekf_convention_mc.py` (NumPy Monte Carlo, paired LI/RI
      runs; results in `doc/sensor_fusion.rst`, 2026-10-08): equivalent in
      normal operation; RI clearly better under large corrections (45° and
      120° initial heading error, and at the onset of heading
      observability, where LI becomes overconfident); RI fails in float32
      with a Joseph-form covariance (every run), LI unaffected. Next:
      covariance reset after updates in both (done 2026-12-27, see below); initial-heading
      sweep (5–20°) for LI (still open). Done 2026-12-03
      (`scripts/iekf_sqrt_f32.py`, `doc/sensor_fusion.rst`): RI with a
      float32 square-root covariance works in every scenario and beats LI
      under large heading error and on the Scenario 17 rocket ascent (ANEES
      15.3 against 319, 20 seeds); LI still wins in long straight flight far
      from the origin. Decision: keep the convention a template parameter,
      rocket default RI + square-root covariance. Implemented the same day: the
      covariance form is in the configuration descriptor
      (`covariance=square-root`; hash changed, golden vectors regenerated) and
      `InvariantEKF<S, C, Form>` carries both forms (`CovarianceForm`,
      default square-root; `test_CovarianceForm.cpp`: the forms agree to
      1e-8 for LI; for RI, whose P has condition number ~1e13, Joseph itself
      is off by ~3 % in the smallest eigenvalue even in double). The C++
      filter also runs in float32 (`InvariantEKF<float, ...>`): RI with the
      square-root form stays finite and positive definite over the 15 s test
      and tracks the truth, RI with Joseph ends with a covariance that is
      not positive definite (reported, not asserted); LI is fine in both
      forms. Hemerion's skeleton (PR Hemerion#78) implements the same form
      with a different algorithm (QR time update, Potter updates) and agrees
      with the 1 s golden vectors to 1e-13 in double. **Found by the
      60 s replay and fixed (2026-12-03):** the reference's square-root
      covariance and the Joseph form disagreed on the weakly observable
      accel-bias z variance by up to 2x. A 128-bit Joseph shadow recursion on
      the same Phi, Qd, H, R showed the square-root form was wrong: its update
      matched quad to 1e-14, but `psdFactor` (pivoted LDLT) factorised Qd
      without scaling, so elimination roundoff proportional to the largest
      entries swamped and clamped away the small variances (1e-7 to 6e-5
      relative error per predict on the attitude/velocity/position diagonals).
      Fix: Jacobi equilibration (D = diag sqrt(M_ii)) before the LDLT. After it
      the 60 s accel-bias-z variance is 6.566e-7 against quad 6.567e-7 (was
      1.06e-6), the 1 s golden vectors were regenerated, and Hemerion's
      float32 skeleton deviates from the 60 s reference by 2 % in covariance
      (was 48 %). **That fix was incomplete (found 2026-12-04, CI of PR
      #137):** `Eigen::LDLT` is not rank-revealing, and Qd = G Qc G^T dt has
      rank 13 of 16. On the RI Qd it took a 3e-16 pivot while unit pivots
      remained, the next pivot came out -4.1, the clamp dropped it, and the
      factor rebuilt Qd's position block up to 4x wrong (154 of 1500
      predicts). Against a __float128 Joseph recursion the square-root P was
      off by 7e-5 (15 s) and 2.6e-3 (60 s); the RI form check and the
      generated-C golden replay failed on every CI platform. Fix:
      `psdFactor` is now a pivoted Cholesky with complete diagonal pivoting
      and a rank cutoff (LAPACK pstrf), after the equilibration: 3.4e-13
      (15 s) and 5.0e-12 (60 s) from quad, Joseph 6.0e-11 and 3.1e-9. Both
      conventions now share the `test_CovarianceForm.cpp` limits (1e-8 on
      P), golden vectors regenerated again; on the new 60 s run the
      accel-bias-z variance is 6.476091e-7 in square-root, Joseph and quad
      alike (different trajectory, so not comparable with the numbers
      above). **Done 2026-12-07:** Hemerion reran its float32 skeleton against the new
      60 s reference; covariance difference 2.03% (see cross-repo status). The long float32 C++ run (the ascent, 200 s) is done 2026-12-27
      (`RocketAscentEkf`): fine for LI with a float32 covariance, not for RI, and not for a float32 state in
      either convention.
      The 2026-10-13 "evidence" from the C++ filter on synthetic logs (RI
      0.9° tilt RMS against LI 0.11°, `test_Replay.cpp`) is **retracted**
      (2026-10-14): it was one noise seed. Over seeds 1–20 (float64, Joseph
      form, 5° yaw / 30 m sigmas, 2–5 km from the LCI origin) the two
      conventions are indistinguishable: tilt RMS 0.43° mean for both
      (RI 0.11–1.01°, LI 0.05–1.24°), neither better in more than 11 of 20
      seeds, ANEES and NIS identical to the second digit. Lesson for the
      sweep below: compare conventions over seeds, never on one realisation.
      The sweep over initial sigma × distance from the origin is still worth
      running, but there is no float64 effect to explain yet.
      When decided, update the
      `error=` line of the configuration descriptor and the pinned hash
      (currently provisional `right-invariant`). Trade-off is written up in
      `doc/sensor_fusion.rst`: LI gives constant GNSS position/velocity
      Jacobians and constant bias coupling (−I), and avoids the [p̂]× terms
      (‖p̂‖ up to ~1e5 m in LCI); RI gives constant navigation error dynamics
      and a constant magnetometer Jacobian, but bias coupling −Ad_X̂.
      **Correction (2026-12-27, ADR-0009, `scripts/iekf_reset_mc.py`):** the
      ANEES 319 of LI on the ascent, and its large-heading figures, came from
      the second-order Φ on a truth that jumps in attitude in one step, not
      from the convention. With an exact Φ: 15.4 (LI) / 15.3 (RI). The
      covariance reset is implemented (`CovarianceReset`, off by default,
      hashes unchanged) and makes the two conventions one filter.
- [x] **Switch the default to left-invariant with covariance reset**
      (ADR-0009, accepted 2026-12-28; hash `0x60a772da6d2f6872`). Before it: exact rotational block in the LI Φ
      (done 2026-12-27, `leftInvariantTransition()`);
      the ascent in the C++ filter with continuous attitude (done 2026-12-27,
      `RocketAscentEkf`, `doc/examples/rocket_ascent_ekf.rst`); the reset in the
      generator and golden vectors (done 2026-12-28, `--reset full`); regeneration in Hemerion (its PR #101,
      2026-12-28; its Monte Carlo is still to be flown again).
- [x] **Relinearised GNSS update** (ADR-0010, 2026-12-28; hash `0x6492fbd0440d464d`, with a magnetometer
      `0x1e66518a95f456f1`). Two Gauss-Newton passes bring the 60 s outage on the rocket from a mean NEES of 45 to
      18.7, and a start with 45° of heading sigma on the aircraft from 74.9 to 18.4. In the default filter, the
      generator, the golden vectors and Hemerion.
- [x] **Rates.** Decided by Hemerion (its step 4, 2026-10-19, Hemerion
      `main` be5a19a): **IMU 100 Hz, GNSS 10 Hz**, barometer at its programmed
      ODR; the READMEs moved to the examples, not the other way round. The
      FMUs zero-order-hold the plant between communication points, so an IMU
      faster than 1/step only repeats held truth with fresh noise. Noise is
      specified as densities, 5e-3 m/s²/√Hz and 2e-4 rad/s/√Hz (the 100 Hz
      per-sample defaults 0.05 m/s² and 0.002 rad/s); tune Q in continuous
      time against those. A 400–500 Hz target rate needs sub-step emission in
      the FMUs first and is a later step.

## Baseline (2026-11-05)

Initial baseline for step 7 and every later comparison: **IMU 100 Hz, GNSS
10 Hz, co-simulation step 0.01 s** (`--step 0.01`; the GPS stays at 10 Hz
through `--gps-period 0.1`). At that step the IMU is exactly one sample per
step from that step's plant state, which removes the 0.055 s hold lag the
replay measured at the 0.1 s step. Runs at other settings are not compared
against it.

**Plant build.** The baseline runs against one plant build, made 2026-11-05
from a clean checkout of `main` at
`49e75b814534e6d58c9216a52df2fb7151dfd2f9` (v0.18.2) and installed to
`D:/dev/aetherion-install-0.18.2` (`BUILDINFO.txt` there repeats this). Point
Hemerion's `AETHERION_ROOT` at that prefix; its
`aetherion_plant_version.cmake` reads 0.18.2 from the install.

- Configure: Ninja, `CMAKE_BUILD_TYPE=Release`, C++23 (no extensions),
  vcpkg toolchain, triplet `x64-windows-static-md`, `AETHERION_BUILD_FMUS=ON`,
  `AETHERION_INSTALL=ON`, `AETHERION_BUILD_{TESTS,EXAMPLES,SIMULATION}=OFF`,
  `FMU4CPP_MSVC_STATIC_CRT=ON`. Release flags `/O2 /Ob2 /DNDEBUG`; the FMU
  target adds `/utf-8 /bigobj`.
- Toolchain: MSVC 19.50.35728 x64, CMake 4.4.3, Ninja; vcpkg baseline
  `00d899c4`, cppad 20250000.3#2.
- `F16Plant.fmu` SHA-256
  `f11235a1af0b5d4e1313e9903c5375f02e35960b5bb1a82615fb6bfc3f5a96ed`
  (FMI 2.0, `version="0.18.2"`, guid 10750628031577592617). The hash names
  this file only: `modelDescription.xml` carries the generation time, so a
  rebuild of the same commit differs; the commit and settings name the build.
- [ ] Noticed in passing: the archive's `binaries/win64/` also carries
      `Aetherion.lib` (26 MB) and `cppad_lib.lib` beside `F16Plant_fmi2.dll`.
      Static libraries are not needed at run time; `generateFMU()`'s
      `_bundle_link_libraries` should skip them.

## To do, in order

### Step 2 — Block scheme and log contract (shared; this repo is the source of truth)

- [x] Block library: `Aetherion/Estimation/Blocks.h` (`kBlockLibrary`:
      name, dimension, units, frame, process model, canonical rank; nav core
      in right-invariant tangent order phi, nu, rho).
- [x] Vehicle configuration and hash: `Aetherion/Estimation/Configuration.h`.
      Hash is FNV-1a 64 over a canonical text descriptor that also names
      group, error convention and frame. First configuration
      `kNavBaroGnss16`, hash `0x9eb76d407a6991d9` (was `0x1e59a990edd19e83`
      until 2026-12-03, when the `covariance=` line was added), pinned in
      `tests/Estimation/test_Configuration.cpp`.
- [x] Measurement → block dependencies (`kMeasurementLibrary`);
      `Configuration::valid()` rejects a measurement without its blocks.
- [x] Log contract: `Aetherion/Estimation/LogContract.h`. Columns bound by
      name, all missing ones reported at once; required columns depend on
      the configuration. Tested against the header lines Hemerion `c4a3178`
      writes.
- [x] **Hemerion: log GNSS velocity.** Done in Hemerion be5a19a (PR #56,
      2026-10-19): `GpsFix` carries velN/E/D, `sAcc` and a validity flag, and
      `gps_fixes.csv` appends `vel_north_mps`, `vel_east_mps`,
      `vel_down_mps`, `speed_accuracy_mps`; velD is truth plus its own noise
      (it was a hard-coded 0). `kNavBaroGnss16` binds and has been replayed
      (GNSS velocity NIS 1.004). Caveat: `sAcc` comes from a speed/course
      error model, ~1.7 m/s at F-16 speeds, so the velocity update is weak;
      a per-axis Doppler model is open on Hemerion's side.
- [x] **Hemerion: GPS altitude datum.** Done in be5a19a: `altitude_m` is
      documented as ellipsoidal from UBX (`height`), MSL from NMEA. Comments
      only; the measurement model's ellipsoidal assumption holds.
- [x] **Hemerion: rocket truth log has no attitude.** Done in be5a19a:
      `rocket_truth.csv` logs ZYX Euler angles. The quaternion truth output
      needed for a vertical launch is still on this side (Things to check).

### Step 5 — Process and measurement models

- [x] `EstimationState.h` and `ProcessModel.h` (2026-10-13), plus `SE23.h`
      (group: compose, inverse, Exp, Log, Adjoint; SO(3) `Log_R` and
      `LeftJacobianInverse` added to `ODE/RKMK/Lie/SO3.h`) and `LCIFrame.h`
      (origin from geodetic + ERA, ECI↔LCI, WGS-84 J2 gravity, central-term
      gradient). Scalar-templated; `tests/Estimation/test_ProcessModel.cpp`
      tapes the full step with `CppAD::AD<double>` through Eigen
      (`cppad/example/cppad_eigen.hpp`) and matches finite differences to
      1e-9 — the first Eigen+CppAD use in the tree, so the step-8 risk is
      retired early.
- [x] **Error convention as a template parameter**: `ErrorConvention` in
      `Blocks.h`; `retract<C>`/`error<C>`, `errorJacobians<C>`/`step<C>`.
      `Configuration::descriptor()`/`hash()` take the convention; the
      pinned hash is the right-invariant default, LI hashes differently.
- [x] Trapezoidal F. Verified as a convergence order, not a tolerance:
      ‖Φ − Φ_fd‖ falls 7.9× (RI) / 7.4× (LI) per halving of dt; with a
      start-of-step F the RI ratio is 4.00 (first order), 50–150× worse at
      the same dt. The check also found that the nonlinear step must rotate
      the velocity increment by the **mid-step** attitude R Exp(ω dt/2): with
      the start-of-step attitude (as in the prototype) its linearisation has
      no ∂v/∂b_g term, the residual ratio is 2, and Φ is inconsistent with
      the state propagation at first order.
- [x] `MeasurementModels.h` (2026-10-13), against what Hemerion's drivers
      decode: GNSS position from NAV-PVT lat/lon/ellipsoidal height, GNSS
      velocity NED + transport term ω⊕×r, both through the ERA at the fix's
      time (`LCIFrame::earthRotationAngle`); barometer = `pressureAltitude_m`
      (exact inverse of `US1976Atmosphere`) against
      `GeometricAltitude_m(p)` + bias. Innovation, H and R per convention;
      H checked by finite differences and (barometer) CppAD. Note for the
      replay harness: `ECEFToGeodeticWGS84` is declared as a template but
      defined in a `.cpp` for `double` only — fine for logs, not for h(x).
- [x] No antenna lever arm; stated in the header of `MeasurementModels.h`
      together with the time-base assumption (fixes are on simulation time
      when they reach the models).

### Step 6 — Reference filter and replay harness

- [x] `EKF.h` (2026-10-13): `InvariantEKF<S, C>`, Joseph form, dynamic
      Eigen, skipped updates for measurements the configuration lacks,
      NEES/NIS, `covarianceFromPhysical()`. Validated in both conventions on
      an analytic manoeuvring truth (`tests/Estimation/test_EKF.cpp`): NEES
      0.9/0.8, NIS at 1, position at the GNSS floor. Two lessons: (1) an
      unbanked constant-rate turn makes every tilt error indistinguishable
      from a body accelerometer bias — the filter drifted along that
      direction with NEES growing while GNSS held position; any synthetic
      truth for step 7 must bank and pitch; (2) sample the IMU at mid-step
      when generating from an analytic truth, or the ZOH mismatch looks like
      a bias. Yaw from a 5° start is still ~0.5–1° after 240 s: weakly
      observable, as expected without a magnetometer.
- [x] Replay harness (2026-10-13): `Aetherion/Estimation/Replay/{Csv,Logs,
      TimeBase,TruthState,Replay}.h` and the `EkfReplay` executable
      (`--logs <dir> --truth <csv> [--convention ri|li] [--config
      nav-baro-gnss|nav-baro-gnss16]`). Validated on synthetic logs in
      Hemerion's formats (`tests/Estimation/test_Replay.cpp`): over seeds
      1–20, ANEES 1.04 mean (0.44–2.04), NIS 0.91–1.13, position 0.34 m,
      both conventions; the test's bounds hold on every seed (checked
      2026-10-14, closing the "e2e bounds to verify" note). **Not yet run on real Hemerion
      logs** — none exist on this machine; generating a set needs the
      Hemerion co-sim example built against the Aetherion FMUs. (GNSS
      velocity is logged since Hemerion be5a19a; `--config nav-baro-gnss16`
      binds on logs written after it.)
- [x] Time base. Surveyed Hemerion's writers at `origin/main` 7da6057
      (2026-10-13; the local clone was 193 commits behind): IMU
      `part_time_s` is simulation time unless `--sensor-clock` skew/jitter
      is on; the GPS log's `nominal_time_s` = `fix_count * fix_period` is
      meant as the fix's epoch in simulation time with the latency
      cancelled (it is one period late as of 7da6057, see the real replay
      below); the
      BMP390 `part_time_s` wraps every 512 s; `host_time_s` is burst
      arrival on the flight computer's clock and, unpaced, bears no fixed
      relation to simulation time. So the harness times IMU and baro on
      their part clocks (baro unwrapped), fixes on `nominal_time_s`, and
      keeps the least-squares `host = offset + scale * part` fit
      (`TimeBase.h`) as a cross-check and fallback with its residual
      reported. `fix_type` is Hemerion's enum (0/1/2 = none/2D/3D), not
      UBX's; epochs without a fix are rows of empty fields. All of this is
      in `LogContract.h` now.
- [x] Delayed measurements: the replay reference applies a fix at its
      validity time, splitting the IMU interval exactly (`Replay.h`; the
      "apply at the next IMU step" shortcut cost 0.6 m at 120 m/s).
      Recovering the latency from arrival stamps is the flight filter's
      job (Hemerion step 10) and is judged against this reference by the
      golden vectors.
- [x] **Replay a real Hemerion log set** (2026-10-14, Hemerion `origin/main`
      7da6057, `examples-native` built with MSVC, F16Plant.fmu from this
      repo; case 11 calm and `--seed 11 --turbulence 8 --turbulence-seed 1`,
      both `--rtf 1`, 200 s; `EkfReplay --config nav-baro-gnss`). Run
      `f16_flight_computer --quiet-ms 10000` first, then `f16_trim_cosim`,
      from the same directory with `SHELL=bash` (ecos' FMU unzipper).
      **Found: Hemerion's `nominal_time_s` is one fix period late.** The
      flight computer increments `fix_count` before stamping
      `fix_count * fix_period_s` (`f16_flight_computer.cpp:811-820`, same in
      `rocket_gps_ecos/flight_computer_main.cpp:767-776`), but the GPS FMU
      encodes the plant state at the *start* of the co-sim step: fix 1,
      stamped 0.1 s, is the t = 0 position. Against truth without the filter,
      the fixes match at −0.100 s to 1 cm along-track and are 17.2 m behind
      at zero shift. As logged: ANEES ~1300 with GNSS NIS at 1 (the
      truth/measurement-disagreement signature) and 17 m position RMS. With
      the stamps moved back 0.1 s: ANEES 1.76 RI / 0.74 LI (calm), 1.17 /
      1.31 (turbulence), GNSS NIS 0.98 / 1.03, position 0.44 m. **Fixed on
      the Hemerion side** in be5a19a (2026-10-19): both flight computers
      stamp `(fix_index − 1) × period`, the validity time; replayed as
      written, without correction, case 11 gives ANEES 1.28 RI / 0.75 LI and
      position 0.40 m (`nav-baro-gnss16`). Logs written before be5a19a still
      need the −0.1 s.
      Other findings: the IMU stamps are consistent, but its samples in
      (t, t + 0.1] see the plant input held from t (best shift −0.055 s
      in turbulence: a co-sim step artefact, not a stamp bug; use
      `--step 0.01` for manoeuvring cases); the first co-sim step yields no
      IMU samples (part time starts at 0.11 s); baro NIS is 0.11, so the
      default 1 m baro sigma is pessimistic (step 7); yaw drifts 23° RI /
      9° LI in calm trim (expected without a magnetometer) and holds at
      4–5° in turbulence; the host-clock fit residual is 62 ms rms, 302 ms
      max, not the expected 0.01 s sawtooth. That fit is only the
      cross-check, but the burst timing is worth a look before Hemerion
      step 10 relies on arrival stamps.
- [x] NEES and NIS against truth, in the filter's own coordinates. NEES is
      over the navigation core only; the summary says so.
- [x] **Hemerion: publish the realized error states** (its step 3). Done in
      be5a19a: the IMU FMU publishes 18 drawn terms (accel/gyro bias, which
      walk, scale error and misalignment), the BMP390 `pressure_bias_pa` and
      `temperature_bias_c` (in pascals; the conversion to metres of pressure
      altitude is on this side), logged every step as truth columns under
      the names in Hemerion's `drawn_error_variables()`. Hemerion's check:
      the filter's baro-bias estimate +5.05 ± 0.23 m against the drawn
      −44.7 Pa (+5.04 m).
- [x] Extend NEES to the bias blocks using those columns (2026-11-13,
      branch `feat/nees-bias-blocks`). The harness binds the drawn-error
      truth columns and the plant's `out.P_Pa`/`out.T_K` as **optional**
      groups (`LogContract::OptionalTruth`, a sibling of `Truth` so Hemerion's
      `check_log_contract.py` does not read them as required; never in
      `requiredColumns()`): a
      log without them replays as before, NEES over the nav core only, and
      the summary says which NEES it reports. With them: NEES per block (nav
      core 9, gyro bias 3, accel bias 3, baro bias 1) and over all 16 states,
      each block against its own marginal of P, in the filter's coordinates
      (bias errors are additive, truth − estimate, in both conventions), in
      the summary (second-half ANEES/dim) and per step (`nees_gyro_bias`,
      `nees_accel_bias`, `nees_baro_bias`, `nees_full`, the truth biases and
      the leak appended to the states CSV; an unsupported cell is empty,
      never NaN, for Hemerion's finite-output check). Conventions checked
      by reading Hemerion's models (`imu_noise_model.h`,
      `bmp390_measurement_model.h`, the `f16_trim_ecos` connections): each
      IMU axis reads scale·((I + skew m)·truth) + bias in the plant's body
      axes (x nose, no mounting rotation; gyro truth is `out.p_rad_s`, the
      body rate wrt ECI), so the drawn bias is the filter's bias state with
      the same sign and frame (w = w̃ − b_g); `scale_error` is scale − 1. The
      BMP390 reads ambient pressure (`out.P_Pa`) + `pressure_bias_pa`; the
      temperature bias shifts only the reported temperature. Baro truth in
      metres is h_p(P + δp) − h_p(P) through the filter's own inversion,
      equal to −δp/(ρg) at the flight's P, T to 0.1 % (tested); Hemerion's
      −44.7 Pa at case 11 is +5.04 m (tested; +5.047 m in the smoke run).
      Scale error and misalignment stay unmodelled; their equivalent bias
      (M − I)M⁻¹(y − b), M = diag(1 + s)(I + skew m), is reported per step
      and in the summary (rms, max, and the bias NEES with it added to the
      truth), so a bias NEES above 1 can be attributed. Synthetic logs
      (`test_Replay.cpp`: biases drawn per seed from the filter's prior and
      walking at its densities, a constant pressure bias in Pa, every drawn
      column logged; 120 s; the test runs seeds 1–20 in both conventions,
      44 s on MSVC Release): mean ANEES RI nav 1.25, gyro bias 1.71, accel
      bias 1.21, baro bias 0.70, full 1.30; LI 1.05, 1.05, 1.13, 0.70, 1.09.
      Baro below 1 by design (constant drawn bias, walking state). Worst
      seeds: gyro 7.0 (RI, seed 17, nav 2.6 on the same seed), accel 5.8
      (LI, seed 6). The test fails on a flipped IMU-bias sign (126 failed
      assertions, block NEES 1e4–1e6) and on a wrong-signed pressure
      conversion (baro ANEES ~400, 38 of 40 runs); both reverted. **Smoke
      reading, not a result:** Hemerion's Windows run
      `build/integration-case11-pinned` (seed 11, 20 s, calm),
      `--config nav-baro-gnss16`: second-half ANEES RI/LI nav 0.45/0.44,
      gyro bias 0.34/0.31, accel bias 0.18/0.17, baro bias 1.33/1.34, full
      0.48/0.48; accel z bias −0.037 ± 0.013 against drawn −0.039 m/s² (x, y
      and gyro z barely move from their priors in 20 s of calm trim); baro
      bias +5.37 ± 0.26 m against +5.05 m — a Windows log, whose barometer
      is starved (122 updates in 20 s, NIS 0.11), which is why step-7 logs
      come from Linux. Scale and misalignment were zero in that run
      (Hemerion's defaults), so the leak is zero; the truth atmosphere
      offset h_p(P) − altitude is 0 (standard day). Noted for step 7, not a
      convention claim: on these seeds RI's gyro-bias ANEES (1.71) is above
      LI's (1.05).
- [x] Baro-bias truth = sensor + atmosphere (2026-11-13, maintainer
      decision; implemented 2026-11-14 on `feat/nees-bias-blocks`). The
      single baro state absorbs everything between the barometer's pressure
      altitude and geometric truth, so its NEES truth is
      `BiasTruth::baroBiasTruth_m` = sensor term h_p(P + δp) − h_p(P)
      (`baroSensorTerm_m`) + atmosphere term h_p(P) − h (`baroAtmosphereTerm_m`)
      = h_p(P + δp) − h, with P the plant's `out.P_Pa` and h its `out.alt_m`;
      before, the truth was the sensor term only and the atmosphere offset a
      side note. h_p is `pressureAltitude_m`, the filter's own inversion
      including geopotential → geometric; it inverts the plant's standard
      atmosphere to < 1e-9 relative at 0–84 km (tested per layer), and the
      atmosphere term of the standard-day synthetic logs is < 1e-6 m on every
      row (the truth log's 12 digits). The term is interpolated per row, not
      through an interpolated P. Without `out.P_Pa` the truth falls back to
      the sensor term (standard atmosphere for P) and the summary line
      "baro-bias truth: …" says which. Both terms are diagnostics: summary
      end-of-run line and `truth_bp_sensor_m`, `truth_bp_atmosphere_m`
      appended to the states CSV (empty, never NaN, when unavailable);
      `truth_bp` is now the sum. No change to `LogContract.h`, the blocks or
      the hash. Standard day, seeds 1–20, both conventions: every per-block
      ANEES and the final baro estimate unchanged to 3.4e-9 relative
      (7.3e-10 absolute). New test, non-standard day: ISA + 15 K, the
      synthetic truth climbing 0.15 m/s (`SyntheticTruth::climbRate`, default
      0), atmosphere term −175.85 → −176.74 m over 120 s; seeds 1–20, baro
      ANEES RI 0.99 mean (0.12–3.69), LI 0.99 (0.13–3.69), nav 1.29/1.09,
      full 1.33/1.12, within the standard-day bounds. With the sum reverted
      to the sensor term the same test fails: baro ANEES 5.7e5 on all 40
      runs, 82 failed assertions. **For step 7:** the 0.05 m/√s walk lags a
      drifting atmosphere term — at a 0.2 m/s climb (−0.010 m/s of drift)
      one seed reaches 4.37 (bound 4), at 1 m/s the mean is about 14 — so a
      climbing non-standard-day flight needs a larger baro walk than these
      tests use, or a height-proportional model. A tuning question, not
      settled here.
- [ ] UKF as a cross-check, after the EKF is consistent.

### Step 7 — Tuning and observability

Run on the cases Hemerion's TODO already names, with turbulence on (calm air
leaves every body rate below one gyro count on case 11).

Decided 2026-11-13: the tuning logs are written on **Linux**, at the
baseline settings, against the pinned plant build. On Windows the polled
BMP390 is starved (101–122 barometer updates in 20 s of case 11, against
999 on Linux), its log differs from run to run at the same seed, and
`host_time_s` runs 1.16–1.24× simulation time; GPS and IMU values are
reproducible there (Hemerion `TODO-sensor-fusion.md`, "Decided
(2026-11-13)").

**First Linux batch (2026-11-14), the starting point for tuning.**
- Source: Hemerion's `step7-log-batch.yml`,
  [run 43482563098](https://github.com/onurtuncer/Hemerion/actions/runs/43482563098)
  (Hemerion `3b85d6f`, plant 0.18.2 `49e75b8`, ubuntu runner).
- Run: case 11, W20 8 m/s, seeds 1–20 with turbulence seed = seed, 200 s,
  IMU 100 Hz / GNSS 10 Hz / step 0.01 s. All 20 seeds passed every check:
  2000 GNSS position and 2000 velocity updates, 9998–9999 barometer updates.
- Replay: `EkfReplay --config nav-baro-gnss16` from `feat/nees-bias-blocks`
  (`fea6876`, MSVC Release), with per-block NEES against the drawn errors
  and baro truth = sensor + atmosphere.

Second-half ANEES (/dim), mean ± sd over the 20 seeds, default tuning:

| Block | RI | LI |
|---|---|---|
| Nav core (9) | 0.83 ± 0.19 | 0.75 ± 0.11 |
| Gyro bias (3) | 0.71 ± 0.42 | 0.71 ± 0.39 |
| Accel bias (3) | 0.68 ± 0.59 | 0.46 ± 0.41 |
| Baro bias (1) | 0.51 ± 0.22 | 0.51 ± 0.22 |
| Full (16) | 0.78 ± 0.18 | 0.73 ± 0.14 |

Other second-half figures:
- NIS/dim: GNSS position 1.00 ± 0.02, GNSS velocity 1.00 ± 0.04,
  barometer 0.114 ± 0.003.
- RMS: position 0.43 m and velocity 0.084 m/s, both conventions; tilt
  0.16° RI / 0.13° LI; yaw 2.08° RI / 2.18° LI (up to 4.4°).

Reading:
- Consistent and conservative everywhere; no block is overconfident.
- First changes for step 7: the barometer measurement sigma (NIS 0.114
  says about 0.34 m, not 1 m), then the baro-bias walk and the accel-bias
  prior.
- Neither convention is better here: LI is tighter on tilt and nav ANEES,
  RI has the lower yaw RMS on 11 of 20 seeds. Evidence for "Still open",
  not a decision.
- Open from the non-standard-day test (step 6): the 0.05 m/√s baro walk
  tracks only ~0.01 m/s of atmosphere-term change, so a climb on a
  non-standard day needs a larger walk or a height-scaled model.
- Note for Hemerion step 10: on the CI runner, too, host time fits
  1.30 × part time with a 307 ms rms residual (seed 1), so arrival stamps
  are not usable as a clock there either.

**All five cases, 20 seeds each (2026-11-22). Not settled: three decisions
are open, listed at the end.**
- Source: Hemerion's 2026-11-19 batch (runs 44517640931, 44530268940,
  44532755317, 44534486143, 44535799287, 44537264437; Hemerion `85d3052` /
  `1927309`, plant 0.18.2 `49e75b8`, Doppler GNSS velocity, W20 8 m/s).
  Flown before Hemerion #76, so the barometer phase is not bit-reproducible.
  Copied to `C:\Users\otunc\step7-logs\2026-11-19\case<c>\seed-<n>`; the
  tables' per-run CSVs are in `_tables` there.
- Replay: `EkfReplay` from `main` `feba806` plus the uncommitted working tree
  of branch `feat/step7-tuning` (MSVC Release), which adds the tuning options,
  `--imu-time-shift`, `--csv off` and the ANEES of the nav core's three parts.
  Default tuning reproduces the pinned 0.18.2 figures digit for digit (case
  11 seed 5: nav ANEES 0.813587).
- Command for every table, with the options named above it appended after
  `--`: `python scripts/step7_replay_batch.py --exe <EkfReplay> --root <logs>
  --out <dir> --label <name> -- <options>`.
- Figures are second-half means over seeds (medians for case 12 and for the
  RMS columns); "nav > 2" counts seeds, with the worst seed in brackets.

*Table A, logs as written, default tuning (no options). The new starting point.*

| Case | Conv | nav /9 | att /3 | vel /3 | pos /3 | b_g /3 | b_a /3 | b_p /1 | full /16 | nav > 2 (max) | NIS pos | NIS vel | NIS baro | pos m | vel m/s | tilt ° | yaw ° |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| 11 | RI | 0.89 | 0.80 | 0.66 | 0.70 | 0.77 | 0.83 | 0.86 | 0.83 | 1 (2.04) | 1.00 | 1.00 | 0.114 | 0.192 | 0.0219 | 0.144 | 1.11 |
| 11 | LI | 0.79 | 0.51 | 0.96 | 0.90 | 0.74 | 0.52 | 0.86 | 0.76 | 0 (1.62) | 1.00 | 1.00 | 0.114 | 0.192 | 0.0219 | 0.129 | 1.24 |
| 12 | RI | 912 | 776 | 387 | 399 | 28.8 | 7.23 | 0.0071 | 6.3e4 | 20 (1.7e8) | — | — | 0.452 | 4590 | 55.6 | 2.78 | 20.5 |
| 12 | LI | 140 | 3.04 | 54.9 | 153 | 2.79 | 1.83 | 0.0020 | 1.8e3 | 20 (903) | — | — | 0.446 | 1820 | 25.1 | 1.04 | 7.24 |
| 13.1 | RI | 1.22 | 1.24 | 1.11 | 0.72 | 1.00 | 1.06 | 0.76 | 4.74 | 0 (1.64) | 0.99 | 1.01 | 0.117 | 0.186 | 0.0308 | 0.135 | 0.763 |
| 13.1 | LI | 1.21 | 1.21 | 1.66 | 0.66 | 1.01 | 1.05 | 0.76 | 4.74 | 0 (1.65) | 0.99 | 1.01 | 0.117 | 0.186 | 0.0308 | 0.135 | 0.766 |
| 13.3 | RI | 1.50 | 1.95 | 1.60 | 1.27 | 0.58 | 1.98 | 0.91 | 4.97 | 2 (2.53) | 1.00 | 1.02 | 0.115 | 0.185 | 0.0305 | 0.182 | 0.289 |
| 13.3 | LI | 1.51 | 1.97 | 1.57 | 0.89 | 0.57 | 1.99 | 0.91 | 4.97 | 2 (2.61) | 1.00 | 1.02 | 0.115 | 0.184 | 0.0305 | 0.188 | 0.301 |
| 13.4 | RI | 1.89 | 3.08 | 2.85 | 2.49 | 0.62 | 3.16 | 0.91 | 5.18 | 7 (2.67) | 1.00 | 1.02 | 0.115 | 0.184 | 0.0306 | 0.240 | 0.367 |
| 13.4 | LI | 1.89 | 3.07 | 1.58 | 0.89 | 0.62 | 3.13 | 0.91 | 5.18 | 7 (2.62) | 1.00 | 1.02 | 0.115 | 0.183 | 0.0306 | 0.239 | 0.371 |

**Finding 1: the IMU stamps are one co-simulation step late.** Against the
truth log's own `imu::f_*` and `out.{p,q,r}_rad_s`, every IMU sample matches
the truth at `part_time_s − 0.01 s` to the sensor's white noise (residual sd
0.050 m/s² and 0.0020 rad/s on all six axes, cases 11, 12 and 13.4, seed 2);
at zero shift the 13.4 residual is 0.58 m/s² on accel x and 0.149 rad/s on
gyro x. Case 11 hides it because nothing moves fast there. The same kind of
fault as the GNSS stamp fixed in be5a19a, and Hemerion's to fix: the replay
is not changed, `--imu-time-shift` is a diagnostic with default 0. It is the
whole of the 13.x overconfidence: the full-state ANEES of about 5 on every
13.x seed was accel bias x and z sitting 3σ from the drawn values with a
matching 0.3° of pitch. With `--imu-time-shift -0.01` and nothing else, 13.x
nav ANEES is 0.79 / 0.91 / 0.86 (13.1 / 13.3 / 13.4, RI and LI alike), full
0.90 / 0.87 / 0.82, no seed above 1.7, tilt RMS 0.06–0.12° and velocity RMS
0.023–0.024 m/s; case 11 does not move. To recheck on a batch flown after
Hemerion #76, which moved the first IMU row.

**Finding 2: the barometer is white at 3.0 Pa**, with no lag and no mean
(cases 11, 13.1, 13.4 against `out.P_Pa` + drawn bias). That is 0.34 m at
10 000 ft and 0.67 m at 30 000 ft, so a sigma in metres is right at one
altitude only: case 12's NIS at 1 m is 0.45, not 0.115. Worth giving the
filter the sigma in pascals; not done.

**Finding 3: case 12 is not a tuning problem.** No fix in 200 s (COCOM
limit at Mach 2), biases at their turn-on values, barometer only.
- The process model is right: a noise-free IMU built from the truth columns,
  no updates, drifts under 1 m in 200 s (case 11 likewise).
- With that noise-free IMU and the barometer on, default priors still give
  nav ANEES 149 RI / 57 LI; priors ten times tighter give 1.0 / 4.6; a
  hundred times tighter 0.07 / 0.08. Consistency fails with the size of the
  error, not with a Jacobian.
- Reading, not proven further: at Mach 2 the barometer observes horizontal
  velocity, and through it tilt and gyro bias, only by the centrifugal and
  Coriolis coupling (about 2·10⁻⁴ s⁻¹ per m/s). An unobserved 1 mrad/s gyro
  bias tilts the solution by degrees within a minute, and the neglected
  second-order vertical term g θ²/2 (1.2·10⁻³ m/s² at 0.9°) is then as large
  as that first-order signal. The filter takes it for information: tilt
  sigma falls to 0.2–0.5° while the tilt error is 1–3°.
- Tried over 20 seeds, both conventions, none below 100: barometer sigma
  0.34, 3 and 10 m; accelerometer density ×4; initial sigmas 0.1°, 0.1 m/s,
  1 m; the last with 10 m. LI is 10–1000 times less wrong than RI
  throughout (median 140 against 912 at default), the clearest difference
  between the conventions so far.

**Tuning, in the plan's order, with the stamps corrected.**
1. Barometer sigma 1 m → 0.34 m: NIS 0.97–1.00, baro-bias ANEES 0.95–1.17,
   nothing else moves (nav within 0.01, RMS unchanged).
2. Baro-bias walk: left at 0.05 m/√s. Baro-bias ANEES is in band and these
   flights are standard-day; the non-standard-day question is still open.
3. Bias priors to Hemerion's turn-on sigmas (`imu_noise_model.h`: 1 mrad/s
   and 0.02 m/s²; the 20 seeds draw 0.87–1.0 mrad/s and 0.014–0.021 m/s²):
   gyro 2 → 1 mrad/s, accel 0.05 → 0.02 m/s². Tilt RMS falls 30–40 % on
   cases 11, 13.3 and 13.4 and the conservative blocks move up towards 1.
4. Left alone: the IMU densities, the bias walks (the logs' biases do not
   walk at all; the walks are an allowance for a real part) and GNSS R (NIS
   1.00 on position and velocity with the logged accuracies; `sAcc` 0.071
   m/s is the rms of 0.05 / 0.05 / 0.10, so the axes are not each at 1).

*Table B, proposed: `--imu-time-shift -0.01 --baro-sigma 0.34
--init-gyro-bias-sigma 1e-3 --init-accel-bias-sigma 0.02`.*

| Case | Conv | nav /9 | att /3 | vel /3 | pos /3 | b_g /3 | b_a /3 | b_p /1 | full /16 | nav > 2 (max) | NIS pos | NIS vel | NIS baro | pos m | vel m/s | tilt ° | yaw ° |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| 11 | RI | 0.97 | 1.06 | 0.84 | 0.87 | 0.77 | 1.06 | 1.11 | 0.88 | 1 (2.64) | 1.00 | 1.00 | 0.974 | 0.191 | 0.0216 | 0.102 | 1.03 |
| 11 | LI | 0.94 | 0.97 | 0.94 | 0.90 | 0.76 | 1.00 | 1.11 | 0.86 | 1 (2.47) | 1.00 | 1.00 | 0.974 | 0.191 | 0.0216 | 0.101 | 1.02 |
| 12 | RI | 8270 | 3790 | 1750 | 1900 | 117 | 390 | 0.0053 | 3.7e6 | 20 (5.1e7) | — | — | 3.88 | 8740 | 116 | 4.33 | 40.2 |
| 12 | LI | 640 | 19.8 | 214 | 617 | 7.0 | 2.59 | 0.0055 | 1.2e4 | 20 (6160) | — | — | 3.82 | 1590 | 25.2 | 1.19 | 6.51 |
| 13.1 | RI | 0.88 | 0.83 | 0.67 | 0.55 | 1.02 | 1.34 | 0.95 | 0.99 | 0 (1.96) | 0.99 | 0.99 | 0.997 | 0.185 | 0.0236 | 0.0634 | 0.713 |
| 13.1 | LI | 0.87 | 0.81 | 1.15 | 0.66 | 1.02 | 1.33 | 0.95 | 0.99 | 0 (1.88) | 0.99 | 0.99 | 0.997 | 0.185 | 0.0236 | 0.0628 | 0.737 |
| 13.3 | RI | 0.94 | 0.91 | 0.73 | 0.70 | 0.55 | 1.33 | 1.16 | 0.91 | 1 (2.24) | 1.00 | 1.00 | 0.980 | 0.183 | 0.0229 | 0.0789 | 0.303 |
| 13.3 | LI | 0.94 | 0.92 | 1.00 | 0.88 | 0.55 | 1.35 | 1.17 | 0.91 | 1 (2.34) | 1.00 | 1.00 | 0.980 | 0.183 | 0.0229 | 0.0773 | 0.292 |
| 13.4 | RI | 0.88 | 0.75 | 0.66 | 0.63 | 0.62 | 1.08 | 1.17 | 0.86 | 0 (1.78) | 1.00 | 1.00 | 0.980 | 0.183 | 0.0230 | 0.0678 | 0.346 |
| 13.4 | LI | 0.88 | 0.75 | 1.01 | 0.87 | 0.62 | 1.08 | 1.17 | 0.86 | 0 (1.80) | 1.00 | 1.00 | 0.980 | 0.182 | 0.0230 | 0.0657 | 0.352 |

Against Hemerion's proposed bands (0.7–1.3, no seed above 2; case 12 below 3):
- Nav ANEES and every NIS are in band on cases 11 and 13.x, both conventions.
- Out of band by a little: accel bias 1.33–1.35 on 13.1 and 13.3; gyro bias
  0.55–0.62 on 13.3 and 13.4; position 0.55–0.66 on 13.x in RI only.
- "No seed above 2" does not hold, and should not be expected to for the
  small blocks: a bias error is one constant per run, so a consistent 1-dof
  block exceeds 2 on 16 % of seeds and a 3-dof block on 11 %. Seen: nav
  0–1 of 20, attitude 1, accel bias 2–4, baro bias 1–4, full state 0.
- Case 11 against table A: position −0.5 %, velocity −1.4 %, tilt −29 %.
- Case 12 fails on every seed (finding 3).

**Weakly observable states** (table B, RI, mean second-half 1σ against the
prior):
- Accel bias x, y: 0.019 m/s² on case 11 against the 0.02 prior, so not
  observable in trimmed flight (the tilt ambiguity of step 6); 0.014–0.015
  on 13.x, still weak. Accel bias z: 0.0008–0.0011, observable everywhere.
- Gyro bias x, y: 2–5·10⁻⁵ rad/s everywhere. Gyro bias z: 2.6·10⁻⁴ on case
  11 and 5.7·10⁻⁴ on 13.1 (60 s), 7·10⁻⁵ on 13.3 and 13.4, where the
  heading changes.
- Yaw RMS follows: 1.0° on case 11 (worst seed 4°), 0.7° on 13.1, 0.30–0.35°
  on 13.3 and 13.4.
- Baro bias: 0.15 m with GNSS; 9 m on case 12, where nothing separates it
  from height.

**Decided by the maintainer, 2026-11-22:**
- Case 12, degraded mode: judged on a log that has GNSS for the first
  60–100 s and loses it after, so the outage starts with the biases
  converged (gyro bias x, y at 2·10⁻⁵ rad/s, a tenth of 2v/R). Needs a new
  log from Hemerion. The all-outage log stays as the record of the
  linearisation limit, not as an acceptance case.
- Bands: block means in 0.7–1.3 as proposed; "no seed above 2" applies to
  the nav core and the full state only, not to the bias blocks or the
  core's parts. Table B against that rule: full state 0 of 20 on every
  case; nav core 1 of 20 on case 11 (2.64 RI, 2.47 LI) and on 13.3 (2.24,
  2.34), 0 on 13.1 and 13.4. A consistent 9-dof block is expected above 2
  on 0.7 of 20 seeds, so one seed is what the arithmetic allows, and the
  rule read literally is still missed on those two cases.

- IMU stamp: Hemerion stamps each IMU sample with its validity time, as it
  does the GNSS fix since be5a19a. The replay keeps reading `part_time_s`
  as written and gets no correction; `--imu-time-shift` stays a diagnostic.

**Waiting on Hemerion, then to do here:**
- [ ] A batch flown with the corrected IMU stamp (and after its #76): redo
      the direct check (residual minimum at zero shift), then tables A and B
      without `--imu-time-shift`. *Table B is done (2026-12-28, 250 Hz, 20 seeds,
      default filter): nav /9 is 0.95, 0.93, 1.00 and 1.00 on cases 11, 13.1, 13.3
      and 13.4, no seed above 2, tilt 0.10 to 0.11 degrees.*
- [ ] The case-12 log that loses GNSS after 60–100 s, 20 seeds.
- [ ] If table B holds on the new batch: make barometer sigma 0.34 m and
      the bias priors 1 mrad/s and 0.02 m/s² the defaults in `Replay.h`,
      and state the stamp convention in `LogContract.h`.
The defaults in `Replay.h` are unchanged until then, so the step-8 golden
vectors, which do not use them, are untouched either way.

- [ ] Case 11: baseline for position, velocity, tilt and bias consistency.
- [ ] Case 12: degraded mode (no GPS fix, barometer below its rated floor).
- [ ] Case 13.1: barometer bias drift in the climb.
- [ ] Cases 13.3 and 13.4: heading observability.
- [ ] Expected, not a bug: yaw is weakly observable in trimmed flight without
      a magnetometer, so yaw covariance grows on case 11. Initialise heading
      from truth. Do **not** aid or initialise yaw from GNSS course: Hemerion
      measured 2.28 degrees between course and yaw in a 10 m/s crosswind.
- [ ] Set Q and R; record where states become weakly observable.

### Step 7b — Numerical form

- [x] Choose square-root covariance by default; retain Joseph as a diagnostic (PR #137).
- [x] Short C++ float32 tests in both conventions (PR #137).
- [ ] Long-duration C++ float32 reference replay and agreed long-run tolerances, including covariance and innovation.

### Step 8 — Code generation and golden vectors

- [x] Add CppADCodeGen as a dependency (host-side generator only). Done
      2026-11-13 (branch `feat/cppadcg-compat`): vcpkg port `cppadcodegen`
      2.5.0 at the pinned baseline, header-only, built against the pinned
      `cppad` 20250000.3, as the manifest feature `codegen`. Selected by
      `AETHERION_WITH_CPPADCG` (default OFF; ON in the `windows-base` and
      `linux-base` presets); `CppADCodeGen::cppadcg` is linked only by
      `tests/Estimation` targets, never by `Aetherion`, the examples or the
      FMUs. Licence EPL-1.0 OR GPL-3.0 (tool only; see Things to check).
- [x] Generator tool: emits plain C for f, h and their Jacobians for one
      configuration, plus a generated header with the dimension, block offsets
      and the configuration hash. Done 2026-11-20 (branch
      `feat/ekf-codegen-golden-vectors`); tutorial and case study in
      `doc/codegen.rst`. The existing `generate_estimation_cg` fixture (dense
      Jacobians of error maps, a table of functions, no hash or offsets) was
      the compatibility check and is kept as is; the tool is new:
      `tests/Estimation/codegen/generate_ekf_c.cpp` over the maps of
      `EkfMaps.h`, which call the reference filter's own model code.
      `generate_ekf_c --out --banner --generator-commit --cppadcg-version
      [--config nav-baro-gnss16] [--convention ri|li] [--stem]` writes
      `<stem>.c` (C99, `<math.h>` only, no heap) with `propagate` (f),
      `transition` (Phi, Qd of `step<C>`), `gnss_position`, `gnss_velocity`,
      `barometer` (z, H, R; only measurements the configuration carries) and
      `retract`; and `<stem>.h` with the hash, convention, `ERROR_DIM`,
      `NOISE_DIM`, every block's offset and dimension, the noise, state and
      frame packing and every function's input/output segment offsets, all
      read from the configuration. Banner from the caller (never hard-coded),
      then a marker line, the generator commit, CppADCodeGen's version and the
      hash. Frame is an input (r_W0, R_WL), so no site is frozen into the C.
      Generated only into the build tree (`generated_ekf/`, both conventions)
      and compiled into `test_estimation_codegen`; the not-published check is
      the CTest `estimation_generated_code_not_published`
      (`cmake/CheckGeneratedEstimatorCodeNotPublished.cmake`: marker in the
      git index, generated names in install scripts/manifests; fails on a
      staged generated header and on a fake install script, both tried).
      Measured, MSVC 19.50 Release (`release` preset), kNavBaroGnss16: hash RI
      0x1e59a990edd19e83 (the pinned one), LI 0x9055067ccc7acb60; C 44 246 B
      (RI) / 38 110 B (LI), 0.21 / 0.06 s, byte-identical on rerun; compiles
      with arm-none-eabi-gcc 14.2.1 `-std=c99 -Wall -Wextra -Wpedantic
      -Wconversion -Wdouble-promotion` for Cortex-M7 with no warning.
      Values against double at two CondExp-covering points in two frames:
      worst 2.4e-16 per output segment (bound 1e-12; the innovation is taken
      relative to the inputs: the barometer z differs by 9.3e-10 m, one ulp
      of the 6.4e6 m ECI radius h(x) goes through). A 1e-10 change to one
      Phi entry fails. Generated H against `AD<double>` dz/d delta: ≤ 1.3e-16;
      Phi against the AD derivative of the nonlinear error map: 2.8e-7 RI /
      9.1e-7 LI, the trapezoidal discretisation (`test_CodeGen.cpp` had
      2.8e-7 / 9.1e-7 for its own Phi too). Not verified on Linux gcc; the
      clang-tidy gate on the new test sources not run locally.
- [x] Golden vectors: recorded inputs and outputs of the reference filter with
      tolerances, carrying the same hash. Done 2026-11-20 (same branch):
      `data/Estimation/GoldenVectors/nav-baro-gnss16_{right,left}-invariant.txt`
      (text, 17 digits; format, reference run and comparison in
      `tests/Estimation/golden/GoldenVectors.h`, written by
      `generate_golden_vectors`). 1 s of the banking SyntheticTruth with a
      large initial error, IMU 100 Hz with bias and noise, GNSS pos/vel
      10 Hz with a full covariance and validity times inside an IMU interval
      (split predicts), baro 25 Hz: 155 records (110 predicts, 20 partial;
      10 + 10 GNSS; 25 baro), state and upper-triangle P after every call,
      z and NIS per update. `float64` tolerances (abs + rel·r per state block,
      P entry-wise against sqrt(P_ii P_jj), z, NIS) in the file; no float32
      set before step 7b. `test_GoldenVectors.cpp` (in `test_estimation`,
      no CppADCodeGen needed): the reference reproduces both files exactly;
      the LI filter on RI vectors fails at 2.7e6–6.4e8× tolerance, a 1e-6
      rad/s gyro change at 88× (attitude). `test_EkfCodeGen.cpp`: a filter made
      only of the generated C with its own covariance algebra (explicit
      inverse, not LDLT) passes at worst 0.10 of tolerance (RI innovation
      0.092, LI 0.10); dt × (1 + 1e-6) fails every quantity at 9.6–4232×;
      a hash mismatch is refused. Regenerating gives byte-identical files.
- [x] Hand both to Hemerion (re-delivered 2026-12-07 from `eb787c2`;
      see cross-repo status). Generated C goes to Hemerion only and is never
      committed or installed here (Decided 2026-11-13).

## Things to check

- [x] **Truth attitude on the plant FMUs.** `F16Plant` publishes Euler angles
      (`out.yaw_rad`, `out.pitch_rad`, `out.roll_rad`), which is adequate for
      the F-16 cases. Checked 2026-10-08: `TwoStageRocket` publishes the same
      ZYX Euler angles only, and a vertical launch starts at the 90° pitch
      singularity. **To do** before the rocket becomes the second
      configuration: add a quaternion or rotation-matrix truth output.
- [x] `README.md` listed the EKF (and the auto-Jacobian EKF/UKF pipeline) as
      existing features; both now marked *(Planned)*.
- [x] `vcpkg.json` version bumped from 0.12.0 to 0.16.0.
- [x] CppAD code-generation compatibility: build the dynamics templates with
      `CppAD::cg::CG<double>` early (before step 8) to surface `CondExp` or
      Eigen interop problems. Done 2026-11-13 (`feat/cppadcg-compat`):
      `tests/Estimation/codegen/` tapes `propagate`/`error<C>`, `step<C>` and
      the GNSS position, GNSS velocity and barometer models of
      kNavBaroGnss16 with `AD<CG<double>>` in both conventions, writes plain
      C for each map and its dense Jacobian at build time
      (`generate_estimation_cg`, 10 maps, 2.5 MB of C, 0.3 s), compiles it
      with the C compiler into `test_estimation_codegen`, and compares at two
      points chosen so that every CondExp on the path takes both sides
      (A: |w dt| ~ 1e-3, Logs at identity; B: |w dt| ~ 2e-6, a 0.25 rad
      delta). Worst per-block relative difference, MSVC Release: values
      1.4e-13 against double, Jacobians 1.1e-13 against `AD<double>` tapes
      (bound 1e-12); d/d delta of the generated Jacobians reproduces H to
      1.3e-16 and Phi to 2.8e-7 (RI) / 9.1e-7 (LI), the discretisation
      order test_ProcessModel.cpp already established. Scaling one generated
      Jacobian entry by 1 + 1e-10 fails 7 of the 40 checks. Generated code
      has no NaN at either point, including the dead-branch derivative
      terms, which the generated Jacobian evaluates and multiplies by a 0/1
      indicator: the CondExp lesson below holds for the C as well.
      Problems found and fixed:
      (1) `Core::is_cppad_ad` matched `AD<double>` only, so `sqrt_s` etc.
      called `std::` (compile error) and every `condexp_*` became a C++
      ternary; it now matches every `AD<Base>`. With the ternary forced back
      for AD<CG>, generation fails loudly (CppADCodeGen refuses the recorded
      comparison: "GreaterThanOrZero cannot be called for non-parameters"),
      it does not freeze a branch silently.
      (2) `Spatial::skew` filled the matrix with the int literal 0, which
      converts to `AD<CG<double>>` only through two user conversions; now
      `S(0)`.
      (3) `<cppad/cg.hpp>` 2.5.0 does not compile with MSVC 19.50: friend
      template-ids of `CppAD::` functions inside `CppAD::cg::CG` (C2672),
      `this->`-less dependent-base use in the gcc/clang compiler drivers
      (C2065) and a raw string over MSVC's literal limit in the pthread pool
      source (C2026). `tests/Estimation/codegen/CppADCodeGenCore.h` includes
      the source-generation subset only, with using-declarations for the
      friends; the model/dynamic-library part (Linux-only anyway) is left
      out. The generator must keep this include, or a fixed upstream.
      (4) CppADCodeGen must be included before any CppAD header, then
      `cppad_eigen.hpp`, then `cppadcg_eigen.hpp` (NumTraits for AD<CG>).
      (5) `LanguageC` prints constants with digits10 (15) by default; set to
      17. With 15 the barometer maps lose an order (4e-17 to 6e-16); nothing
      failed, but the generator should keep 17.
      (6) `LanguageC` emits statements only; the temporaries array is
      declared by the caller (`CodeHandler::getTemporaryVariableCount`).
      Not hit: `ECEFToGeodeticWGS84` (double-only) is not on the h(x) path;
      the models use `GeometricAltitude_m`, which tapes. Not verified on
      Linux gcc. Open: the licence of CppADCodeGen output (tool is EPL-1.0 OR
      GPL-3.0) before generated C goes to Hemerion.
      Earlier record, 2026-10-13: the estimator templates
      tape with `CppAD::AD<double>` through Eigen (test_ProcessModel.cpp);
      `CG<double>` itself still untried (CppADCodeGen is not a dependency
      yet). One AD trap found and documented in `SO3::Log_R`: `acos` has an
      infinite derivative at the identity, so the small-angle switch and
      series must be written in sin²θ = |½ vee(R − Rᵀ)|², never in θ — and
      CondExp discards the dead branch's *value*, not its evaluation: CppAD
      still differentiated `acos` at c = 1, which UBSAN reported as a
      division by zero (CI, 2026-10-13). `c` is now clamped to ±(1 − 1e-12).
      Lesson for the generator: every CondExp branch must be finite and
      differentiable everywhere it is evaluated, not only where selected.

## Deferred

- Magnetometer: soft-iron block; a magnetometer log in the log contract, so that
  the replay harness can run `nav-baro-gnss-mag19` (it refuses it now).
- Wind block, GNSS antenna lever arm.
- Second vehicle configuration (rocket, then the tail-sitter): after step 9.
  That is the earliest point at which the block scheme is shown to be general.
- Optical flow from ZMX-1: a new measurement model through the same loop.
- Fault scenarios fed back from Hemerion step 11 as injected cases.
