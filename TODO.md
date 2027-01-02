# TODO — resume here

See also `TODO-wind-turbulence-atmosphere.md`: steady wind, Dryden turbulence
and ISA offsets for the F-16 and rocket plants, requested by Hemerion. Done
2026-09-24 on `feat/wind-turbulence-atmosphere`, version bumped to v0.16.0;
the file records what shipped and the deviations from the plan.

Branch: **`fix/rkmk-left-trivialisation`** — merged into `main` as PR #60 on
2026-09-21. Items below marked 2026-10-12 were closed on `main` at `b3b0e10`.

## What happened

While filling in the convergence-study section of the EUCASS integrator paper,
the convergence test turned out to be degenerate: it used a torque-free
**symmetric** sphere, whose body twist is constant, so the exact flow is a
one-parameter subgroup that *any* RKMK method reproduces exactly at every step
size. Errors sat at ~1e-16 for both integrators at every `h` — no measurable
order.

Replacing it with a torque-free **asymmetric** body (nonlinear Euler equations,
so the twist actually varies) exposed a real bug: both integrators converged at
**order 2**, with errors agreeing to five significant figures — a signature that
the limiting factor was neither Butcher tableau.

Root cause: the kinematic ODE is left-trivialised (`g_dot = g * hat(xi)`), so
with `g(t) = g0 * Exp(u(t))` the stage correction is `u_dot = dexp_{-u}^{-1}(xi)`.
Every call site evaluated `dexp^-1` at `+eta` — the right-trivialised convention,
and the form the Bernoulli series is usually tabulated in. That flips the sign of
the `O(ad)` term and caps the method at order 2 for any tableau.

It was invisible to every existing test: the pose still stays exactly on SE(3),
Newton still converges, and constant-twist motion is still integrated exactly
(`ad_eta eta = 0` annihilates the bad term) — which is exactly what the old
convergence test exercised.

The same error was in `doc/rkmk.rst`, which is presumably where the
implementation convention came from.

## Done

- [x] Fix `dexp^-1` argument at all three call sites
      (`StageResidualIRKProductSE3.h`, `StageResidualRadauIIASE3.h`,
      `ExplicitRK4_RKMK_ProductSE3.h`).
      Radau IIA: order 2.00 -> **5.00**. Explicit RK4: 2.00 -> **3.91**.
- [x] Rewrite `tests/RigidBody/test_ConvergenceOrder.cpp`: asymmetric body,
      fine-step reference cross-validated between the two integrators, symmetric
      sphere retained as an *exactness* test with a comment on why it cannot
      measure order.
- [x] New `tests/RigidBody/test_ConstraintDrift.cpp`: SE(3) RKMK vs
      unconstrained quaternion RK4, with and without per-step renormalisation.
      Over 600 s: 4.4e-14 / 2.1e-3 / 6.9e-16.
- [x] Full test suite green in Release: 568/571.
      (The 3 failures are `*_ecos_ecos` FMI co-simulation segfaults, pre-existing
      and unrelated — confirm separately, see below.)
- [x] Re-ran 16 of 17 NASA scenarios in Release and re-measured everything.
- [x] `doc/rkmk.rst`: corrected derivation, added a warning admonition, fixed the
      SO(3) Jacobian labelling (the closed forms were right, the names were not),
      added `_rkmk_order_verification` section.
- [x] `doc/unified_notation.rst`: same `-eta` correction.
- [x] `doc/examples.rst`: added `_reference_run_spread` ("how to read the
      validation numbers") with the full table; corrected the stale per-scenario
      error claims for scenarios 1, 2, 3, 6, 7.
- [x] `papers/eucass/main.tex`: trivialisation section, real convergence and
      drift tables + figures, reference-spread validation table.
- [x] `papers/eucass-library/main.tex`: **new** library/marketing paper.
- [x] `plot_convergence.py` rewritten for the new CSV schema;
      `plot_constraint_drift.py` added. Both figures generated.
- [x] Sphinx builds with no new errors (7 before, 7 after — all pre-existing).

## Next — in priority order

### 1. Scenario 17 — run completed, eucass paper filled

The full 200 s run now completes. Launch it **detached** (`Start-Process`), not
through a tool-managed background job: those cap out at 10 minutes, which is
what truncated the earlier attempt at t = 31.4 s.

```
out\build\windows-release\src\Examples\TwoStageRocket\TwoStageRocket.exe \
    --outputFileName atmos17.csv --startTime 0 --endTime 200 \
    --timeStep 0.001 --writeInterval 100
```

`--endTime` must be 200: S2 ignition is computed as
`endTime - postBurnCoast - burnDuration`, so a different end time silently
moves the staging event and invalidates the comparison.

- [x] Recompute vs `Atmos_17_sim_04/05/06` — `scripts/compare_atmos17_errors.py`
      (committed, no longer a scratch script).
- [x] Scenario 17 error table in `papers/eucass/main.tex` filled, with figure
      `papers/eucass/scripts/plot_scenario17.py`.
- [x] Reconciled the comparison scripts. The disagreement was the down-range
      metric: Aetherion writes SI and the NASA files are imperial, and the
      earlier small-angle construction carried `(R_earth + h)` with h up to
      234 km, inflating range by 3.7 %. Now a haversine ground range on
      `R_earth`, stated explicitly in the script docstring.
- [x] `papers/eucass-library/main.tex`: Scenario 17 row, figure and prose filled;
      also fixed a literal U+0307 combining dot (`u̇` -> `\dot u`) that was a hard
      LaTeX error, and the stale author e-mail.
- [x] `doc/examples.rst` Scenario 17 checkpoint table and the `-0.87 %` /
      `+0.14 %` headline claims re-checked 2026-10-12 against a fresh 200 s run
      of the post-fix binary (clean Release build of `main` at `b3b0e10`,
      dt = 1 ms). Every cell of the table reproduces, as do −0.46° pitch and
      8 392.3 / 8 380.7 m/s — the table was already post-fix. Only the prose
      changed: the S1-burn sentence claimed "within 0.16 %" although its own
      5 s row shows −0.22 % (the relative error is meaningless below ~770 m;
      absolute error there is < 1.3 m), and the TAS peak is 0.74 m/s, not
      0.71. Coast-phase "< 0.16 %" became "0.16 % (0.163 % peak)".
- [x] `README.md` 0.87 % / 0.14 % claims are correct for dt = 1 ms; unchanged.
- [x] `scripts/checkpoint_tables.py` added: prints every per-checkpoint table
      in `doc/examples.rst` (8–17) from a run CSV, in the doc's layout, with
      the plot scripts' alignment for the peak-error sentences. Use it for the
      next re-verification instead of reading figures.

Measured against sim 06 at dt = 1 ms, current `main` with the step-splitting fix
(2026-12-02; the 2026-10-12 figures, 2.04 km altitude and 15.8 km down-range,
predate the spatial-inertia fix `3600b66` of 2026-10-15):

| Quantity | Peak err | at t | Final err | NASA spread |
|---|---|---|---|---|
| Altitude MSL | 13.21 km | 200.0 | 13.21 km | 17.0 km |
| Down-range | 10.68 km | 194.8 | 9.96 km | 7.36 km |
| Pitch angle | 6.80° | 200.0 | 6.80° | 10.1° |
| Body pitch rate | 0.370°/s | 35.9 | 0.246°/s | 0.237°/s |
| Vehicle speed | 562 m/s | 193.0 | 17.6 m/s | 45.1 m/s |

Two things to know when reading these. Sims 04 and 05 are effectively the same
implementation (6.6 m apart over 200 s); sim 06 is the only independent second
reference, so the "spread" is really a two-way disagreement, and Aetherion ends
between the two (247.6 km against 251.4 and 234.5 km; 18.91° against 22.26° and
12.16°). Down-range is still outside the sim-06 envelope (10.7 km vs 7.36 km),
and against sims 04/05 it is 17.3 km. The remaining difference is the S2-burn
rotational treatment (the NASA runs let the pitch rate grow as the stage
empties, Aetherion holds omega), documented under *Known Modelling Differences*
in `doc/examples.rst`, not the integrator.

**Step-convergence: fixed (2026-12-02).** The scenario was not step-converged and
it was not the integrator's fault: `RocketStageModel::advance` depleted fuel
with explicit Euler and detected burnout only at step boundaries, so the last
step of each burn carried full thrust past the end of the propellant, S2 lit at
the next boundary after its gate, and the inertia was held at its start-of-step
value. `TwoStageRocketSimulator::step` now splits the step at S1 burnout, S2
ignition and S2 burnout (`RocketStageModel::timeToNextEvent`, exact because
mdot is constant between events), and evaluates the inertia DML at the mid-step
fuel state (`midStepFuel`, midpoint rule). Event arithmetic is pinned by
`tests/Examples/test_RocketStageEvents.cpp`.

Peak altitude difference from the dt = 1 ms run (200 s, GCC Release, Linux):

| dt | before | after |
|---|---|---|
| 10 ms | 259 m | 9.0 mm |
| 5 ms | 110 m | 2.4 mm |
| 2 ms | 26.5 m | 0.23 mm |

The 1 ms answer itself moved by only 20.6 m (final altitude 247 711.7 -> 247 691.0 m),
so the comparison against NASA is unchanged by this fix: 13.2 km altitude and
10.7 km down-range peak error against sim 06 (spread 17.0 km and 7.36 km),
about 3.7 km altitude against sims 04/05. The residual disagreement is model,
not step size, and is probably the 0.17.4/0.18.0 inertia and gravity-wrench
changes; the 2026-10-12 table above predates them. Scenario 17 numbers no
longer need their step size quoted, but every table in `doc/examples.rst`,
`README.md` and the papers is stale until regenerated.

Not done: the S2 ignition time in `TwoStageRocket.cpp` is still derived from
`--endTime` with `kPostBurnCoast_s = 7.0`, and its comment describes a ~21 s
coast; one of the two is out of date.

### 2. Regenerate the pre-fix figures — DONE

Every per-scenario figure is now post-fix, and every family has a checked-in
regeneration path:

```
python scripts/regenerate_atmos_figures.py            # scenarios 1,2,3,6,7,8,9,10
python scripts/plot_f16_s11_nasa.py <sim.csv> [ref]    # and s12, s13p1..p4, s15, s16; ref = 02|04|05, default 05
python scripts/plot_atmos17_scenario17.py --sim <sim.csv> --ref <ref.csv> --output doc/_static/atmos17
python doc/_static/atmos17/generate_model_plots.py
```

- [x] Caveat in `doc/examples.rst` replaced with a statement of which script
      generates which family, and of the fact that the per-scenario figures
      compare against `sim_01` while the summary table quotes the closest run.

Two things that had been silently broken:

- `plot_f16_s*.py` wrote to `doc/figures/`, but the docs read `doc/_static/`.
  A previous regeneration therefore never reached the documentation. Fixed in
  all eight; the orphaned `doc/figures/` tree is deleted.
- Scenarios 1--10 had no regeneration script at all, which is why they were
  stuck. `scripts/regenerate_atmos_figures.py` is table-driven over the eight
  scenarios (they share run parameters, schema and figure set, unlike the F-16
  cases) and shells out to the existing `compare_sim_validation.py`. It forces
  UTF-8 on child processes: on a cp1254 console the children died with
  `UnicodeEncodeError` when their output was captured.

`doc/_static/atmos01` had only 10 of the 31 channels; it now has the full set
like the other scenarios.

### 3. Finish the per-scenario prose in `doc/examples.rst`

Figure **captions** for scenarios 1--10 are done: each altitude caption now
names the reference the figure actually uses (`sim_01`) and gives the
closest-run figure alongside, following the pattern scenario 6 already had.
Verified against freshly regenerated `error_summary.csv` files; the
closest-run and spread values reproduce the paper's summary table exactly for
scenarios 1, 3, 6, 7, 8, 9 and 10.

Corrected while doing it:

- scenario 1 altitude caption quoted the closest-run number (2.0e-5 m) against
  a figure drawn versus `sim_01` (4.7e-4 m);
- scenario 1 gravity caption said 4.7e-7 %, measured 2.9e-5 %;
- "reproduced to full double precision (relative error < 1e-10)" was off by
  three orders — measured 1.2e-7 versus `sim_01`, 2.2e-9 versus the closest run;
- scenarios 9 and 10 altitude figures had no caption at all.

Note: scenario 2 publishes only **one** reference run in SI form
(`Atmos_02_sim_01_si_units.csv`), so no closest-run or spread number can be
derived from the SI files alone. Its caption says so rather than quoting a
spread of zero.

Still open:

- [x] Per-checkpoint **tables** and summary sentences for scenarios 8, 9, 10,
      11, 12, 13.1--13.4, 15, 16 re-verified 2026-10-12 against fresh runs of
      the post-fix Release binary with the doc's stated parameters
      (`scripts/checkpoint_tables.py`). All tables reproduce cell for cell;
      the quoted peak errors (13.1 pitch 0.63°, 13.3 roll 4.1°, 13.4 roll
      3.7°, 15 lon 0.0164°, 16 lon 0.0000°) reproduce with the plot scripts'
      inner-join alignment (interpolating onto the 0.02 s sim grid gives
      larger transient peaks against the 0.1 s references; do not quote
      those). One correction: scenario 12 NASA sim 02 TAS at 200 s was
      610.06 m/s against 1 186.3 KTAS; the knots were right, the m/s is
      610.28. Scenario 1's and 17's tables were already checked.

### 4. Confirm the ecos failures are pre-existing

`feed_through_values_ecos_ecos`, `feed_through_zero_values_ecos_ecos`,
`reset_to_defaults_ecos_ecos` segfault. They exercise an FMI feed-through model
with no Aetherion dynamics in it, so they should be unrelated — but verify on
`main` before claiming that in the paper's CI table.

- [x] Confirmed 2026-10-12. The segfaults were issue #54: ecos picks its FMU
      extractor from `$SHELL` (`vendor/ecos/src/util/unzipper.hpp`), and with
      SHELL unset under PowerShell it ran `tar`, which on this machine is
      Git's GNU tar, cannot read a zip, and left `loadFmu()` returning null
      for ecos to dereference. Fixed by pinning `SHELL=bash` on the ctest
      entries (`tests/ThirdPartyIntegration/CMakeLists.txt`, PR #57,
      2026-09-10) — eleven days *before* the RKMK fix merged (PR #60,
      2026-09-21). The July binaries that showed the failures predate both.
      All three pass on `main` at `b3b0e10` (ctest, 1.05 s). Safe to call
      them unrelated in the CI table.

### 5. Papers — DONE

- [x] `papers/eucass/main.tex` — TÜBİTAK placeholder removed (there is no
      TÜBİTAK grant); author e-mail corrected to `onur.tuncer@itu.edu.tr`.
- [x] `papers/eucass-library/main.tex` — same, plus the Scenario 17 figure,
      table row and prose.
- [ ] Neither paper has been compiled. No LaTeX toolchain was available in this
      session — run `pdflatex`/`bibtex` and fix whatever falls out. Paper 2 uses
      `listings`, `multirow`, `siunitx` (`\SIrange`, `\num`); paper 1 now uses
      `\Ad`, which is defined in its preamble.
- [ ] Decide whether the trivialisation result deserves to lead paper 1. It is
      currently contribution (4) of 5; it may be the most useful thing in the
      paper to a reader implementing RKMK, in which case the title and abstract
      should say so more directly.

### 6. Housekeeping

- [x] `tests/DAVEML/test_DAVEMLReader.cpp`: the `[daveml]` cases each
      wrote and removed the same temporary DML file (`writeMinDML()`), so
      under `ctest -j 8` one case could delete it under another; seen once on
      2026-10-13 (`evalMathML ci with unknown varID throws`, passes on
      rerun). Fixed 2026-10-14: each call writes a randomly named file in the
      temp directory.

- [x] `doc/conf.py` gained an `\Ad` MathJax macro — keep.
- [x] `SE3::dexp_inv_left(eta)` (= `dexp_inv(-eta)`) exists (`SE3.h`, since
      `7593a0d`) and all three RKMK call sites use it; nothing negates by hand.
- [x] Ninja header tracking. Re-checked 2026-10-14 in
      `out/build/windows-release`: the cached `msvc_deps_prefix` is the
      Turkish "Not: eklenen dosya:", it matches what cl prints, `ninja -t deps`
      lists the Aetherion headers for every object (611 for
      `test_Replay.cpp.obj`), and touching `EKF.h` schedules exactly the two
      estimation objects that include it. Header edits are tracked. The stale
      binary on 2026-10-13 had another cause (most likely a build dir
      configured with a different prefix than cl printed at build time). If it
      recurs, compare `msvc_deps_prefix` in `CMakeFiles/rules.ninja` with
      cl's `/showIncludes` output before reaching for `--clean-first`.
      `VSLANG=1033` has been in the `windows-base` preset since August; it
      changes nothing here because the prefix was detected in Turkish.

### 7. F16Plant step cost (Hemerion handoff 2026-11-21, Task B)

Hemerion needs the plant to step faster than real time at a 0.01 s
communication step; proposed target p99 <= 5 ms and max <= 10 ms per step on a
GitHub `ubuntu-24.04` runner. Work of 2026-11-22 on `perf/f16plant-step-cost`
(cut from `feba806`), **in the working tree, not committed**.

Measured on Windows 11, MSVC 19.50 `/O2 /Ob2 /DNDEBUG`, CppAD 20250000.3,
Intel i5-10210U laptop; case 11 = FMU defaults, 200 s at 0.01 s (20 000
steps), controls held at trim, turbulence W20 = 8 m/s mapped as Hemerion's
host does (`dryden_low_altitude`, Hemerion `c16a575`), seed 1.

Where a step went at `feba806` (instrumented copy of the integrator, 2 000
steps, 44.7 ms per step): dense Jacobians 41.3 ms (5.654 per step at 7.30 ms),
tape recording 1.10 ms (one per step), zero-order sweeps 0.92 ms, QR 0.41 ms,
real-residual check 0.57 ms, initial guess 0.16 ms, outputs 0.20 ms, Dryden
0.012 ms. Newton took 2.827 iterations per step and called the evaluator
5.654 times: once at the start, 2.827 times at the top of the loop, 1.827
times in the line search (every trial accepted at the first try).

- [x] Newton loop evaluates each point once (`detail::newton_loop`). Evaluator
      calls 5.654 -> 2.827 per step, 44.7 -> 24.4 ms. Bit-identical.
- [x] Evaluators offer `residual()` / `jacobian()` separately; the line search
      judges a trial on its residual. No rejected trial occurs on this
      trajectory, so this alone saves nothing here (24.4 -> 24.1 ms); it is
      what allows `NewtonOptions::report_step_norm = false` (the FMU sets it),
      which drops the Jacobian taken at the converged iterate only to report
      `dx_norm`: Jacobians 2.827 -> 1.976 per step, 24.1 -> 16.5 ms.
      Bit-identical.
- [x] Tape kept across steps (`ParametricCppADResidualJacobian`,
      `TapeParameters.h`): the start pose, start state, time, step length,
      controls, throttle and gust are CppAD dynamic parameters; everything
      else is compared bit for bit and re-records on a difference; a
      comparison that changes re-records as before (F01, N08). Tapes recorded
      1.000 -> 0.0685 per step (0.049 over 20 000 steps), 16.5 -> 12.0 ms (the
      recording was 1.1 ms; the rest is the Taylor memory no longer being
      allocated afresh on every step). Bit-identical.
- [x] Jacobian in one first-order sweep carrying all directions
      (`NewtonOptions::jacobian_single_sweep`, off in the library, on in the
      FMU through the new parameter `solver.jacobian_single_sweep`, default
      1): 12.0 -> 3.4 ms. Bit-identical to CppAD's dense driver on this build;
      asserted in `tests/ODE/test_NewtonEvaluations.cpp`. **Not checked with
      GCC**: if that test fails there, the two drivers differ in round-off on
      that compiler and the FMU default needs a decision.
- [x] DAVE-ML MathML parsed once at load instead of on every evaluation:
      aero policy 0.118 -> 0.05-0.07 ms per call, 3.4 -> 2.9 ms. Bit-identical.

Result, `fmi2DoStep` through FMPy, same machine (`bench_fmu.py`, scratch):

| | mean | p50 | p99 | max |
|---|---|---|---|---|
| `feba806`, turbulence | 43.06 | 42.38 | 73.26 | 273.7 |
| now, turbulence, run 1 | 3.95 | 3.80 | 10.03 | 53.0 |
| now, turbulence, run 2 | 3.29 | 3.08 | 6.74 | 49.1 |
| now, calm | 1.98 | 1.91 | 4.51 | 54.8 |
| now, `solver.jacobian_single_sweep` = 0 | 13.86 | 13.27 | 32.96 | 301.0 |

All in ms. The machine stalls for tens of milliseconds on its own (a 0.2 ms
output block took 48 ms once in the baseline run), so p99 and max here say
more about the laptop than about the plant. **The target is not met on this
machine and nothing was measured on Linux.**

Verified: all 42 outputs at all 20 001 points bit-identical to the `feba806`
FMU in turbulence, calm, and with `solver.jacobian_single_sweep` = 0; the same
over 60 s (6 001 points) with turbulence seed 7 and all four controls moved on
every step. `F16SteadyFlight` (30 s, dt 0.01) and `F16AltitudeChange` (20 s,
dt 0.02) write byte-identical CSVs before and after, so the NESC tables are
untouched. ctest in `out/build/windows-release`: 760/760.

- [ ] Measure on a GitHub `ubuntu-24.04` runner (GCC 13) and run the test
      suite there; see the GCC caveat above.
- [ ] If the target is still missed: the next step changes the arithmetic --
      reuse the Jacobian across Newton iterations or steps (1.98 Jacobians at
      about 0.9 ms each and 2.83 zero-order sweeps at 0.17 ms are what is left
      of a 2.9 ms step). A Jacobian kept across steps would have to be part of
      the FMU state for a restored run to replay bit for bit.
- [ ] `RadauIIA_RKMK_SE3` (no FMU uses it) still records its tape on every
      step; it got the loop changes only.

## ADR-0014: DAVE-ML conformance (started 2026-12-30)

- [x] Strict import (`ValidateDAVEML`, `DAVEMLImportMode::Strict`), import
      profile 1.0, and the embedded check runner (`RunDAVEMLChecks`). The eight
      bundled files import without an exemption. `F16_aero.dml`: 16 shots, 144
      of 144 outputs within 1e-6; `F16_prop.dml`: 9 shots, 54 of 54 within
      1e-5, for double and for a replayed CppAD tape (GCC 13 Release). A 1e-5
      error seeded in `cz`, in the table or in the reference value, fails the
      nominal shot and names the signal.
- [x] Adapters bind their inputs and outputs, with units, at construction; an SI
      request for an unknown unit is an error.
- [x] Legacy mode that reports each fallback.
- [x] Strict import is the default, so every production caller uses it.

## ADR-0019: gravity for spaceflight (started 2026-12-31)

- [x] Spherical-harmonic field (GEM-T1 to 8x8, ICGEM files), gravity policies
      that depend on time, gravity-gradient torque.
- [x] Orbits with the explicit integrator of order 8 (DOP853); implicit steps
      converge at orbital speed and keep their tape.
- [x] Sun and Moon, from arcs of the JPL ephemerides (DE405 for the NASA epoch).
- [x] J2000 to the pole of date, Earth rotation angle from UTC, polar motion.
- [x] Tutorial, how-to guides, reference and explanation for orbits.
- [x] All 26 orbital NASA cases under ADR-0018, at the full hours.
- [ ] The same against every sample of NASA's `Orbital_checkcases.zip`, which has to be downloaded by hand.
- [x] Gravity at the centre of mass when it is not the body origin.
- [x] Drag and sunlight at a point other than the body origin.

## ADR-0020: thermosphere and drag in orbit (done 2027-01-01)

- [x] Marshall Engineering Thermosphere 2.0, without branches; drag policy.
- [x] Compared with NASA's JEOD: 0.8 %, or 0.08 % with its count of the days.
- [x] NASA cases 5, 6, 9 and FULL.
- [x] Solar radiation pressure (ADR-0021).
- [x] Joined to the lower atmosphere for launch and reentry (ADR-0022); the two-stage rocket flies in it.
- [x] Rocket example and FMU with the explicit integrator (ADR-0024): the same flight in 1/47 of the time.
- [x] Solar panels with their own attitude, in the air and in the light (ADR-0023).
- [ ] Light reflected by the Earth.

## ADR-0015: indexed DAVE-ML engine (done 2026-12-31)

- [x] Indexed plan behind `DAVEMLAeroModel`: same bits, 12 times faster.
- [x] `DAVEMLReader` on the plan.
- [x] Slots instead of maps in the adapters and the rocket models.
- [x] Workspace kept by the caller; numbers and constants folded at load;
      `variables()` describes a file.
- [x] Component `Aetherion::DAVEML` with include, link and install checks.
- [x] Load time, memory, allocations and recording cost measured.

## ADR-0017: benchmarks and profiling (started 2026-12-30)

- [x] `benchmarks/`: kernels, step host, `bench.py`, Tracy zones, CI smoke job.
- [x] F16Plant on Linux (two-core VM, GCC 13): p99 2.15 ms per 10 ms step in
      turbulence.
- [ ] A `perf stat` report on a computer that offers hardware counters.
- [x] F16Plant and TwoStageRocket 100 times faster than real time, held by CI (ADR-0025).
- [ ] A fixed machine for regression thresholds.
- [x] `linearize()` (ADR-0011) in the kernels.

## ADR-0008: PX4 bridge (started 2026-12-30)

- [x] `aetherion_px4_bridge` with ideal sensors: flies the F-16 with stock PX4
      v1.18.0 in calm air and in 1.8 m/s RMS turbulence.
- [x] Tuned F-16 airframe file: 20 of 20 seeds within the limits at 2.9 m/s RMS
      (`1e-3`), and no climb at the handover.
- [ ] Other flight conditions and manoeuvres; actuator lag in `F16Plant`.
- [x] Hemerion's sensor and GNC FMUs through a profile (launcher in Hemerion).
- [ ] 1-cosine gust, wind that varies with height, altitude-scheduled turbulence.

## ADR-0007: build without CppAD (done 2026-12-30)

- [x] `AETHERION_WITH_AD=OFF`: no CppAD searched for, linked, installed or asked
      of a consumer. The explicit stepper, the policies, DAVE-ML and the
      estimator remain.
- [x] CI job `ad_free`, include and link checks with negative fixtures.
- [ ] A Newton and trim Jacobian without tapes, if AD-free builds ever need the
      implicit integrators (a separate ADR).

## ADR-0011 and ADR-0012: derivative of a step (started 2026-12-30)

- [x] `linearize()` on `RadauIIA_RKMK_ProductSE3` and `SixDoFStepper`: step,
      status, layout, `A()`, `B()`, `P()`, `forward`, `reverse`. Every F-16
      column agrees with differences of complete steps.
- [x] Gust no longer skipped when it is zero (`AirRelative.h`): the branch hid
      it from the tape. Trajectories unchanged.
- [ ] `linearize()` for `ExplicitRK4` and `RadauIIA_RKMK_SE3`.
- [x] Benchmark in the repository (`step/linearize`).
- [ ] Memory figures.
- [ ] Checkpointing for long adjoint sweeps.
- [ ] Tables with a breakpoint at symmetric trim have no derivative there;
      ADR-0016 (smooth interpolation) decides what to do about it.
