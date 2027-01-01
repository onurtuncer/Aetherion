.. SPDX-License-Identifier: MIT

ADR implementation evidence
===========================

:Audited commit: 9ab8ff37d15303bdd06b4dba5a0321a513f02e8c
:Audit date: 2026-12-08
:Scope: ADR-0001 through ADR-0006
:Method: repository tree, selected implementation and test source inspection, recorded results and GitHub CI metadata; no fresh numerical execution

Decision acceptance is separate from implementation conformance. PRs #141
and #142 were merged with maintainer authorization. No ADR is classified
as fully implemented. Repository paths and line numbers below refer to the
audited commit unless explicitly stated otherwise.

Status definitions
------------------

* Partial: implementation/test evidence exists, but required acceptance
  criteria remain missing or unverified.
* Open: a required capability or enforcement mechanism is absent in the
  inspected configuration.
* Unverified: insufficient evidence; not a pass.
* Complete: all applicable criteria have reproducible reviewed evidence.

Baseline CI
-----------

Both ADR PR heads reported four successful workflows (six jobs): GCC
Release including installed consumer, Windows static build, CMake format,
ASan and UBSan. These were documentation changes, not a new scientific
qualification campaign.

* https://github.com/onurtuncer/Aetherion/pull/141/checks
* https://github.com/onurtuncer/Aetherion/pull/142/checks

At inspection the post-merge main workflows had not completed. The
documentation workflow runs on main; its run was queued at inspection:
https://github.com/onurtuncer/Aetherion/actions/runs/48137320245.
Its outcome is unverified in this snapshot.

Implementation matrix
---------------------

.. list-table::
   :header-rows: 1
   :widths: 16 14 36 34

   * - Decision
     - Status
     - Existing evidence
     - Outstanding acceptance
   * - :ref:`adr-0001`
     - Partial
     - Aggregate target, installed consumer, documented Hemerion artifact
       boundary.
     - Component DAG, independent build/install, optional dependency
       isolation, automated boundary guards, relocation and compatibility.
   * - :ref:`adr-0002`
     - Partial
     - Frame notation, coordinate round trips, basis rotations, spatial
       power invariance, LCI tests.
     - Public frame/unit/epoch inventory, boundary schemas and additional
       relative-motion and covariance verification.
   * - :ref:`adr-0003`
     - Partial
     - SO(3), SE(3), SE_2(3) tests, retraction/error inverse, RK4 and Radau
       convergence.
     - Canonical Math ownership, dexp caller inventory, independent
       two-sided differential/chart tests and domain coverage.
   * - :ref:`adr-0004`
     - Partial
     - Scalar wrappers, CppAD, kept-tape and branch-crossing tests,
       optional generated-code checks.
     - Scalar capability matrix, branch safety and tape lifecycle
       inventory, concurrency and derivative contracts.
   * - :ref:`adr-0005`
     - Partial
     - Stable series, covariance comparisons, short float32 tests,
       documented higher-precision adjudication.
     - Threshold inventory, scale and precision contracts, longer
       qualification and tolerance-change governance.
   * - :ref:`adr-0006`
     - Partial
     - Independent convergence reference, exact-model tests, NASA
       comparisons, golden vectors and CI.
     - Claim-to-evidence register, negative controls, pinned extended
       campaigns, statistical and release gates.

Detailed evidence and gaps
---------------------------

ADR-0001: Modular architecture
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~

* src/CMakeLists.txt:17-52 creates a single STATIC/SHARED Aetherion
  target, links Eigen and CppAD and adds Coordinate, FlightDynamics,
  ODE and Serialization. Independent component exports are absent.
* CMakeLists.txt:91 configures vendor FMI export infrastructure
  independently of the optional FMU build switch. The package config
  (cmake/AetherionConfig.cmake.in:42-47) loads the aggregate exports
  and FMI helper unconditionally. The existing installed consumer
  links the aggregate (tests/InstallConsumer/CMakeLists.txt:23-26).
* Aetherion/Estimation/SE23.h:36-37 and MeasurementModels.h:74-84
  depend on shared ODE/RKMK and Spatial primitives. These are
  extraction candidates, not evidence that estimation requires
  vehicle dynamics.
* tests/Estimation/CMakeLists.txt:21-61 links estimator tests and
  generator targets to the aggregate. Generator ownership remains
  in the test build structure.
* The tree has 156 public-tree headers/inlines. This is a count,
  not a complete include-edge graph. No dependency-boundary
  checker was identified in the inspected tree/workflow names.
  Hemerion's target was not rebuilt.

Open: inventory and classify every include/target edge; extract Math
with forwarding headers, split component targets, isolate optional
dependencies, test independent install and relocation, enforce the
DAG including a negative fixture. Preserve the numerical baseline
and generated-artifact contract.

ADR-0002: Frames and units
~~~~~~~~~~~~~~~~~~~~~~~~~~~

* :doc:`../frames_notation`, :doc:`../unified_notation` and
  :doc:`../sensor_fusion` define reference conventions.
* tests/Coordinate/test_RandomRoundTripConversion.cpp:91 exercises
  ECI/local NED round trips; test_ECEFtoECI.cpp:41-133 tests
  identity, basis rotations and round trips.
* tests/Spatial/test_Power.cpp:102 checks power invariance;
  tests/Estimation/test_ProcessModel.cpp:139 checks LCI mapping,
  gravity and its gradient.

Open: public interface, serialization and FMI frame/unit/epoch
register; audit relative-motion transport, poles, longitude wrap,
quaternion ordering, origins and covariance transformation coverage.
Test gaps with independent oracles. Current evidence does not establish
exhaustive compliance.

ADR-0003: Lie groups and manifolds
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~

* tests/ODE/test_SO3.cpp:42-239 covers identity, known rotations,
  Exp/Log, small angles, near-pi and AD of Log(Exp).
* tests/ODE/test_SE3.cpp:164-282 covers composition, inverse,
  Exp against Eigen, approximate dexp inversion and AD.
* tests/Estimation/test_ProcessModel.cpp:101-182 covers SE_2(3),
  retraction/error inverses and the LI/RI adjoint relation.
* tests/RigidBody/test_ConvergenceOrder.cpp:297-380 contains
  method-independent reference and order-4/order-5 tests.
* Shared SO(3) remains under ODE/RKMK and SE_2(3) under Estimation.
  The covariance chart diagnostic in PR #140 is outside this
  main snapshot and not trajectory-level evidence.

* tests/Math/test_LieJacobians.cpp (2026-12-18): finite-difference oracle
  independent of the library; J_l and J_r of SO(3), SE(3) and SE_2(3) on both
  trivialisations at a nonidentity base point, SE_2(3) translational blocks,
  Exp/Log by group equivalence up to pi, both sides of the 1e-4 switch.
  Mutation check: dropping the negation in SE3::dexp_inv_left fails it.
  Mapping of legacy names and findings: :doc:`0003-inventory`.

* SE3::dexp_inv is now the exact inverse of J_l (closed-form Q, residual below
  1e-10 to 3.1 rad, CppAD tape differentiates through the switches). SO3
  IsRotation and Log_R_checked report invalid input; SE23::Log uses them for
  arithmetic scalars (NaN on an invalid rotation); Log_R itself and the AD path
  are unchanged. The Radau residual calls dexp_inv directly. Details and
  measurements: :doc:`0003-inventory`.

* The scalar helpers in ``Math/Scalar.h`` moved from the namespace
  ``Aetherion::ODE::RKMK::Core`` to ``Aetherion::Math`` (finding 4 of
  :doc:`0003-inventory`); the Math headers no longer name any ODE namespace.
  The old spellings compile through using-declarations in the ODE-side
  forwarding header. ``tools/architecture/check_namespaces.py`` (Architecture
  workflow, with negative controls in ``test_check_namespaces.py``) now fails
  if code in ``Aetherion/Math``, ``src/Math`` or ``Aetherion/Spatial`` names an
  ODE, Dynamics, Environment, Estimation, Replay, FMU or Application namespace;
  run on the tree before the move it reports 19 references, after it 0.

Open: MSVC evidence; extract Math without behavior changes is done under
ADR-0001.

ADR-0004: Scalar genericity and AD
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~

* Aetherion/ODE/RKMK/Core/Scalar.h implements generic AD detection,
  conditional wrappers and safe series.
* tests/ODE/test_Scalar.cpp:100-283 includes near-zero, threshold,
  CppAD and independent integral comparisons.
* tests/ODE/test_RadauKeptTape.cpp:175-284 covers kept vs fresh tape,
  branch crossing, changed constants, copy isolation and stale-tape
  rejection; test_RadauBranchCrossing.cpp:61-87 covers branch crossings.
* tests/Estimation/test_ProcessModel.cpp:244-313 compares discrete
  transition with finite differences and exercises CppAD.
* tests/Estimation/codegen/test_EkfCodeGen.cpp:291-438 tests hash,
  reference values, AD derivatives, golden replay, provenance and
  a negative perturbation. It is conditional on optional codegen;
  ordinary CI does not prove that these tests executed.

Open: per-kernel scalar capability matrix, active conversion and
branch audit, inactive expression safety, tape ownership and
invalidation, qualified concurrency and optional-configuration CI.

ADR-0005: Numerical precision
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~

* tests/ODE/test_Scalar.cpp:100-129 covers series and threshold
  continuity.
* tests/Estimation/test_CovarianceForm.cpp:168-208 compares Joseph
  and square-root forms and short float32 behavior.
* :doc:`../sensor_fusion` records ill-conditioned covariance,
  higher-precision comparisons and equilibrated rank-revealing
  factorization. These are historical experiments, not fresh runs.
* Aetherion/Estimation/EKF.h:41 explicitly documents omitted
  covariance reset; issue #139 remains open. (Since 2026-12-27 the reset is
  an option, and since 2026-12-28 the default: :ref:`adr-0009`.)

Open: threshold inventory by purpose, units and scale; qualified
floating-point modes; rank/reconstruction across scales; longer
float32 qualification; reviewable tolerance changes. Agreement
of filters does not establish physical consistency.

ADR-0006: Verification and validation
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~

* tests/RigidBody/test_ConvergenceOrder.cpp:261-387 contains exact
  constant-twist, self- and independent-reference convergence checks.
* tests/Estimation/test_EKF.cpp:241-298 includes exact-start and
  paired-convention synthetic checks. The broad NEES/NIS thresholds
  at lines 206-211 are regression checks, not a calibrated
  independent-seed statistical acceptance campaign.
* tests/Estimation/codegen/test_EkfCodeGen.cpp:364 deliberately
  perturbs a generated result to test defect detection.
* :doc:`../examples/index`, :doc:`../rkmk`, :doc:`../sensor_fusion`
  and :doc:`../codegen` describe prior scientific evidence.
  No new numerical campaigns were run in this audit.
* Issue #139 remains unresolved:
  https://github.com/onurtuncer/Aetherion/issues/139.
  Golden vectors and benchmark comparisons are not independent
  experimental validation.

Open: claim-to-evidence register with equations, assumptions, test
locations, commands, versioned datasets and environment; tiered
verification and release gates; critical negative controls; calibrated
statistical acceptance. Explicitly record stale and failed evidence.

Prioritized implementation backlog
----------------------------------

.. list-table::
   :header-rows: 1
   :widths: 12 48 40

   * - Priority
     - Work item
     - Exit evidence
   * - P0
     - Include/target dependency inventory (0001, 0003).
     - Machine-readable graph, classified edges and negative fixture.
   * - P0
     - Mathematical convention inventory (0002, 0003).
     - Frame/unit/epoch and dexp caller tables; tests linked per contract.
   * - P0
     - Extract foundational Math (0001, 0003, 0004).
     - Independent target, forwarding headers, isolated tests, unchanged
       numerical regressions.
   * - P1
     - Scalar and tolerance registers (0004, 0005).
     - Declared capabilities, scale rationale, branch and precision tests.
   * - P1
     - Complete component isolation (0001).
     - Linux/Windows build and relocatable install evidence; no
       prohibited edges or optional dependency leakage.
   * - P1
     - Claim-to-evidence register and verification gates (0006).
     - Versioned commands/data, CI links, negative controls and
       explicit unverified claims.
   * - Parallel
     - Existing numerical consistency investigation (#139).
     - Separate numerical evidence and review; architecture-only
       changes do not claim resolution.

Progress since the audited commit
---------------------------------

* P0 inventories: :doc:`inventory`. The include-boundary check and its negative
  fixtures (``tools/architecture``) cover include edges only.
* P0 Math extraction (ADR-0001 step 2, ADR-0003, ADR-0004): SO(3)/SE(3) Lie
  primitives, the scalar/AD layer and SE_2(3) moved to ``Aetherion/Math`` and
  ``src/Math`` and are built as ``Aetherion::Math``, which ``Aetherion::Aetherion``
  links. Namespaces, algorithms and the Spatial headers are unchanged;
  forwarding headers remain at the old paths. Evidence recorded on the
  implementing PR: Math has no outgoing include edge in the boundary check;
  a Math-only test and a forwarding-header test pass; the existing suite
  matches the pre-change run (see the PR); a relocated install builds a
  consumer that links only ``Aetherion::Math``.
* P0 Estimation/Dynamics split (ADR-0001 steps 2-3): ``Aetherion::Environment``
  (Coordinate sources), ``Aetherion::Dynamics`` (Serialization/DAVEML sources)
  and the header-only ``Aetherion::Estimation`` are separate exported targets;
  ``Aetherion::Aetherion`` is now an INTERFACE aggregate over them and the
  legacy ``FindAetherion`` fallback locates the component libraries. Configure
  fails if Estimation, Environment or Math reaches a forbidden target through
  its link interface (``cmake/AetherionComponents.cmake``). The estimation,
  environment, coordinate and spatial tests link only their own component.
  Evidence recorded on the implementing PR: those test targets build without
  building Dynamics; the full suite matches the pre-change run; a relocated
  install builds consumers of ``Aetherion::Aetherion`` and of
  ``Aetherion::Estimation`` alone.
* Component-aware ``find_package(Aetherion [REQUIRED] [OPTIONAL_COMPONENTS]
  COMPONENTS Math Environment Estimation Dynamics)``: unknown components are
  rejected, optional ones skipped, and no COMPONENTS keeps the old behaviour.
  All targets are still imported from one export file, so a consumer sees
  every ``Aetherion::<Component>`` target but links only what it names.
  ``tests/InstallConsumer`` checks the components and an Estimation-only
  consumer on the relocated install.
* P0 Replay, FMU adapters, SE23 and the Dynamics option: ``Aetherion::Replay`` is a
  header-only exported target over Estimation (also a ``find_package`` component);
  the three FMU adapters link ``Aetherion::Dynamics`` instead of the aggregate and
  the plant FMUs build as the group ``AetherionPlantFMUs``; configure fails if a
  core component reaches the FMI infrastructure. ``AETHERION_BUILD_DYNAMICS=OFF``
  gives an estimator-only tree: no Dynamics, simulation, FMU, example or
  dynamics-test targets, no ecos download and no fmu4cpp configuration unless an
  install is requested. ``SE23`` now lives in ``Aetherion::ODE::RKMK::Lie`` beside
  ``SO3`` and ``SE3``; the ``Aetherion::Estimation::SE23`` alias and
  ``<Aetherion/Estimation/SE23.h>`` were removed in v0.21.0, so ``SE23`` is only
  reachable as ``Aetherion::ODE::RKMK::Lie::SE23`` from ``<Aetherion/Math/SE23.h>``. Evidence recorded on the
  implementing PR: the estimator-only tree builds and passes its 189 tests; the
  all-options tree builds and matches the earlier test results; relocated installs
  of both configurations build their consumers; ``Dynamics`` is rejected as a
  required component of the Dynamics-off install and skipped when optional.
* Estimator-only CI (``.github/workflows/estimator_only.yml``): configures
  with ``AETHERION_BUILD_DYNAMICS=OFF`` on a checkout without submodules,
  rejects Dynamics, ecos, simulation and plant-FMU build targets, builds, runs
  the tests, installs, relocates the prefix and builds
  ``tests/InstallConsumer/EstimationOnly`` against it. Reproduced locally
  (189/189 tests, consumer runs, a full install fails the consumer's
  Dynamics-absent check). The Linux job has since run on GitHub and passed on
  main at the merge of PR #161 (b1c876e, run 49893120284, 2026-12-16), together
  with the GCC Release, Sanitizers, IWYU, Clang-Tidy and CMake workflows. A
  second job, ``estimator-only-windows``, repeats the same steps with MSVC
  (preset ``release``, Ninja). It has since run and passed on main at
  ``162e32b`` (run 50611178550, 2026-12-20, MSVC 19.52.37032): every step
  succeeded, including the check that no Dynamics, ecos, FMU-model or
  simulation target exists, 234 of 234 tests, install and relocation, the
  Estimation-only consumer built and run against the moved prefix, and the
  component-isolation check of the moved installation.
  https://github.com/onurtuncer/Aetherion/actions/runs/50611178550
* ADR-0001 step 4 and link-direction enforcement: the estimator generators
  (``generate_ekf_c``, ``generate_estimation_cg``) and the models they tape moved
  from ``tests/Estimation/codegen`` to ``tools/estimator_codegen`` with unchanged
  target names and command lines; the tests that run them stay in
  ``tests/Estimation/codegen``. The generators link ``Aetherion::Estimation``
  (through the interface target ``aetherion_estimator_maps``) and CppADCodeGen, not
  the aggregate. ``Aetherion::FMU`` is an exported INTERFACE component over the
  fmu4cpp base library and a ``find_package`` component; it links no plant and no
  estimator. All link-direction rules are one function,
  ``aetherion_check_component_graph()`` (``cmake/AetherionComponents.cmake``),
  called when the component targets exist and again over the finished graph; it
  covers core -> FMI, FMI -> Dynamics/Estimation/Replay/aggregate and the host
  tools. The earlier guards named the ``aetherion_fmu4cpp_*`` wrappers before they
  existed and so could not fire; that gap is closed. Negative controls:
  ``tools/architecture/test_link_guards.py`` configures a stub graph
  (``tools/architecture/link_fixtures``) with the permitted edges, which must pass,
  and with eight forbidden edges, direct and transitive, each of which must fail
  with the ADR-0001 message; disabling the core -> FMU guard makes two of them
  fail. The ``Architecture`` workflow runs it. Evidence from a local run
  (GCC 13.3, Ninja, Release, system CppAD 2024, CppADCodeGen from
  coin-or/CppADCodeGen, vcpkg off): the estimator-only tree
  (``AETHERION_BUILD_DYNAMICS=OFF``) passes 189/189 tests; with
  ``AETHERION_WITH_CPPADCG=ON`` it passes 198/198, including the generated-C
  tests, the golden-vector replay and ``estimation_generated_code_not_published``;
  its relocated install builds the Estimation-only consumer, which also requests
  ``FMU``; the Dynamics-on tree with FMUs and install builds, and its relocated
  install builds the full consumer, including ``find_package(... COMPONENTS FMU)``
  and the FMU built by ``generateFMU()``. The Dynamics-on test suite, the
  examples and the generator in a Dynamics-on tree were not run.
* Include-edge cleanup: the seven baselined include edges are gone and
  ``tools/architecture/baseline_violations.json`` is empty (339 files, 1162 edges,
  0 forbidden). The aggregate may depend on Application (it is the legacy client
  umbrella over the entry-point headers). The vehicle models the plant FMUs build
  on moved into Dynamics, with forwarding headers at the old paths, and the
  rocket stage model and simulator instantiation are now compiled into
  ``Aetherion::Dynamics`` instead of being listed in the example, the test and
  the FMU CMake files (see ``inventory.rst``). No file is classified by name any
  more. A new check rejects a plant FMU CMake file that compiles a source from
  ``src/Examples`` or ``src/Simulation``; adding such a line made it fail.
  Local run of the Dynamics-on tree with tests, examples, simulation and FMUs
  (GCC 13.3, Ninja, Release, vcpkg off, ecos submodule, libtbb installed for the
  ecos feed-through test): everything builds and 782 of 782 tests pass, including
  the rocket stage-event tests, the F-16 tests and the two tests that still include
  the old ``Simulation/Snapshot1.h`` and ``Snapshot2.h`` paths through the
  forwarding headers; the relocated install contains the three FMUs and builds the
  full consumer. The estimator-only configuration still configures. I did not
  re-run the estimator-only build, the codegen tree or the FMU co-simulation
  scenarios, and there was no pre-change run of the same tree to compare counts
  against.
* Dynamics-alone consumer: ``tests/InstallConsumer`` now builds and runs
  ``aetherion_dynamics_consumer``, linked against ``Aetherion::Dynamics`` and not
  the aggregate, and asserts from the installed package that the link closure of
  ``Aetherion::Dynamics`` is itself, Math and Environment (it reaches no
  Estimation, Replay, FMU or aggregate) and that the closure of
  ``Aetherion::Replay`` reaches no Dynamics, FMU or aggregate. Against a relocated
  full install the closures print as ``Dynamics;Math;Environment`` and
  ``Replay;Estimation;Math;Environment``; adding ``Aetherion::Estimation`` to
  Dynamics' link libraries in a copy of the installed targets file made the
  configure step fail. ``linux.yml`` runs the new executable. Finding (v0.20): the
  installed package defined every installed target whatever components were requested
  (``find_package(Aetherion COMPONENTS Dynamics)`` also left ``Aetherion::Estimation``
  defined), so independence was a property of the link closures and of the checker,
  not of what ``find_package`` loaded. Resolved in v0.21.0: the install has one export
  file per component (``Aetherion<Component>Targets.cmake``, plus
  ``AetherionFMUTargets.cmake`` and ``AetherionAggregateTargets.cmake``) and
  ``AetherionConfig.cmake`` loads the requested components and their dependencies,
  dependencies first, and the aggregate ``Aetherion::Aetherion`` only when no
  ``COMPONENTS`` are named. ``tests/InstallConsumer/check_component_isolation.py``
  configures ``tests/InstallConsumer/ComponentIsolation`` once per request against a
  relocated install and requires that exactly the expected targets exist; ``linux.yml``
  and ``estimator_only.yml`` run it. Evidence is limited: the export and config logic
  was exercised on a stub project with the same export-set layout and the config
  text taken verbatim from this tree (all requests, repeated and optional calls,
  Dynamics present and absent), and the checker fails 8 of its cases when the config
  is made to load everything. It was not run against a real Aetherion install and the
  CI workflows have not run on these changes. A consumer that names ``COMPONENTS``
  and uses ``generateFMU()`` or ``Aetherion::Aetherion`` must now ask for ``FMU``
  or name no components.
* Hemerion and behaviour preservation (local, Dec 2026): Hemerion's committed
  ``modules/gnc/src/hemerion_ekf.c`` and ``.h`` (right-invariant, nav-baro-gnss16,
  hash ``0x9eb76d407a6991d9``, generated at Aetherion ``eb787c2``) were regenerated
  with the moved ``generate_ekf_c`` (CppADCodeGen built from its GitHub master,
  the version string passed as 2.5.0, banner reconstructed from the file header)
  and are byte-identical. The TwoStageRocket and F16Plant FMUs built after the
  relocation have the same ``modelDescription.xml`` (GUID and date ignored) as
  those built before it, and co-simulating each under FMPy (rocket: 150 s at 0.5 s;
  F-16 plant: 20 s) gives identical outputs on every channel (maximum absolute
  difference 0.0). Hemerion's own CI builds Aetherion at its pin, ``49e75b8``
  (v0.18.2), so it is unaffected until that pin moves; its integration gate
  (plant FMU, Hemerion sensor FMUs, EKFReplay) was not run against current
  Aetherion.
* The MSVC/Windows estimator-only acceptance item of ADR-0001 is closed by the
  green ``estimator-only-windows`` run above (main ``162e32b``, run 50611178550).
* Still open for ADR-0001: before the Hemerion pin is bumped, Hemerion's
  integration gate against the new Aetherion. The Linux and Windows
  estimator-only jobs and the unchanged workflows are green on main (see above).

* MSVC/Windows regression run (local, 2026-12-22): branch ``chore/adr-conformance``
  (main ``162e32b`` plus the scalar-namespace move, the removal of the stale
  conversion copy and the gravity frame-contract comments), preset ``release``
  (Ninja, Release, MSVC 19.51.36246, vcpkg ``x64-windows-static-md``), clean
  build, ``ctest --preset release -j 8``: 836 of 836 tests pass, including the
  Math, Lie-Jacobian, frame-convention, chart, estimation and RKMK convergence
  tests named as MSVC-pending in ADR-0002 and ADR-0003 and in the inventories.
  This is the full Dynamics-on tree, not the estimator-only configuration, so
  it does not close the ``estimator-only-windows`` CI item. No unmodified-main
  MSVC run was made alongside it to compare against (that build ran out of
  disk), so it shows the tree passes on MSVC, not that the counts are
  unchanged.

Updating this record
--------------------

Update evidence when relevant implementation PRs merge. Pin the audited
commit, link actual results and record remaining criteria. A design,
test file or unrelated green workflow does not close a criterion.
Keep historical snapshots or commit links to distinguish regressions
from prior gaps.
