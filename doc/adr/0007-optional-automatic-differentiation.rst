.. SPDX-License-Identifier: MIT
.. _adr-0007:

ADR-0007: Optional automatic differentiation (AETHERION_WITH_AD)
================================================================

:Status: Accepted, implemented (see :ref:`adr-0007-status`)
:Date: 2026-12-21
:Depends on: :ref:`adr-0001`, :ref:`adr-0004`
:Amends: :ref:`adr-0004` (CppAD becomes a build capability, not a hard dependency)

Context
-------

CppAD is currently a mandatory dependency. ``cmake/Dependencies.cmake``
calls ``find_package(CppAD MODULE REQUIRED)``, ``Aetherion::Math`` links
``CppAD::cppad`` PUBLIC, the aggregate target links it again, the install
rules ship CppAD headers and ``cppad_lib``, and ``AetherionConfig.cmake``
requires it from every consumer. ``Aetherion/Math/Scalar.h`` includes
``<cppad/cppad.hpp>`` unconditionally, so every translation unit that
touches a scalar helper pulls in CppAD.

Most of the library does not need a tape at run time. Environment,
Lie-group, spatial-algebra and aerodynamic kernels are scalar-templated
(ADR-0004) and are complete with ``S = double``. Estimator Jacobians are
produced on the host by CppADCodeGen and compiled as plain C, which the
filter evaluates without CppAD. Only a few components record and
evaluate tapes at run time: the Newton solver behind the implicit
Radau IIA RKMK integrators, ``TrimSolver``, the F16Plant FMU trim step
and the AD instantiations in DAVE-ML and SE(3).

Forces:

* Embedded and firmware consumers (Hemerion: STM32/FreeRTOS) want the
  double-precision kernels and generated estimator code without a
  heap-heavy AD runtime, its thread-local tape state or ``cppad_lib``.
* Light consumers (FMU-free estimator builds, the ``AETHERION_BUILD_DYNAMICS=OFF``
  tree, Python bindings, teaching use) pay for CppAD in configure time,
  compile time and packaging, and inherit its EPL-2.0 / GPL-2.0-or-later
  licensing next to Aetherion's MIT licence.
* Two different include tests already exist. ``Math/Lie/Math.h`` and
  ``SE3.cpp`` use ``__has_include(<cppad/cppad.hpp>)`` while ``Scalar.h``
  includes CppAD unconditionally. ``__has_include`` reports whether a
  header is present, not whether the build links CppAD. Two translation
  units could therefore see different trait specialisations, which risks
  ODR violations.

Decision
--------

* Add ``option(AETHERION_WITH_AD "Build with CppAD automatic
  differentiation" ON)`` to ``cmake/AetherionOptions.cmake``. The default
  build is unchanged.
* With ``AETHERION_WITH_AD=OFF``:

  - CppAD is not searched for, linked, installed or required by
    ``AetherionConfig.cmake``. The ``cppad`` vcpkg dependency moves to a
    default-on manifest feature (``ad``), so it can be left out.
  - ``AETHERION_WITH_CPPADCG=ON`` is a configure-time ``FATAL_ERROR``.
    Code generation is a host-side activity and needs an AD build. Its
    *generated* C still compiles and runs in an AD-free consumer.
  - Components that record tapes at run time are not built, and their
    headers fail at compile time with a ``static_assert`` that names this
    option. This applies to the implicit Radau IIA integrators and their
    Newton solver, ``TrimSolver``, the F16Plant FMU and the examples or
    FMUs that trim. The explicit RK4 RKMK integrators, Math, Environment,
    Estimation and Replay remain available.
  - The option summary prints the components disabled for this reason,
    following the existing ``AETHERION_BUILD_DYNAMICS`` pattern.

* One source of truth: a generated, installed header
  ``Aetherion/Config.h`` defines ``AETHERION_HAS_AD`` as ``0`` or ``1``.
  Every AD-aware header includes it and uses ``#if AETHERION_HAS_AD``.
  Replace ``__has_include(<cppad/...>)`` everywhere in ``Aetherion/`` and
  ``src/``. Never use a ``-D`` flag that a consumer could set differently.
* Scalar traits live in one place (``Math/Scalar.h``). The
  ``is_cppad_ad`` specialisations, ``cppad_eigen.hpp`` NumTraits and the
  CppAD branches of ``sin_s``/``condexp_*`` etc. are compiled only when
  ``AETHERION_HAS_AD``. The duplicate ``is_ad`` trait in
  ``Math/Lie/Math.h`` merges into it. Kernels stay scalar-templated, so
  call sites do not change. ``if constexpr`` keeps the double path free of
  any CppAD symbol.
* Explicit template instantiations for ``CppAD::AD<double>`` (SE(3),
  DAVE-ML ``evaluate``/``evaluateRaw``) are guarded by the same macro.
* The installed package records the choice. ``AetherionConfig.cmake``
  sets ``Aetherion_WITH_AD`` and calls ``find_package(CppAD)`` only when it
  is ``ON``. A consumer that asks for an AD-dependent target from an AD-free
  install gets a configure error, not a link error.
* No silent fallback. An AD-free build does not replace tape Jacobians
  with finite differences. If a finite-difference or analytic Jacobian
  backend for Newton/trim is wanted later, it is a separate ADR, and it
  must be verified under ADR-0004/ADR-0006 like any other derivative
  source.

Alternatives and consequences
-----------------------------

*Keep CppAD mandatory.* This is the simplest option, but every embedded or
lightweight consumer carries an AD runtime it never calls, and the
``__has_include`` inconsistency stays.

*Header-presence detection only (``__has_include``).* No new option is
needed, but the configuration then depends on what happens to be on the
include path, not on what is linked. This is the ODR hazard described
above, so it is rejected.

*Abstract AD backend (CppAD, autodiff, Enzyme, … behind one interface).*
Swapping backends would become possible, but this needs a large
redesign of tape ownership (ADR-0004) for a need nobody has stated. It is
deferred. The trait layer chosen here does not block it.

*Finite-difference fallback when AD is off.* This keeps the implicit
integrators and trim available everywhere. However, it silently changes
derivative accuracy, Newton convergence and the trajectories in a way
users cannot see from the build. If wanted, it should be a named, verified
backend (see Decision), not the default behaviour of a flag.

Consequences:

* Easier: Hemerion and other embedded consumers can use the Math,
  Environment and Estimation kernels and generated Jacobians with no
  CppAD. The install package is smaller and has a clear licence story for
  AD-free builds. The ``AETHERION_BUILD_DYNAMICS=OFF`` tree can become
  fully AD-free.
* Harder: there is a second configuration to keep green. Contributors
  must guard any new tape-recording code and AD instantiation with
  ``AETHERION_HAS_AD``. Tests are split into AD-only and AD-agnostic sets.
* Revisit: a non-tape Newton/trim Jacobian backend, and whether stiff
  dynamics should be available in AD-free builds.

Acceptance and enforcement
--------------------------

* CI adds an ``AETHERION_WITH_AD=OFF`` job (configure, build, test,
  install and ``tests/InstallConsumer``) in which CppAD is *absent* from
  the toolchain and vcpkg tree, so a stray include fails the build.
* The include-boundary check in ``tools/architecture`` gains a rule: with
  AD off, no ``<cppad/...>`` include is reachable from any built target.
  Its link fixtures check that no target links ``CppAD::cppad``.
* AD-only tests (tape reuse, Jacobian comparisons, Radau, trim, codegen)
  are registered only when ``AETHERION_HAS_AD``. Double-path tests run in
  both configurations and must give bitwise-identical results for the
  same compiler and flags, which shows the flag does not change
  ``double`` numerics.
* Including a guarded header in an AD-free build fails at compile time
  with a message naming ``AETHERION_WITH_AD``. A negative compile test
  covers this.
* Review rejects new ``__has_include(<cppad/...>)`` checks, unguarded
  ``CppAD::`` uses outside AD-only components, and AD-free code paths that
  quietly substitute a different derivative method.

Evidence: see the next section.

.. _adr-0007-status:

Implementation status
---------------------

2026-12-30 (:doc:`../howto/build_without_ad`):

* ``AETHERION_WITH_AD``, ``<Aetherion/Config.h>``, the vcpkg feature ``ad`` and
  the installed ``Aetherion_WITH_AD`` are as decided. No ``__has_include`` test
  for CppAD is left. The option is declared in ``cmake/VcpkgToolchain.cmake``,
  not in ``AetherionOptions.cmake``, because the vcpkg feature is chosen before
  ``project()``.
* ``SixDoFStepper`` stays available with the explicit integrator. Only its
  default is refused, by a ``static_assert``.
* The other AD-only headers stop with ``#error`` (``Math/RequireAD.h``) rather
  than ``static_assert``: a missing ``cppad.hpp`` ends the compilation before a
  ``static_assert`` would be reached.
* ``find_package`` accepts ``AD`` as a component, which fails on an AD-free
  installation.
* ``check_dependencies.py`` rejects a CppAD include that an AD-free build would
  reach, and ``aetherion_check_component_graph()`` rejects a link to
  ``CppAD::cppad``. Both have negative fixtures.
* The job ``ad_free`` builds, tests, installs and consumes the tree on a machine
  without CppAD, including two sources that must not compile.

Results (GCC 13 Release): 692 tests pass without CppAD and 881 with it. A
consumer of each installation, which steps a tumbling body for a second with the
explicit integrator and evaluates the atmosphere and the aerodynamic force,
prints the same bits. With CppAD, six example trajectories and the F-16 FMU, calm
and in turbulence, are identical to those before the change. One test,
``test_feedthrough_ecos``, could not be linked on that machine and is left to CI.
