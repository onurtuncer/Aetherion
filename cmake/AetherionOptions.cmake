# ------------------------------------------------------------------------------
# Project: Aetherion Copyright (c) 2025-2026, Onur Tuncer, PhD, Istanbul Technical University
#
# SPDX-License-Identifier: MIT License-Filename: LICENSE
# ------------------------------------------------------------------------------
# AetherionOptions.cmake
#
# Central registry for all user-facing CMake build options. Include this file early in the root CMakeLists.txt, before
# any add_subdirectory() calls, so all options are defined when subdirectories are processed.
#
# Usage (root CMakeLists.txt): include(cmake/AetherionOptions.cmake)
#
# Override from command line: cmake -DAETHERION_BUILD_TESTS=OFF -DBUILD_DOCS=ON ..
# ------------------------------------------------------------------------------

include_guard(GLOBAL)

# ==============================================================================
# Build Targets
# ==============================================================================

# Default to ON only when Aetherion is the top-level project (a standalone build/CI run). When pulled in via
# FetchContent/add_subdirectory as a dependency of another project, these default to OFF so consuming that project
# doesn't unexpectedly pull in Aetherion's own test suite, examples, and data-driven demos. A consumer can still opt in
# explicitly with -DAETHERION_BUILD_TESTS=ON etc.
option(AETHERION_BUILD_TESTS "Build the Aetherion unit and integration test suite (requires CTest)"
       ${PROJECT_IS_TOP_LEVEL})

option(
  AETHERION_BUILD_DYNAMICS
  "Build Aetherion::Dynamics (rigid-body dynamics, integrators, serialization) and everything that needs it: \
the simulation layer, FMUs, examples and the dynamics tests. OFF gives an estimator-only tree (Math, Environment, \
Estimation, Replay)."
  ON)
option(AETHERION_BUILD_DAVEML "Build Aetherion::DAVEML, the DAVE-ML import and evaluation engine (ADR-0015). Dynamics \
needs it; without Dynamics it can be built on its own." ${AETHERION_BUILD_DYNAMICS})
option(AETHERION_BUILD_SIMULATION "Build the Aetherion application layer" ${PROJECT_IS_TOP_LEVEL})

option(AETHERION_BUILD_EXAMPLES "Build the example executables under src/Examples" ${PROJECT_IS_TOP_LEVEL})

option(BUILD_DOCS "Build Sphinx/Doxygen documentation. When ON, only the doc target \
is configured and all other targets are skipped (early return in root)." OFF)

# ==============================================================================
# Library Configuration
# ==============================================================================

option(AETHERION_BUILD_SHARED "Build Aetherion as a shared library instead of a static library" OFF)

option(AETHERION_INSTALL "Generate install rules for the Aetherion library and headers" OFF)

# Path to a pre-built Sphinx HTML tree (containing index.html) to bundle into the install/ package output, e.g. produced
# by a separate `doc/` build. Empty means no docs are installed.
set(AETHERION_DOCS_HTML_DIR ""
    CACHE PATH "Pre-built Sphinx HTML documentation to install alongside the library (see AETHERION_INSTALL)")

# ==============================================================================
# FMU / fmu4cpp Integration
# ==============================================================================

option(AETHERION_BUILD_FMUS
       "Build the FMU targets under src/FMU (F16Plant, F16Autopilot, TwoStageRocket, DraglessSphere). \
The FeedThrough smoke-test FMU is built as part of AETHERION_BUILD_TESTS." ${PROJECT_IS_TOP_LEVEL})

option(AETHERION_BUILD_PX4_BRIDGE "Build aetherion_px4_bridge, which flies a plant FMU with PX4 SITL (ADR-0008). \
Needs AETHERION_BUILD_FMUS=ON and the ecos submodule." OFF)

# Passed through to the fmu4cpp vendor subdirectory.
option(FMU4CPP_BUILD_TESTS "Build fmu4cpp's own internal tests (vendored; should normally be OFF)" OFF)

option(FMU4CPP_TESTS "Alias guard for fmu4cpp test option (vendored; keep OFF)" OFF)

option(FMU4CPP_MSVC_STATIC_CRT "Link fmu4cpp against the static MSVC runtime (/MT) instead of the \
dynamic one (/MD). Applies to MSVC builds only." ON)

# ==============================================================================
# Developer / CI Options
# ==============================================================================

option(ENABLE_STATIC_ANALYSIS "Run cppcheck static analysis as part of the build (requires cppcheck \
to be installed and visible on PATH)" OFF)

option(AETHERION_ENABLE_COVERAGE "Instrument the build for code coverage reporting (GCC/Clang only). \
Used by the coverage CI workflow." OFF)

option(AETHERION_ENABLE_MUTATION_TESTING "Enable the Clang 19/Mull replay mutation pilot" OFF)

option(AETHERION_WARNINGS_AS_ERRORS "Treat all compiler warnings as errors (-Werror / /WX). \
Recommended for CI; avoid enabling in end-user builds." OFF)

# The paper studies (RKMK convergence order against a fine reference, 600 s constraint drift, the manifold factorial,
# the Dryden spectra) are Catch2 cases tagged [.paper]: hidden, so the default suite runs only their short smoke
# versions. ON registers them with CTest under the label "paper"; the nightly paper workflow runs them in Release.
option(AETHERION_PAPER_TESTS "Register the [.paper] studies with CTest (label: paper). Slow; use a Release build." OFF)

# ADR-0017. Independent of each other and of the tests; neither tool is needed by an installed package.
option(AETHERION_BUILD_BENCHMARKS "Build the benchmark programs under benchmarks/ (downloads Google Benchmark)" OFF)

option(AETHERION_ENABLE_TRACY "Compile trace zones for the Tracy profiler into the library and the FMUs (downloads \
Tracy). For tracing only: measure times in a build without it." OFF)

# ==============================================================================
# Derived / Enforced Constraints
# ==============================================================================

# fmu4cpp vendored tests must always be suppressed from Aetherion's build. Force these (Aetherion-namespaced options
# only) regardless of what a parent project or cache may have set. BUILD_TESTING itself is deliberately NOT forced here
# -- it's a global CMake convention variable shared with the consuming project's own CTest setup when Aetherion is
# pulled in via FetchContent/add_subdirectory. It is instead shadowed locally, directory-scoped and without CACHE, right
# around the specific vendored add_subdirectory() calls that need it suppressed (see root CMakeLists.txt and
# cmake/Dependencies.cmake).
set(FMU4CPP_BUILD_TESTS OFF CACHE BOOL "" FORCE)
set(FMU4CPP_TESTS OFF CACHE BOOL "" FORCE)

if(AETHERION_ENABLE_MUTATION_TESTING AND (NOT AETHERION_BUILD_TESTS OR BUILD_DOCS))
  message(FATAL_ERROR "Mutation testing requires AETHERION_BUILD_TESTS=ON and BUILD_DOCS=OFF.")
endif()

if(AETHERION_ENABLE_TRACY AND AETHERION_INSTALL)
  message(FATAL_ERROR "AETHERION_ENABLE_TRACY=ON builds an instrumented library that must not be installed or shipped. \
Configure without AETHERION_INSTALL.")
endif()
if(AETHERION_BUILD_DYNAMICS AND NOT AETHERION_BUILD_DAVEML)
  message(FATAL_ERROR "AETHERION_BUILD_DYNAMICS=ON needs AETHERION_BUILD_DAVEML=ON: the F-16 and the two-stage rocket \
are DAVE-ML models.")
endif()
if(AETHERION_BUILD_BENCHMARKS AND NOT (AETHERION_BUILD_DYNAMICS AND AETHERION_WITH_AD))
  message(FATAL_ERROR "AETHERION_BUILD_BENCHMARKS=ON needs AETHERION_BUILD_DYNAMICS=ON and AETHERION_WITH_AD=ON: \
the kernels measure the implicit step and its tapes.")
endif()

if(AETHERION_BUILD_PX4_BRIDGE AND NOT (AETHERION_BUILD_FMUS AND AETHERION_BUILD_DYNAMICS AND AETHERION_WITH_AD))
  message(FATAL_ERROR "AETHERION_BUILD_PX4_BRIDGE=ON needs AETHERION_BUILD_FMUS=ON, AETHERION_BUILD_DYNAMICS=ON and \
AETHERION_WITH_AD=ON: the bridge drives the plant FMUs.")
endif()

# Coverage instrumentation requires tests to be built.
if(AETHERION_ENABLE_COVERAGE AND NOT AETHERION_BUILD_TESTS)
  message(WARNING "[Aetherion] AETHERION_ENABLE_COVERAGE=ON has no effect when \
AETHERION_BUILD_TESTS=OFF. Enabling tests automatically.")
  set(AETHERION_BUILD_TESTS ON CACHE BOOL "" FORCE)
endif()

# ==============================================================================
# Summary
# ==============================================================================

# Components that record tapes at run time (ADR-0007). The simulation layer, its examples and the plant FMUs step with
# the implicit Radau IIA integrator.
if(NOT AETHERION_WITH_AD AND AETHERION_BUILD_DYNAMICS)
  message(
    STATUS "[Aetherion] Disabled because AETHERION_WITH_AD=OFF: Radau IIA integrators, SixDoFStepper, TrimSolver, "
           "TwoStageRocketSimulator, FMUs F16Plant and TwoStageRocket, examples except EkfReplay")
endif()

if(NOT AETHERION_BUILD_DYNAMICS)
  foreach(_aetherion_option AETHERION_BUILD_SIMULATION AETHERION_BUILD_FMUS AETHERION_BUILD_EXAMPLES)
    if(${_aetherion_option})
      message(STATUS "[Aetherion] ${_aetherion_option} needs Dynamics: disabled because AETHERION_BUILD_DYNAMICS=OFF")
      set(${_aetherion_option} OFF CACHE BOOL "Disabled: AETHERION_BUILD_DYNAMICS=OFF" FORCE)
    endif()
  endforeach()
  unset(_aetherion_option)
endif()

message(STATUS "--------------------------------------------------------------")
message(STATUS "  Aetherion build configuration")
message(STATUS "--------------------------------------------------------------")
message(STATUS "  Version                  : ${PROJECT_VERSION}")
message(STATUS "  Build type               : ${CMAKE_BUILD_TYPE}")
message(STATUS "  C++ standard             : 23")
message(STATUS "")
message(STATUS "  Build targets")
message(STATUS "    Shared library         : ${AETHERION_BUILD_SHARED}")
message(STATUS "    Automatic diff. (CppAD): ${AETHERION_WITH_AD}")
message(STATUS "    DAVE-ML engine         : ${AETHERION_BUILD_DAVEML}")
message(STATUS "    Dynamics               : ${AETHERION_BUILD_DYNAMICS}")
message(STATUS "    Simulation layer       : ${AETHERION_BUILD_SIMULATION}")
message(STATUS "    FMUs                   : ${AETHERION_BUILD_FMUS}")
message(STATUS "    PX4 bridge             : ${AETHERION_BUILD_PX4_BRIDGE}")
message(STATUS "    Tests                  : ${AETHERION_BUILD_TESTS}")
message(STATUS "    Examples               : ${AETHERION_BUILD_EXAMPLES}")
message(STATUS "    Documentation          : ${BUILD_DOCS}")
message(STATUS "    Install rules          : ${AETHERION_INSTALL}")
message(STATUS "    Bundled HTML docs      : ${AETHERION_DOCS_HTML_DIR}")
message(STATUS "")
message(STATUS "  Developer options")
message(STATUS "    Static analysis        : ${ENABLE_STATIC_ANALYSIS}")
message(STATUS "    Coverage               : ${AETHERION_ENABLE_COVERAGE}")
message(STATUS "    Warnings as errors     : ${AETHERION_WARNINGS_AS_ERRORS}")
message(STATUS "    Paper studies in CTest : ${AETHERION_PAPER_TESTS}")
message(STATUS "    Benchmarks             : ${AETHERION_BUILD_BENCHMARKS}")
message(STATUS "    Tracy zones            : ${AETHERION_ENABLE_TRACY}")
message(STATUS "")
message(STATUS "  Dependencies")
message(STATUS "    vcpkg                  : ${AETHERION_USE_VCPKG}")
if(AETHERION_USE_VCPKG)
  message(STATUS "    vcpkg triplet          : ${VCPKG_TARGET_TRIPLET}")
endif()
message(STATUS "")
message(STATUS "  MSVC static CRT          : ${FMU4CPP_MSVC_STATIC_CRT}")
message(STATUS "--------------------------------------------------------------")
