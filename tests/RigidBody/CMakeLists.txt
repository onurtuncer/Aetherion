# ------------------------------------------------------------------------------
# Project: Aetherion Copyright (c) 2025-2026, Onur Tuncer, PhD, Istanbul Technical University
#
# SPDX-License-Identifier: MIT License-Filename: LICENSE
# ------------------------------------------------------------------------------

add_executable(
  test_rigidBody
  test_AerodynamicWrench.cpp
  test_GravitationalWrench.cpp
  test_ExplicitStepper.cpp
  test_IntegratorManifold.cpp
  test_SE3StateInit.cpp
  test_Config.cpp
  test_SpatialInertiaContract.cpp
  test_GravityWrenchOrigin.cpp)

# These step with the implicit integrator (ADR-0007).
if(AETHERION_WITH_AD)
  target_sources(
    test_rigidBody
    PRIVATE test_SixDofStepper.cpp
            test_SpatialInertiaSignConvention.cpp
            test_ConvergenceOrder.cpp
            test_ConstraintDrift.cpp
            test_ManifoldFactorial.cpp)
endif()

target_compile_features(test_rigidBody PRIVATE cxx_std_23)

target_compile_options(test_rigidBody PRIVATE $<$<CXX_COMPILER_ID:MSVC>:/bigobj>)

target_link_libraries(test_rigidBody PRIVATE Aetherion Catch2::Catch2WithMain Eigen3::Eigen)

# The paper benchmarks write their CSVs into the EUCASS paper in the separate AetherionPapers repository, assumed to be
# checked out next to this one.
set(AETHERION_PAPER_DATA_DIR "${PROJECT_SOURCE_DIR}/../AetherionPapers/eucass/data"
    CACHE PATH "Directory the paper benchmarks write their CSVs into")
target_compile_definitions(test_rigidBody PRIVATE AETHERION_PAPER_DATA_DIR="${AETHERION_PAPER_DATA_DIR}")

include(Catch)
catch_discover_tests(test_rigidBody)
if(AETHERION_PAPER_TESTS)
  catch_discover_tests(
    test_rigidBody
    TEST_SPEC
    "[paper]"
    PROPERTIES
    LABELS
    "paper")
endif()
