# ------------------------------------------------------------------------------
# Project: Aetherion Copyright (c) 2025-2026, Onur Tuncer, PhD, Istanbul Technical University
#
# SPDX-License-Identifier: MIT License-Filename: LICENSE
# ------------------------------------------------------------------------------
# Negative controls for the ADR-0001 link-direction guards (cmake/AetherionComponents.cmake).
#
# Builds stub component targets with the real helper functions, links them as the selected CASE says and then runs
# aetherion_check_component_graph(), the function the repository itself calls. Nothing is compiled: configuring is the
# test. tools/architecture/test_link_guards.py runs every case and requires that "ok" configures and that each forbidden
# edge makes the configure step fail with the ADR-0001 message.
#
# cmake -S tools/architecture/link_fixtures -B <dir> -DAETHERION_SOURCE_DIR=<repository> -DCASE=<case>
# ------------------------------------------------------------------------------
cmake_minimum_required(VERSION 3.26)
project(AetherionLinkGuardFixture LANGUAGES CXX)

if(NOT AETHERION_SOURCE_DIR OR NOT CASE)
  message(FATAL_ERROR "usage: -DAETHERION_SOURCE_DIR=<repository> -DCASE=<case>")
endif()

# aetherion_add_component() links these two; they are IMPORTED stubs so nothing needs to be found.
add_library(Eigen3::Eigen INTERFACE IMPORTED)
add_library(CppAD::cppad INTERFACE IMPORTED)
# The ADR-0007 cases check a build without automatic differentiation, the others one with it.
if(CASE MATCHES "^ad_free")
  set(AETHERION_WITH_AD OFF)
else()
  set(AETHERION_WITH_AD ON)
endif()
include("${AETHERION_SOURCE_DIR}/cmake/AetherionComponents.cmake")

aetherion_add_component(Math INTERFACE)
aetherion_add_component(Environment INTERFACE)
aetherion_add_component(DAVEML INTERFACE)
aetherion_add_component(Dynamics INTERFACE)
aetherion_add_component(Estimation INTERFACE)
aetherion_add_component(Replay INTERFACE)
aetherion_add_component(FMU INTERFACE)
add_library(Aetherion INTERFACE)
add_library(Aetherion::Aetherion ALIAS Aetherion)

# The permitted graph of ADR-0001.
target_link_libraries(AetherionEnvironment INTERFACE Aetherion::Math)
target_link_libraries(AetherionDAVEML INTERFACE Aetherion::Math)
target_link_libraries(AetherionDynamics INTERFACE Aetherion::Math Aetherion::Environment Aetherion::DAVEML)
target_link_libraries(AetherionEstimation INTERFACE Aetherion::Math Aetherion::Environment)
target_link_libraries(AetherionReplay INTERFACE Aetherion::Estimation)
target_link_libraries(Aetherion INTERFACE Aetherion::Dynamics Aetherion::Estimation Aetherion::Replay)

# The PX4 bridge and the FMU loader (ADR-0008).
add_library(libecos INTERFACE)
add_library(aetherion_px4_bridge_core INTERFACE)
target_link_libraries(aetherion_px4_bridge_core INTERFACE Aetherion::Environment libecos)

# One deliberately forbidden edge per case.
if(CASE STREQUAL "ok" OR CASE STREQUAL "ad_free_ok")
  # nothing added
elseif(CASE STREQUAL "math_to_environment")
  target_link_libraries(AetherionMath INTERFACE Aetherion::Environment)
elseif(CASE STREQUAL "estimation_to_dynamics")
  target_link_libraries(AetherionEstimation INTERFACE Aetherion::Dynamics)
elseif(CASE STREQUAL "estimation_to_dynamics_transitive")
  # Estimation -> Environment -> Dynamics: the edge is not direct.
  target_link_libraries(AetherionEnvironment INTERFACE Aetherion::Dynamics)
elseif(CASE STREQUAL "replay_to_aggregate")
  target_link_libraries(AetherionReplay INTERFACE Aetherion::Aetherion)
elseif(CASE STREQUAL "estimation_to_fmu")
  target_link_libraries(AetherionEstimation INTERFACE Aetherion::FMU)
elseif(CASE STREQUAL "dynamics_to_fmu")
  target_link_libraries(AetherionDynamics INTERFACE Aetherion::FMU)
elseif(CASE STREQUAL "fmu_to_dynamics")
  target_link_libraries(AetherionFMU INTERFACE Aetherion::Dynamics)
elseif(CASE STREQUAL "fmu_to_estimation_transitive")
  target_link_libraries(AetherionFMU INTERFACE Aetherion::Replay)
elseif(CASE STREQUAL "daveml_to_environment")
  target_link_libraries(AetherionDAVEML INTERFACE Aetherion::Environment)
elseif(CASE STREQUAL "daveml_to_fmu")
  target_link_libraries(AetherionDAVEML INTERFACE Aetherion::FMU)
elseif(CASE STREQUAL "estimation_to_daveml")
  target_link_libraries(AetherionEstimation INTERFACE Aetherion::DAVEML)
elseif(CASE STREQUAL "bridge_to_dynamics")
  target_link_libraries(aetherion_px4_bridge_core INTERFACE Aetherion::Dynamics)
elseif(CASE STREQUAL "bridge_to_estimation_transitive")
  target_link_libraries(aetherion_px4_bridge_core INTERFACE Aetherion::Replay)
elseif(CASE STREQUAL "dynamics_to_bridge")
  target_link_libraries(AetherionDynamics INTERFACE aetherion_px4_bridge_core)
elseif(CASE STREQUAL "environment_to_ecos")
  target_link_libraries(AetherionEnvironment INTERFACE libecos)
elseif(CASE STREQUAL "ad_free_cppad")
  target_link_libraries(AetherionMath INTERFACE CppAD::cppad)
elseif(CASE STREQUAL "ad_free_cppad_transitive")
  # Through a helper library, not a component.
  add_library(helper INTERFACE)
  target_link_libraries(helper INTERFACE CppAD::cppad)
  target_link_libraries(AetherionDynamics INTERFACE helper)
else()
  message(FATAL_ERROR "unknown CASE '${CASE}'")
endif()

# The function the repository calls.
aetherion_check_component_graph()
message(STATUS "link guards: case '${CASE}' accepted")
