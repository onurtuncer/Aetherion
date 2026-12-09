# ------------------------------------------------------------------------------
# Project: Aetherion Copyright (c) 2025-2026, Onur Tuncer, PhD, Istanbul Technical University
#
# SPDX-License-Identifier: MIT License-Filename: LICENSE
# ------------------------------------------------------------------------------
# src/CMakeLists.txt
#
# Defines the component library targets (Math, Environment, Dynamics, Estimation) and the Aetherion aggregate over them.
# Module subdirectories register their .cpp files on the component they belong to via target_sources(). FMU targets are
# defined in src/FMU/CMakeLists.txt and are independent shared libraries.
# ------------------------------------------------------------------------------

# ------------------------------------------------------------------------------
# Component targets (ADR-0001)
#
# Math         -> (nothing) Environment  -> Math Dynamics     -> Math, Environment Estimation   -> Math, Environment
# (header-only; never Dynamics) Aetherion    -> all of the above              (legacy aggregate, kept for existing
# consumers)
#
# The allowed include directions are enforced by tools/architecture/check_dependencies.py; the link directions by
# aetherion_assert_no_link_path() below.
# ------------------------------------------------------------------------------
include(${PROJECT_SOURCE_DIR}/cmake/AetherionComponents.cmake)

add_subdirectory(Math)

aetherion_add_component(Environment COMPILED)
target_link_libraries(AetherionEnvironment PUBLIC Aetherion::Math)
add_subdirectory(Coordinate)

# Dynamics is optional (AETHERION_BUILD_DYNAMICS): an estimator-only tree has Math, Environment, Estimation and Replay.
if(AETHERION_BUILD_DYNAMICS)
  aetherion_add_component(Dynamics COMPILED)
  # <nlohmann/json.hpp> is included by public Serialization headers.
  target_include_directories(AetherionDynamics PUBLIC $<BUILD_INTERFACE:${PROJECT_SOURCE_DIR}/vendor>)
  target_link_libraries(AetherionDynamics PUBLIC Aetherion::Math Aetherion::Environment)
  add_subdirectory(FlightDynamics)
  add_subdirectory(ODE)
  add_subdirectory(Serialization)
endif()

aetherion_add_component(Estimation INTERFACE)
target_link_libraries(AetherionEstimation INTERFACE Aetherion::Math Aetherion::Environment)

aetherion_add_component(Replay INTERFACE)
target_link_libraries(AetherionReplay INTERFACE Aetherion::Estimation)

# ------------------------------------------------------------------------------
# Aggregate target. Existing consumers keep linking Aetherion::Aetherion and get every component that is built.
# ------------------------------------------------------------------------------
add_library(Aetherion INTERFACE)
add_library(Aetherion::Aetherion ALIAS Aetherion)

target_link_libraries(
  Aetherion
  INTERFACE Aetherion::Math
            Aetherion::Environment
            Aetherion::Estimation
            Aetherion::Replay
            Eigen3::Eigen
            CppAD::cppad)
if(TARGET Aetherion::Dynamics)
  target_link_libraries(Aetherion INTERFACE Aetherion::Dynamics)
endif()

# Link-direction guards (ADR-0001). Missing targets, e.g. Dynamics in an estimator-only tree, are ignored.
aetherion_assert_no_link_path(Aetherion::Estimation Aetherion::Dynamics Aetherion::Aetherion)
aetherion_assert_no_link_path(Aetherion::Replay Aetherion::Dynamics Aetherion::Aetherion)
aetherion_assert_no_link_path(
  Aetherion::Environment
  Aetherion::Dynamics
  Aetherion::Estimation
  Aetherion::Replay
  Aetherion::Aetherion)
aetherion_assert_no_link_path(
  Aetherion::Math
  Aetherion::Environment
  Aetherion::Dynamics
  Aetherion::Estimation
  Aetherion::Replay
  Aetherion::Aetherion)
# No core component may link FMI infrastructure.
foreach(
  _core
  Math
  Environment
  Estimation
  Replay
  Dynamics)
  if(TARGET Aetherion::${_core})
    aetherion_assert_no_link_path(
      Aetherion::${_core}
      Aetherion::FMU
      fmu4cpp_base
      fmu4cpp_fmi2
      fmu4cpp_fmi3
      aetherion_fmu4cpp_base
      aetherion_fmu4cpp_fmi2
      aetherion_fmu4cpp_fmi3)
  endif()
endforeach()
unset(_core)

# ------------------------------------------------------------------------------
# Simulation targets (optional, independent of the Aetherion library target)
# ------------------------------------------------------------------------------

if(AETHERION_BUILD_SIMULATION)
  add_subdirectory(Simulation)
endif()

# ------------------------------------------------------------------------------
# FMU targets (optional, independent of the Aetherion library target)
# ------------------------------------------------------------------------------
if(AETHERION_BUILD_FMUS)
  add_subdirectory(FMU)
endif()
