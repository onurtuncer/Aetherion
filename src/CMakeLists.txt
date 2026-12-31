# ------------------------------------------------------------------------------
# Project: Aetherion Copyright (c) 2025-2026, Onur Tuncer, PhD, Istanbul Technical University
#
# SPDX-License-Identifier: MIT License-Filename: LICENSE
# ------------------------------------------------------------------------------
# src/CMakeLists.txt
#
# Defines the component library targets (Math, Environment, DAVEML, Dynamics, Estimation) and the Aetherion aggregate
# over them. Module subdirectories register their .cpp files on the component they belong to via target_sources(). FMU
# targets are defined in src/FMU/CMakeLists.txt and are independent shared libraries.
# ------------------------------------------------------------------------------

# ------------------------------------------------------------------------------
# Component targets (ADR-0001)
#
# Math         -> (nothing) Environment  -> Math DAVEML -> Math Dynamics -> Math, Environment, DAVEML Estimation   ->
# Math, Environment (header-only; never Dynamics) Aetherion    -> all of the above              (legacy aggregate, kept
# for existing consumers)
#
# The allowed include directions are enforced by tools/architecture/check_dependencies.py; the link directions by
# aetherion_assert_no_link_path() below.
# ------------------------------------------------------------------------------
include(${PROJECT_SOURCE_DIR}/cmake/AetherionComponents.cmake)

# <Aetherion/Config.h>: how this library was built (ADR-0007). A header rather than a compile definition, so that a
# consumer cannot disagree with the compiled part. Every component has the directory on its include path.
if(AETHERION_WITH_AD)
  set(AETHERION_HAS_AD 1)
else()
  set(AETHERION_HAS_AD 0)
endif()
configure_file("${PROJECT_SOURCE_DIR}/cmake/Config.h.in" "${PROJECT_BINARY_DIR}/generated/Aetherion/Config.h" @ONLY)

add_subdirectory(Math)

aetherion_add_component(Environment COMPILED)
target_link_libraries(AetherionEnvironment PUBLIC Aetherion::Math)
add_subdirectory(Coordinate)
add_subdirectory(Environment)

# DAVE-ML import and evaluation (ADR-0015). Optional: built with Dynamics, which needs it, or alone.
if(AETHERION_BUILD_DAVEML)
  aetherion_add_component(DAVEML COMPILED)
  target_link_libraries(AetherionDAVEML PUBLIC Aetherion::Math)
  add_subdirectory(Serialization/DAVEML)
endif()

# Dynamics is optional (AETHERION_BUILD_DYNAMICS): an estimator-only tree has Math, Environment, Estimation and Replay.
if(AETHERION_BUILD_DYNAMICS)
  aetherion_add_component(Dynamics COMPILED)
  # <nlohmann/json.hpp> is included by public Serialization headers.
  target_include_directories(AetherionDynamics PUBLIC $<BUILD_INTERFACE:${PROJECT_SOURCE_DIR}/vendor>)
  target_link_libraries(AetherionDynamics PUBLIC Aetherion::Math Aetherion::Environment Aetherion::DAVEML)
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
            Eigen3::Eigen)
foreach(_optional DAVEML Dynamics)
  if(TARGET Aetherion::${_optional})
    target_link_libraries(Aetherion INTERFACE Aetherion::${_optional})
  endif()
endforeach()

# Link-direction guards (ADR-0001), see cmake/AetherionComponents.cmake. They run again from the root CMakeLists.txt
# once the FMU infrastructure and the host tools exist.
aetherion_check_component_graph()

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
