# ------------------------------------------------------------------------------
# Project: Aetherion Copyright (c) 2025-2026, Onur Tuncer, PhD, Istanbul Technical University
#
# SPDX-License-Identifier: MIT License-Filename: LICENSE
# ------------------------------------------------------------------------------
#
# A consumer of an Aetherion SDK installed with AETHERION_BUILD_DYNAMICS=OFF (ADR-0001): Math, Environment, Estimation
# and Replay only. CI installs the estimator-only configuration, moves the installation and builds this project against
# it. Unlike ../CMakeLists.txt it must work without the Dynamics component.
#
# cmake -S tests/InstallConsumer/EstimationOnly -B build -DCMAKE_PREFIX_PATH=<moved prefix> cmake --build build &&
# build/aetherion_estimation_consumer
# ------------------------------------------------------------------------------
cmake_minimum_required(VERSION 3.25)
project(AetherionEstimationOnlyConsumer LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 23)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(
  Aetherion REQUIRED
  COMPONENTS Math
             Environment
             Estimation
             Replay)

foreach(
  _component
  Math
  Environment
  Estimation
  Replay)
  if(NOT TARGET Aetherion::${_component} OR NOT Aetherion_${_component}_FOUND)
    message(FATAL_ERROR "Aetherion::${_component} is missing from the estimator-only package")
  endif()
endforeach()

# The FMI infrastructure is a component of its own: requesting it must not bring Dynamics or the aggregate along.
find_package(Aetherion REQUIRED COMPONENTS FMU)
if(NOT TARGET Aetherion::FMU)
  message(FATAL_ERROR "Aetherion::FMU is missing from the estimator-only package")
endif()
get_target_property(_fmu_links Aetherion::FMU INTERFACE_LINK_LIBRARIES)
if(_fmu_links MATCHES "Dynamics|DAVEML|Estimation|Replay|Aetherion::Aetherion")
  message(FATAL_ERROR "Aetherion::FMU must not link a plant or estimator component, found: ${_fmu_links}")
endif()

# Dynamics was not built: it is optional, never required, and must not leave a target behind.
find_package(Aetherion QUIET OPTIONAL_COMPONENTS Dynamics)
if(Aetherion_Dynamics_FOUND OR TARGET Aetherion::Dynamics)
  message(FATAL_ERROR "Aetherion::Dynamics must be absent from an AETHERION_BUILD_DYNAMICS=OFF installation")
endif()
find_package(Aetherion QUIET COMPONENTS Dynamics)
if(Aetherion_FOUND)
  message(FATAL_ERROR "find_package(Aetherion COMPONENTS Dynamics) must fail without the Dynamics component")
endif()
find_package(Aetherion REQUIRED COMPONENTS Replay)

add_executable(aetherion_estimation_consumer ../estimation_main.cpp)
target_link_libraries(aetherion_estimation_consumer PRIVATE Aetherion::Replay)
if(MSVC)
  target_compile_options(aetherion_estimation_consumer PRIVATE /utf-8 /bigobj)
endif()
