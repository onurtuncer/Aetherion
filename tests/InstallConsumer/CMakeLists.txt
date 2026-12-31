# ------------------------------------------------------------------------------
# Project: Aetherion Copyright (c) 2025-2026, Onur Tuncer, PhD, Istanbul Technical University
#
# SPDX-License-Identifier: MIT License-Filename: LICENSE
# ------------------------------------------------------------------------------
#
# A consumer of an installed Aetherion SDK, built against the installation alone: no source tree, no build tree, no
# vcpkg. CI installs Aetherion, moves the installation to another directory, and builds and runs this project against it
# (pre-DOI audit F07: find_package(Aetherion) failed for every consumer, a public JSON header could not be compiled, and
# the CppAD library could be a dangling link). It also builds an FMU with generateFMU(), which referred to targets that
# exist only in Aetherion's own build tree (second pre-DOI audit, N05); CI then loads and steps it under FMPy.
#
# cmake -S tests/InstallConsumer -B consumer-build -DCMAKE_PREFIX_PATH=<moved prefix> cmake --build consumer-build &&
# consumer-build/aetherion_consumer && python tests/InstallConsumer/check_fmu.py
# consumer-build/models/fmi2/ConsumerAtmosphere.fmu
# ------------------------------------------------------------------------------
cmake_minimum_required(VERSION 3.25)
project(AetherionInstallConsumer LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 23)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(Aetherion REQUIRED)

# Component-aware find_package (ADR-0001): the components exist as targets and an unknown one is rejected.
foreach(
  _component
  Math
  Environment
  DAVEML
  Estimation
  Dynamics
  FMU)
  find_package(Aetherion REQUIRED COMPONENTS ${_component})
  if(NOT TARGET Aetherion::${_component} OR NOT Aetherion_${_component}_FOUND)
    message(FATAL_ERROR "Aetherion::${_component} is missing from the installed package")
  endif()
endforeach()
# The FMI infrastructure is a component of its own and knows no plant or estimator (ADR-0001): neither the Dynamics nor
# the Estimation library may be reachable from it.
get_target_property(_fmu_links Aetherion::FMU INTERFACE_LINK_LIBRARIES)
if(_fmu_links MATCHES "Dynamics|DAVEML|Estimation|Replay|Aetherion::Aetherion")
  message(FATAL_ERROR "Aetherion::FMU must not link a plant or estimator component, found: ${_fmu_links}")
endif()
find_package(Aetherion QUIET COMPONENTS NoSuchComponent)
if(Aetherion_FOUND)
  message(FATAL_ERROR "find_package(Aetherion COMPONENTS NoSuchComponent) must fail")
endif()
find_package(Aetherion REQUIRED)

# Link closure of a component (ADR-0001): every Aetherion:: target reachable through INTERFACE_LINK_LIBRARIES.
function(aetherion_link_closure target out_var)
  set(_todo ${target})
  set(_seen "")
  while(_todo)
    list(POP_FRONT _todo _current)
    if(_current IN_LIST _seen)
      continue()
    endif()
    list(APPEND _seen ${_current})
    get_target_property(_links ${_current} INTERFACE_LINK_LIBRARIES)
    if(_links)
      string(
        REGEX MATCHALL
              "Aetherion::[A-Za-z0-9_]+"
              _named
              "${_links}")
      list(APPEND _todo ${_named})
    endif()
  endwhile()
  set(${out_var} ${_seen} PARENT_SCOPE)
endfunction()

# Independence of the compiled components, from the installed package: Dynamics reaches neither the estimator side, the
# FMI infrastructure nor the aggregate; Estimation and Replay never reach Dynamics, DAVEML or the aggregate.
aetherion_link_closure(Aetherion::Dynamics _dynamics_closure)
foreach(
  _forbidden
  Estimation
  Replay
  FMU
  Aetherion)
  if("Aetherion::${_forbidden}" IN_LIST _dynamics_closure)
    message(FATAL_ERROR "Aetherion::Dynamics must not reach Aetherion::${_forbidden}, closure: ${_dynamics_closure}")
  endif()
endforeach()
aetherion_link_closure(Aetherion::Replay _replay_closure)
foreach(
  _forbidden
  Dynamics
  DAVEML
  FMU
  Aetherion)
  if("Aetherion::${_forbidden}" IN_LIST _replay_closure)
    message(FATAL_ERROR "Aetherion::Replay must not reach Aetherion::${_forbidden}, closure: ${_replay_closure}")
  endif()
endforeach()
message(STATUS "Aetherion::Dynamics closure: ${_dynamics_closure}")
message(STATUS "Aetherion::Replay closure: ${_replay_closure}")

add_executable(aetherion_consumer main.cpp)

# A consumer of the Dynamics component alone: the same program as aetherion_consumer, linked against Aetherion::Dynamics
# and not the aggregate, so it builds and runs without the estimator side on its link line.
add_executable(aetherion_dynamics_consumer main.cpp)
target_link_libraries(aetherion_dynamics_consumer PRIVATE Aetherion::Dynamics)
if(MSVC)
  target_compile_options(aetherion_dynamics_consumer PRIVATE /utf-8 /bigobj)
endif()

# A consumer of the estimation and replay components alone: no Dynamics or DAVEML library is linked.
add_executable(aetherion_estimation_consumer estimation_main.cpp)
target_link_libraries(aetherion_estimation_consumer PRIVATE Aetherion::Replay)
if(MSVC)
  target_compile_options(aetherion_estimation_consumer PRIVATE /utf-8 /bigobj)
endif()
target_link_libraries(aetherion_consumer PRIVATE Aetherion::Aetherion)
if(MSVC)
  target_compile_options(aetherion_consumer PRIVATE /utf-8 /bigobj)
endif()

# An FMU from the installation alone: fmu4cpp runtime, description generator and model template all come from it.
generatefmu(
  ConsumerAtmosphere
  FMI_VERSIONS
  fmi2
  SOURCES
  "${CMAKE_CURRENT_SOURCE_DIR}/ConsumerAtmosphereFMU.cpp"
  LINK_TARGETS
  Aetherion::Aetherion
  DESTINATION
  "${CMAKE_BINARY_DIR}/models")
if(MSVC)
  target_compile_options(ConsumerAtmosphere_fmi2 PRIVATE /utf-8 /bigobj)
endif()
