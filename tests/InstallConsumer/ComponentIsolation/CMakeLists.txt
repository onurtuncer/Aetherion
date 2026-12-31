# ------------------------------------------------------------------------------
# Project: Aetherion Copyright (c) 2025-2026, Onur Tuncer, PhD, Istanbul Technical University
#
# SPDX-License-Identifier: MIT License-Filename: LICENSE
# ------------------------------------------------------------------------------
#
# Component isolation of the installed package (ADR-0001): find_package(Aetherion COMPONENTS <REQUEST>) must define the
# requested components and what they need, and no other Aetherion target. Driven by ../check_component_isolation.py,
# which runs it once per request, in a fresh configure (targets accumulate within one project, so one run can check one
# request).
#
# cmake -S tests/InstallConsumer/ComponentIsolation -B build -DCMAKE_PREFIX_PATH=<moved prefix> "-DREQUEST=Dynamics"
# "-DEXPECT=Math;Environment;DAVEML;Dynamics"
#
# REQUEST empty means find_package(Aetherion REQUIRED) with no COMPONENTS; EXPECT lists the components (and "Aetherion",
# the aggregate) that must exist afterwards.
# ------------------------------------------------------------------------------
cmake_minimum_required(VERSION 3.25)
project(AetherionComponentIsolation LANGUAGES CXX)

find_package(Aetherion REQUIRED COMPONENTS ${REQUEST})

set(_all
    Math
    Environment
    DAVEML
    Estimation
    Replay
    Dynamics
    FMU
    Aetherion)
foreach(_name IN LISTS _all)
  if(_name IN_LIST EXPECT)
    if(NOT TARGET Aetherion::${_name})
      message(FATAL_ERROR "REQUEST='${REQUEST}': Aetherion::${_name} must be defined and is not")
    endif()
  elseif(TARGET Aetherion::${_name})
    message(FATAL_ERROR "REQUEST='${REQUEST}': Aetherion::${_name} must not be defined, it was not asked for or needed")
  endif()
endforeach()
message(STATUS "REQUEST='${REQUEST}' defines exactly: ${EXPECT}")
