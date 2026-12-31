# ------------------------------------------------------------------------------
# Project: Aetherion Copyright (c) 2025-2026, Onur Tuncer, PhD, Istanbul Technical University
#
# SPDX-License-Identifier: MIT License-Filename: LICENSE
# ------------------------------------------------------------------------------
#
# A consumer of Aetherion::DAVEML alone (ADR-0015), from an SDK installed with AETHERION_BUILD_DYNAMICS=OFF
# AETHERION_BUILD_DAVEML=ON. It brings Math and nothing else.
#
# cmake -S tests/InstallConsumer/DAVEMLOnly -B build -DCMAKE_PREFIX_PATH=<moved prefix> cmake --build build &&
# build/aetherion_daveml_consumer data/F16_S119_source/F16_aero.dml
# ------------------------------------------------------------------------------
cmake_minimum_required(VERSION 3.25)
project(AetherionDAVEMLOnlyConsumer LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 23)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(Aetherion REQUIRED COMPONENTS DAVEML)

foreach(
  _component
  Environment
  Estimation
  Replay
  Dynamics
  FMU
  Aetherion)
  if(TARGET Aetherion::${_component})
    message(FATAL_ERROR "Aetherion::DAVEML must not bring Aetherion::${_component}")
  endif()
endforeach()

add_executable(aetherion_daveml_consumer main.cpp)
target_link_libraries(aetherion_daveml_consumer PRIVATE Aetherion::DAVEML)
if(MSVC)
  target_compile_options(aetherion_daveml_consumer PRIVATE /utf-8 /bigobj)
endif()
