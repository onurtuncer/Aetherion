# ------------------------------------------------------------------------------
# Project: Aetherion Copyright (c) 2025-2026, Onur Tuncer, PhD, Istanbul Technical University
#
# SPDX-License-Identifier: MIT License-Filename: LICENSE
# ------------------------------------------------------------------------------

add_executable(
  test_simulation
  test_Snapshot1.cpp
  test_Snapshot2.cpp
  test_Config.cpp
  test_Application.cpp
  test_MakeSnapshot2.cpp
  test_SnapshotTraits.cpp
  test_BodySpecificForce.cpp)

# The simulators step with the implicit integrator (ADR-0007).
if(AETHERION_WITH_AD)
  target_sources(test_simulation PRIVATE test_ISimulator.cpp test_SimulatorPolicyHooks.cpp)
endif()

target_link_libraries(test_simulation PRIVATE Aetherion::Simulation Catch2::Catch2WithMain)

target_compile_options(test_simulation PRIVATE $<$<CXX_COMPILER_ID:MSVC>:/utf-8 /bigobj>)

include(Catch)
catch_discover_tests(test_simulation)
