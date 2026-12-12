# ------------------------------------------------------------------------------
# Project: Aetherion Copyright (c) 2025-2026, Onur Tuncer, PhD, Istanbul Technical University
#
# SPDX-License-Identifier: MIT License-Filename: LICENSE
# ------------------------------------------------------------------------------
# Host-side estimator code generator (ADR-0001, step 4).
#
# Both generators tape the estimator maps with CppAD::AD<CppAD::cg::CG<double>> and write plain C. They are host tools:
# they depend on Aetherion::Estimation (so on Math and Environment) and on CppADCodeGen, never on Dynamics, the
# aggregate or the FMU infrastructure (aetherion_check_component_graph() enforces it), and they are neither installed
# nor exported. Generated C is never committed, installed or released from this repository (TODO-sensor-fusion.md,
# "Decided (2026-11-13)"); the tests in tests/Estimation/codegen run the generators into the build tree and check the
# result.
#
# generate_estimation_cg  the estimator maps as plain C, for the compatibility test (test_estimation_codegen)
# generate_ekf_c          the step-8 tool: the filter functions of one configuration and error convention
#
# The command lines are unchanged by the move out of tests/ (see doc/codegen.rst).
# ------------------------------------------------------------------------------

# The maps the generators tape (EkfMaps.h) and the test models (CodeGenModels.h). The golden-vector tests include
# EkfMaps.h without CppADCodeGen, so this target exists in every configuration; it adds an include directory and the
# Estimation dependency and nothing else.
add_library(aetherion_estimator_maps INTERFACE)
target_include_directories(aetherion_estimator_maps INTERFACE "${CMAKE_CURRENT_SOURCE_DIR}")
target_link_libraries(aetherion_estimator_maps INTERFACE Aetherion::Estimation)

if(AETHERION_WITH_CPPADCG)
  add_executable(generate_estimation_cg generate_estimation_cg.cpp)
  target_link_libraries(generate_estimation_cg PRIVATE aetherion_estimator_maps CppADCodeGen::cppadcg)

  add_executable(generate_ekf_c generate_ekf_c.cpp)
  target_link_libraries(generate_ekf_c PRIVATE aetherion_estimator_maps CppADCodeGen::cppadcg)
endif()
