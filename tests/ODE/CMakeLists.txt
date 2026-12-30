# ------------------------------------------------------------------------------
# Project: Aetherion Copyright (c) 2025-2026, Onur Tuncer, PhD, Istanbul Technical University
#
# SPDX-License-Identifier: MIT License-Filename: LICENSE
# ------------------------------------------------------------------------------

add_executable(test_scalar test_Scalar.cpp)

target_compile_options(test_scalar PRIVATE $<$<CXX_COMPILER_ID:MSVC>:/utf-8>)

target_link_libraries(test_scalar PRIVATE Aetherion Catch2::Catch2WithMain Eigen3::Eigen)

include(Catch)
catch_discover_tests(test_scalar)

add_executable(test_concepts test_Concepts.cpp)

target_compile_options(test_concepts PRIVATE $<$<CXX_COMPILER_ID:MSVC>:/utf-8>)

target_link_libraries(test_concepts PRIVATE Aetherion Catch2::Catch2WithMain Eigen3::Eigen)

include(Catch)
catch_discover_tests(test_concepts)

add_test(NAME concepts_tests COMMAND test_concepts)

add_executable(test_se3 test_SE3.cpp)

target_compile_options(test_se3 PRIVATE $<$<CXX_COMPILER_ID:MSVC>:/utf-8>)

target_link_libraries(test_se3 PRIVATE Aetherion Catch2::Catch2WithMain Eigen3::Eigen)

include(Catch)
catch_discover_tests(test_se3)

# Records tapes (ADR-0007).
if(AETHERION_WITH_AD)
  add_executable(test_newton test_Newton.cpp test_NewtonEvaluations.cpp)

  target_compile_options(test_newton PRIVATE $<$<CXX_COMPILER_ID:MSVC>:/utf-8>)

  target_link_libraries(test_newton PRIVATE Aetherion Catch2::Catch2WithMain Eigen3::Eigen)

  include(Catch)
  catch_discover_tests(test_newton)
endif()

add_executable(test_stage_pack test_StagePack.cpp)

target_compile_options(test_stage_pack PRIVATE $<$<CXX_COMPILER_ID:MSVC>:/utf-8>)

target_link_libraries(test_stage_pack PRIVATE Aetherion Catch2::Catch2WithMain Eigen3::Eigen)

include(Catch)
catch_discover_tests(test_stage_pack)

# Records tapes (ADR-0007).
if(AETHERION_WITH_AD)
  add_executable(test_radauiia_se3 test_RadauIIA_SE3.cpp test_RadauBranchCrossing.cpp test_RadauKeptTape.cpp)

  target_compile_options(test_radauiia_se3 PRIVATE $<$<CXX_COMPILER_ID:MSVC>:/utf-8>)

  target_link_libraries(test_radauiia_se3 PRIVATE Aetherion Catch2::Catch2WithMain Eigen3::Eigen)

  include(Catch)
  catch_discover_tests(test_radauiia_se3)
endif()

add_executable(test_so3 test_SO3.cpp)

target_compile_options(test_so3 PRIVATE $<$<CXX_COMPILER_ID:MSVC>:/utf-8>)

target_link_libraries(test_so3 PRIVATE Aetherion Catch2::Catch2WithMain Eigen3::Eigen)

include(Catch)
catch_discover_tests(test_so3)

if(AETHERION_WITH_AD)
  # Derivatives of a step (ADR-0011, ADR-0012)
  add_executable(test_step_sensitivity test_StepSensitivity.cpp)
  target_compile_options(test_step_sensitivity PRIVATE $<$<CXX_COMPILER_ID:MSVC>:/utf-8 /bigobj>)
  target_link_libraries(test_step_sensitivity PRIVATE Aetherion Catch2::Catch2WithMain Eigen3::Eigen)
  catch_discover_tests(test_step_sensitivity)

  add_subdirectory(RKMK)
endif()

# ADR-0007: without automatic differentiation, what needs tapes is refused with a message that names the option. The
# targets are not part of the build; each test builds one and passes on that message.
if(NOT AETHERION_WITH_AD)
  foreach(_case implicit_stepper_without_ad newton_without_ad)
    add_library(${_case} OBJECT EXCLUDE_FROM_ALL negative/${_case}.cpp)
    target_link_libraries(${_case} PRIVATE Aetherion)
    add_test(NAME refused_${_case} COMMAND "${CMAKE_COMMAND}" --build "${PROJECT_BINARY_DIR}" --target ${_case}
                                           --config $<CONFIG>)
    set_tests_properties(refused_${_case} PROPERTIES PASS_REGULAR_EXPRESSION "AETHERION_WITH_AD=OFF")
  endforeach()
  unset(_case)
endif()
