# ------------------------------------------------------------------------------
# Project: Aetherion Copyright (c) 2025-2027, Onur Tuncer, PhD, Istanbul Technical University
#
# SPDX-License-Identifier: MIT License-Filename: LICENSE
# ------------------------------------------------------------------------------
# tests/Validation/Orbital/CMakeLists.txt
#
# NASA's 26 orbital check cases (ADR-0018).
# ------------------------------------------------------------------------------

add_executable(test_orbital_cases test_OrbitalCases.cpp)

target_compile_options(test_orbital_cases PRIVATE $<$<CXX_COMPILER_ID:MSVC>:/utf-8 /bigobj>)

target_compile_definitions(test_orbital_cases PRIVATE "AETHERION_DATA_DIR=\"${PROJECT_SOURCE_DIR}/data\"")

target_link_libraries(test_orbital_cases PRIVATE Aetherion Catch2::Catch2WithMain Eigen3::Eigen)

catch_discover_tests(test_orbital_cases)

add_executable(orbital_case_report orbital_case_report.cpp)

target_compile_options(orbital_case_report PRIVATE $<$<CXX_COMPILER_ID:MSVC>:/utf-8 /bigobj>)

target_link_libraries(orbital_case_report PRIVATE Aetherion Eigen3::Eigen)
