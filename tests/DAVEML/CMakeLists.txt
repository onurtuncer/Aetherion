# ------------------------------------------------------------------------------
# Project: Aetherion Copyright (c) 2025-2026, Onur Tuncer, PhD, Istanbul Technical University
#
# SPDX-License-Identifier: MIT License-Filename: LICENSE
# ------------------------------------------------------------------------------
#
# Tests of Aetherion::DAVEML (ADR-0015). They link that component alone, so they also run with
# AETHERION_BUILD_DYNAMICS=OFF. The bundled files are required.
# ------------------------------------------------------------------------------

add_executable(
  test_daveml
  test_DAVEMLImport.cpp
  test_DAVEMLModel.cpp
  test_DAVEMLPlan.cpp
  test_DAVEMLReader.cpp)

target_compile_definitions(
  test_daveml
  PRIVATE "DAVEML_DATA_DIR=\"${PROJECT_SOURCE_DIR}/data\""
          "DAVEML_AERO_FILE=\"${PROJECT_SOURCE_DIR}/data/F16_S119_source/F16_aero.dml\""
          "DAVEML_TEST_FILE=\"${PROJECT_SOURCE_DIR}/data/F16_S119_source/F16_inertia.dml\"")

target_compile_options(test_daveml PRIVATE $<$<CXX_COMPILER_ID:MSVC>:/utf-8>)

target_link_libraries(test_daveml PRIVATE Aetherion::DAVEML Catch2::Catch2WithMain)

include(Catch)
catch_discover_tests(test_daveml)
