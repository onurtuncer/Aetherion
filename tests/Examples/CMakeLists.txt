# ------------------------------------------------------------------------------
# Project: Aetherion Copyright (c) 2025-2026, Onur Tuncer, PhD, Istanbul Technical University
#
# SPDX-License-Identifier: MIT License-Filename: LICENSE
# ------------------------------------------------------------------------------

set(TWOSTAGE_DATA_DIR "${PROJECT_SOURCE_DIR}/data/TwoStageRocket_S119_source")

add_executable(test_rocket_stage_events test_RocketStageEvents.cpp)

target_compile_features(test_rocket_stage_events PRIVATE cxx_std_23)

target_compile_definitions(
  test_rocket_stage_events PRIVATE "TWOSTAGE_INERTIA_FILE=\"${TWOSTAGE_DATA_DIR}/twostage_inertia.dml\""
                                   "TWOSTAGE_PROP_FILE=\"${TWOSTAGE_DATA_DIR}/twostage_prop.dml\"")

target_include_directories(test_rocket_stage_events PRIVATE "${PROJECT_SOURCE_DIR}/vendor/Janus/ThirdParty/pugixml")

target_link_libraries(test_rocket_stage_events PRIVATE Aetherion::Aetherion Catch2::Catch2WithMain)

target_compile_options(test_rocket_stage_events PRIVATE $<$<CXX_COMPILER_ID:MSVC>:/utf-8 /bigobj>)

add_executable(test_rocket_atmosphere test_RocketAtmosphere.cpp)
target_compile_features(test_rocket_atmosphere PRIVATE cxx_std_23)
target_compile_definitions(test_rocket_atmosphere PRIVATE "TWOSTAGE_DATA_DIR=\"${TWOSTAGE_DATA_DIR}\"")
target_include_directories(test_rocket_atmosphere PRIVATE "${PROJECT_SOURCE_DIR}/vendor/Janus/ThirdParty/pugixml")
target_link_libraries(test_rocket_atmosphere PRIVATE Aetherion::Aetherion Catch2::Catch2WithMain)
target_compile_options(test_rocket_atmosphere PRIVATE $<$<CXX_COMPILER_ID:MSVC>:/utf-8 /bigobj>)

# The rocket ascent study of src/Examples/RocketAscentEkf (ADR-0009), on a shortened flight.
add_executable(test_rocket_ascent_ekf test_RocketAscentEkf.cpp)
target_compile_features(test_rocket_ascent_ekf PRIVATE cxx_std_23)
target_compile_definitions(test_rocket_ascent_ekf PRIVATE "AETHERION_TWOSTAGE_DML_DIR=\"${TWOSTAGE_DATA_DIR}\"")
target_include_directories(test_rocket_ascent_ekf PRIVATE "${PROJECT_SOURCE_DIR}/vendor/Janus/ThirdParty/pugixml")
target_link_libraries(test_rocket_ascent_ekf PRIVATE Aetherion::Aetherion Aetherion::Estimation Catch2::Catch2WithMain)
target_compile_options(test_rocket_ascent_ekf PRIVATE $<$<CXX_COMPILER_ID:MSVC>:/utf-8 /bigobj>)

include(Catch)
catch_discover_tests(test_rocket_stage_events)
catch_discover_tests(test_rocket_atmosphere)
catch_discover_tests(test_rocket_ascent_ekf)
