# ------------------------------------------------------------------------------
# Project: Aetherion Copyright (c) 2025-2026, Onur Tuncer, PhD, Istanbul Technical University
#
# SPDX-License-Identifier: MIT License-Filename: LICENSE
# ------------------------------------------------------------------------------

add_executable(test_initial_state test_BuildInitialStateVector.cpp)

target_compile_options(test_initial_state PRIVATE $<$<CXX_COMPILER_ID:MSVC>:/utf-8>)

target_link_libraries(test_initial_state PRIVATE Aetherion Catch2::Catch2WithMain Eigen3::Eigen)

include(Catch)
catch_discover_tests(test_initial_state)

# --------------------------------------------------------------------------
# Gravity policy tests
# --------------------------------------------------------------------------

add_executable(test_gravity_policies test_GravityPolicies.cpp)

target_link_libraries(test_gravity_policies PRIVATE Aetherion Catch2::Catch2WithMain Eigen3::Eigen)

catch_discover_tests(test_gravity_policies)

# --------------------------------------------------------------------------
# Mass, propulsion, and aero policy tests
# --------------------------------------------------------------------------

add_executable(test_mass_propulsion_aero_policies test_MassPropulsionAeroPolicies.cpp)

target_compile_options(test_mass_propulsion_aero_policies PRIVATE $<$<CXX_COMPILER_ID:MSVC>:/utf-8>)

target_link_libraries(test_mass_propulsion_aero_policies PRIVATE Aetherion Catch2::Catch2WithMain Eigen3::Eigen)

catch_discover_tests(test_mass_propulsion_aero_policies)

# --------------------------------------------------------------------------
# Wind model and WindAwareDragPolicy tests
# --------------------------------------------------------------------------

add_executable(test_wind_models test_WindModels.cpp)

target_compile_options(test_wind_models PRIVATE $<$<CXX_COMPILER_ID:MSVC>:/utf-8>)

target_link_libraries(test_wind_models PRIVATE Aetherion Catch2::Catch2WithMain Eigen3::Eigen)

catch_discover_tests(test_wind_models)

# --------------------------------------------------------------------------
# Trim solver tests (F-16 DAVE-ML models required)
# --------------------------------------------------------------------------

set(DAVEML_F16_AERO "${PROJECT_SOURCE_DIR}/data/F16_S119_source/F16_aero.dml")
set(DAVEML_F16_PROP "${PROJECT_SOURCE_DIR}/data/F16_S119_source/F16_prop.dml")

# Records tapes (ADR-0007).
if(AETHERION_WITH_AD)
  add_executable(test_trim_solver test_TrimSolver.cpp)

  target_compile_definitions(test_trim_solver PRIVATE "DAVEML_F16_AERO_FILE=\"${DAVEML_F16_AERO}\""
                                                      "DAVEML_F16_PROP_FILE=\"${DAVEML_F16_PROP}\"")

  target_compile_options(test_trim_solver PRIVATE $<$<CXX_COMPILER_ID:MSVC>:/utf-8>)

  target_include_directories(test_trim_solver PRIVATE "${PROJECT_SOURCE_DIR}/vendor/Janus/ThirdParty/pugixml")

  target_link_libraries(test_trim_solver PRIVATE Aetherion Catch2::Catch2WithMain Eigen3::Eigen)

  catch_discover_tests(test_trim_solver)
endif()

# --------------------------------------------------------------------------
# F-16 aero policy in wind, gusts and on a non-standard day (DAVE-ML required)
# --------------------------------------------------------------------------

# Records tapes (ADR-0007).
if(AETHERION_WITH_AD)
  add_executable(test_f16_environment test_F16Environment.cpp test_F16KeptTape.cpp test_F16StepSensitivity.cpp)

  target_compile_definitions(test_f16_environment PRIVATE "DAVEML_F16_AERO_FILE=\"${DAVEML_F16_AERO}\""
                                                          "DAVEML_F16_PROP_FILE=\"${DAVEML_F16_PROP}\"")

  target_compile_options(test_f16_environment PRIVATE $<$<CXX_COMPILER_ID:MSVC>:/utf-8>)

  target_include_directories(test_f16_environment PRIVATE "${PROJECT_SOURCE_DIR}/vendor/Janus/ThirdParty/pugixml")

  target_link_libraries(test_f16_environment PRIVATE Aetherion Catch2::Catch2WithMain Eigen3::Eigen)

  catch_discover_tests(test_f16_environment)
endif()

# --------------------------------------------------------------------------
# Trim weight helper tests
# --------------------------------------------------------------------------

add_executable(test_trim_weight test_TrimWeight.cpp)

target_compile_options(test_trim_weight PRIVATE $<$<CXX_COMPILER_ID:MSVC>:/utf-8>)

target_link_libraries(test_trim_weight PRIVATE Aetherion Catch2::Catch2WithMain Eigen3::Eigen)

catch_discover_tests(test_trim_weight)

# --------------------------------------------------------------------------
# Gravity for orbital flight (ADR-0019); the default stepper records tapes
# --------------------------------------------------------------------------

if(AETHERION_WITH_AD)
  add_executable(test_space_gravity test_SpaceGravityPolicies.cpp)

  target_compile_options(test_space_gravity PRIVATE $<$<CXX_COMPILER_ID:MSVC>:/utf-8>)

  target_compile_definitions(test_space_gravity PRIVATE "EPHEMERIS_DATA_DIR=\"${PROJECT_SOURCE_DIR}/data/ephemeris\"")

  target_link_libraries(test_space_gravity PRIVATE Aetherion Catch2::Catch2WithMain Eigen3::Eigen)

  catch_discover_tests(test_space_gravity)

  add_executable(test_space_drag test_SpaceDragPolicies.cpp)

  target_compile_options(test_space_drag PRIVATE $<$<CXX_COMPILER_ID:MSVC>:/utf-8>)

  target_link_libraries(test_space_drag PRIVATE Aetherion Catch2::Catch2WithMain Eigen3::Eigen)

  catch_discover_tests(test_space_drag)

  add_executable(test_solar_radiation_policy test_SolarRadiationPolicies.cpp)

  target_compile_options(test_solar_radiation_policy PRIVATE $<$<CXX_COMPILER_ID:MSVC>:/utf-8>)

  target_compile_definitions(test_solar_radiation_policy
                             PRIVATE "EPHEMERIS_DATA_DIR=\"${PROJECT_SOURCE_DIR}/data/ephemeris\"")

  target_link_libraries(test_solar_radiation_policy PRIVATE Aetherion Catch2::Catch2WithMain Eigen3::Eigen)

  catch_discover_tests(test_solar_radiation_policy)

  add_executable(test_solar_panel_policy test_SolarPanelPolicies.cpp)

  target_compile_options(test_solar_panel_policy PRIVATE $<$<CXX_COMPILER_ID:MSVC>:/utf-8>)

  target_compile_definitions(test_solar_panel_policy
                             PRIVATE "EPHEMERIS_DATA_DIR=\"${PROJECT_SOURCE_DIR}/data/ephemeris\"")

  target_link_libraries(test_solar_panel_policy PRIVATE Aetherion Catch2::Catch2WithMain Eigen3::Eigen)

  catch_discover_tests(test_solar_panel_policy)
endif()
