# ------------------------------------------------------------------------------
# Project: Aetherion Copyright (c) 2025-2026, Onur Tuncer, PhD, Istanbul Technical University
#
# SPDX-License-Identifier: MIT License-Filename: LICENSE
# ------------------------------------------------------------------------------

add_executable(test_atmosphere test_atmosphere.cpp test_atmosphere_offsets.cpp)

target_link_libraries(test_atmosphere PRIVATE Aetherion::Environment Catch2::Catch2WithMain Eigen3::Eigen)

include(Catch)
catch_discover_tests(test_atmosphere)

# add_test(NAME atmosphere_tests COMMAND test_atmosphere)

add_executable(test_gravity test_gravity.cpp "../RigidBody/test_GravitationalWrench.cpp")

target_link_libraries(test_gravity PRIVATE Aetherion::Environment Catch2::Catch2WithMain Eigen3::Eigen)

include(Catch)
catch_discover_tests(test_gravity)

# add_test(NAME gravity_tests COMMAND test_gravity)

add_executable(test_wind_geometry test_wind_geometry.cpp)

target_link_libraries(test_wind_geometry PRIVATE Aetherion::Environment Catch2::Catch2WithMain Eigen3::Eigen)

include(Catch)
catch_discover_tests(test_wind_geometry)

# --------------------------------------------------------------------------
# Dryden turbulence statistics
# --------------------------------------------------------------------------

add_executable(test_dryden_turbulence test_DrydenTurbulence.cpp)

target_compile_options(test_dryden_turbulence PRIVATE $<$<CXX_COMPILER_ID:MSVC>:/utf-8>)

target_link_libraries(test_dryden_turbulence PRIVATE Aetherion::Environment Catch2::Catch2WithMain Eigen3::Eigen)

include(Catch)
catch_discover_tests(test_dryden_turbulence)
if(AETHERION_PAPER_TESTS)
  catch_discover_tests(
    test_dryden_turbulence
    TEST_SPEC
    "[paper]"
    PROPERTIES
    LABELS
    "paper")
endif()

# --------------------------------------------------------------------------
# World Magnetic Model against NOAA's reference values
# --------------------------------------------------------------------------

add_executable(test_world_magnetic_model test_WorldMagneticModel.cpp)

target_compile_definitions(test_world_magnetic_model
                           PRIVATE AETHERION_WMM_TEST_VALUES="${PROJECT_SOURCE_DIR}/vendor/wmm/WMM2025_TestValues.txt")

target_link_libraries(test_world_magnetic_model PRIVATE Aetherion::Environment Catch2::Catch2WithMain Eigen3::Eigen)

include(Catch)
catch_discover_tests(test_world_magnetic_model)

# --------------------------------------------------------------------------
# Spherical-harmonic gravity (ADR-0019)
# --------------------------------------------------------------------------

add_executable(test_spherical_harmonic_gravity test_SphericalHarmonicGravity.cpp)

target_compile_options(test_spherical_harmonic_gravity PRIVATE $<$<CXX_COMPILER_ID:MSVC>:/utf-8>)

target_link_libraries(test_spherical_harmonic_gravity PRIVATE Aetherion::Environment Catch2::Catch2WithMain)

catch_discover_tests(test_spherical_harmonic_gravity)

# --------------------------------------------------------------------------
# Sun and Moon (ADR-0019)
# --------------------------------------------------------------------------

add_executable(test_ephemeris test_Ephemeris.cpp)

target_compile_options(test_ephemeris PRIVATE $<$<CXX_COMPILER_ID:MSVC>:/utf-8>)

target_compile_definitions(test_ephemeris PRIVATE "EPHEMERIS_DATA_DIR=\"${PROJECT_SOURCE_DIR}/data/ephemeris\"")

target_link_libraries(test_ephemeris PRIVATE Aetherion::Environment Catch2::Catch2WithMain)

catch_discover_tests(test_ephemeris)

add_executable(test_earth_orientation test_EarthOrientation.cpp)

target_compile_options(test_earth_orientation PRIVATE $<$<CXX_COMPILER_ID:MSVC>:/utf-8>)

target_link_libraries(test_earth_orientation PRIVATE Aetherion::Environment Catch2::Catch2WithMain Eigen3::Eigen)

catch_discover_tests(test_earth_orientation)

# --------------------------------------------------------------------------
# Thermosphere (ADR-0020)
# --------------------------------------------------------------------------

add_executable(test_thermosphere test_Thermosphere.cpp)

target_compile_options(test_thermosphere PRIVATE $<$<CXX_COMPILER_ID:MSVC>:/utf-8>)

target_link_libraries(test_thermosphere PRIVATE Aetherion::Environment Catch2::Catch2WithMain)

catch_discover_tests(test_thermosphere)

# --------------------------------------------------------------------------
# From the ground to space (ADR-0022)
# --------------------------------------------------------------------------

add_executable(test_ground_to_space_atmosphere test_GroundToSpaceAtmosphere.cpp)

target_compile_options(test_ground_to_space_atmosphere PRIVATE $<$<CXX_COMPILER_ID:MSVC>:/utf-8>)

target_link_libraries(test_ground_to_space_atmosphere PRIVATE Aetherion::Environment Catch2::Catch2WithMain)

catch_discover_tests(test_ground_to_space_atmosphere)

# --------------------------------------------------------------------------
# Pressure of sunlight (ADR-0021)
# --------------------------------------------------------------------------

add_executable(test_solar_radiation test_SolarRadiation.cpp)

target_compile_options(test_solar_radiation PRIVATE $<$<CXX_COMPILER_ID:MSVC>:/utf-8>)

target_link_libraries(test_solar_radiation PRIVATE Aetherion::Environment Catch2::Catch2WithMain)

catch_discover_tests(test_solar_radiation)
