# ------------------------------------------------------------------------------
# Project: Aetherion Copyright (c) 2026, Onur Tuncer, PhD, Istanbul Technical University
#
# SPDX-License-Identifier: MIT License-Filename: LICENSE
# ------------------------------------------------------------------------------

include(Catch)

# A decoder FMU that publishes the measurement contract from truth. It is a test double, not a sensor (ADR-0008).
generatefmu(
  TestDecoder
  FMI_VERSIONS
  fmi2
  SOURCES
  "${CMAKE_CURRENT_SOURCE_DIR}/TestDecoderFMU.cpp")

add_executable(
  test_px4_bridge
  test_ActuatorMap.cpp
  test_Bridge.cpp
  test_HilEncoder.cpp
  test_IdealProjection.cpp
  test_Lockstep.cpp
  test_MeasurementContract.cpp
  test_Profile.cpp)
target_link_libraries(test_px4_bridge PRIVATE aetherion_px4_bridge_core Catch2::Catch2WithMain)
target_include_directories(test_px4_bridge SYSTEM PRIVATE "${PROJECT_SOURCE_DIR}/vendor")
target_compile_definitions(
  test_px4_bridge
  PRIVATE PX4_BRIDGE_CONTRACT_FILE="${PROJECT_SOURCE_DIR}/interfaces/px4_measurement_v1.json"
          PX4_BRIDGE_F16_PROFILE="${PROJECT_SOURCE_DIR}/tools/px4_bridge/profiles/f16.json"
          PX4_BRIDGE_FMU_DIR="${CMAKE_BINARY_DIR}/models/fmi2")
add_dependencies(
  test_px4_bridge
  TestDecoder_fmi2
  F16Plant_fmi2
  F16Autopilot_fmi2)
if(MSVC)
  target_compile_options(test_px4_bridge PRIVATE /utf-8 /bigobj)
endif()

# ecos unpacks FMUs with `unzip` or `tar`, chosen from $SHELL on Windows. As in tests/ThirdPartyIntegration, ask for
# `unzip` only where it is on PATH; elsewhere ecos falls back to the `tar` of Windows.
set(_px4_bridge_test_properties "")
if(WIN32)
  find_program(
    AETHERION_UNZIP_EXECUTABLE
    unzip
    NO_CMAKE_PATH
    NO_CMAKE_ENVIRONMENT_PATH
    NO_CMAKE_SYSTEM_PATH)
  mark_as_advanced(AETHERION_UNZIP_EXECUTABLE)
  if(AETHERION_UNZIP_EXECUTABLE)
    set(_px4_bridge_test_properties PROPERTIES ENVIRONMENT "SHELL=bash")
  endif()
endif()
catch_discover_tests(test_px4_bridge ${_px4_bridge_test_properties})
