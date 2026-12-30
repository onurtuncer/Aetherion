# ------------------------------------------------------------------------------
# Project: Aetherion Copyright (c) 2026, Onur Tuncer, PhD, Istanbul Technical University
#
# SPDX-License-Identifier: MIT License-Filename: LICENSE
# ------------------------------------------------------------------------------
# aetherion_px4_bridge (ADR-0008): a host application, off by default, neither installed nor exported. It links Math and
# Environment for the magnetic field, ecos to load FMUs, and the vendored MAVLink headers. It must not link Dynamics,
# Estimation or the aggregate, and no component may link it (aetherion_check_component_graph()).
# ------------------------------------------------------------------------------

add_library(
  aetherion_px4_bridge_core STATIC
  src/ActuatorMap.cpp
  src/Bridge.cpp
  src/HilEncoder.cpp
  src/IdealProjection.cpp
  src/Lockstep.cpp
  src/MeasurementContract.cpp
  src/Profile.cpp
  src/TcpLink.cpp
  src/Vehicle.cpp)

target_compile_features(aetherion_px4_bridge_core PUBLIC cxx_std_23)
target_include_directories(aetherion_px4_bridge_core PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}/src")
target_include_directories(aetherion_px4_bridge_core SYSTEM PUBLIC "${PROJECT_SOURCE_DIR}/vendor/mavlink")
target_include_directories(aetherion_px4_bridge_core SYSTEM PRIVATE "${PROJECT_SOURCE_DIR}/vendor"
                                                                    "${PROJECT_SOURCE_DIR}/vendor/ecos/src/util")
target_link_libraries(aetherion_px4_bridge_core PUBLIC Aetherion::Environment libecos)
if(WIN32)
  target_link_libraries(aetherion_px4_bridge_core PUBLIC ws2_32)
endif()
if(MSVC)
  target_compile_options(aetherion_px4_bridge_core PRIVATE /utf-8 /bigobj)
endif()

add_executable(aetherion_px4_bridge src/main.cpp)
target_link_libraries(aetherion_px4_bridge PRIVATE aetherion_px4_bridge_core)
