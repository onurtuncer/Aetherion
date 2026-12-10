# ------------------------------------------------------------------------------
# Project: Aetherion Copyright (c) 2025-2026, Onur Tuncer, PhD, Istanbul Technical University
#
# SPDX-License-Identifier: MIT License-Filename: LICENSE
# ------------------------------------------------------------------------------

include(FetchContent)

FetchContent_Declare(catch2 GIT_REPOSITORY https://github.com/catchorg/Catch2.git GIT_TAG v3.5.2)
FetchContent_MakeAvailable(catch2)

add_subdirectory("ThirdPartyIntegration")
add_subdirectory("Environment")
add_subdirectory("Coordinate")
add_subdirectory("ODE")
add_subdirectory("Aerodynamics")
add_subdirectory("FlightDynamics")
add_subdirectory("Math")
add_subdirectory("Spatial")
add_subdirectory("RigidBody")
add_subdirectory("Serialization")
if(AETHERION_BUILD_SIMULATION)
  add_subdirectory("Simulation")
endif()
add_subdirectory("Estimation")
if(AETHERION_BUILD_EXAMPLES)
  add_subdirectory("Examples")
endif()
