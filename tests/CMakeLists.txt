# ------------------------------------------------------------------------------
# Project: Aetherion Copyright (c) 2025-2026, Onur Tuncer, PhD, Istanbul Technical University
#
# SPDX-License-Identifier: MIT License-Filename: LICENSE
# ------------------------------------------------------------------------------

include(FetchContent)

FetchContent_Declare(catch2 GIT_REPOSITORY https://github.com/catchorg/Catch2.git GIT_TAG v3.5.2)
FetchContent_MakeAvailable(catch2)

# Component tests that need only Math, Environment, Estimation and Replay.
add_subdirectory("Environment")
add_subdirectory("Coordinate")
add_subdirectory("Math")
add_subdirectory("Spatial")
if(AETHERION_BUILD_SIMULATION)
  add_subdirectory("Simulation")
endif()
add_subdirectory("Estimation")
if(AETHERION_BUILD_DAVEML)
  add_subdirectory("DAVEML")
endif()

# Tests of Aetherion::Dynamics and of everything built on it. Skipped with AETHERION_BUILD_DYNAMICS=OFF.
if(AETHERION_BUILD_DYNAMICS)
  add_subdirectory("ThirdPartyIntegration")
  add_subdirectory("ODE")
  add_subdirectory("Aerodynamics")
  add_subdirectory("FlightDynamics")
  add_subdirectory("RigidBody")
  if(AETHERION_WITH_AD)
    add_subdirectory("Validation/Orbital")
  endif()
  add_subdirectory("Serialization")
endif()
if(AETHERION_BUILD_EXAMPLES AND AETHERION_WITH_AD)
  add_subdirectory("Examples")
endif()
if(AETHERION_BUILD_PX4_BRIDGE)
  add_subdirectory("Px4Bridge")
endif()
