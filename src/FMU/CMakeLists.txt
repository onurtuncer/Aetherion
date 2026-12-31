# ------------------------------------------------------------------------------
# Project: Aetherion Copyright (c) 2025, Onur Tuncer, PhD, Istanbul Technical University
#
# SPDX-License-Identifier: MIT License-Filename: LICENSE
# ------------------------------------------------------------------------------

add_subdirectory(F16Autopilot)

# The plants trim and step with automatic differentiation (ADR-0007). They are also one buildable group: `cmake --build
# . --target AetherionPlantFMUs`. They link Aetherion::Dynamics; F16Autopilot is a controller adapter and is not part of
# the group.
if(AETHERION_WITH_AD)
  add_subdirectory(F16Plant)
  add_subdirectory(TwoStageRocket)
  add_custom_target(AetherionPlantFMUs DEPENDS F16Plant_fmi2 TwoStageRocket_fmi2 COMMENT "Building the plant FMUs")
endif()
