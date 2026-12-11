# ------------------------------------------------------------------------------
# Project: Aetherion Copyright (c) 2025, Onur Tuncer, PhD, Istanbul Technical University
#
# SPDX-License-Identifier: MIT License-Filename: LICENSE
# ------------------------------------------------------------------------------

add_subdirectory(F16Plant)
add_subdirectory(F16Autopilot)
add_subdirectory(TwoStageRocket)

# The plant FMUs as one buildable group: `cmake --build . --target AetherionPlantFMUs`. They link Aetherion::Dynamics;
# F16Autopilot is a controller adapter and is not part of the group.
add_custom_target(AetherionPlantFMUs DEPENDS F16Plant_fmi2 TwoStageRocket_fmi2 COMMENT "Building the plant FMUs")
