# ------------------------------------------------------------------------------
# Project: Aetherion Copyright (c) 2025-2026, Onur Tuncer, PhD, Istanbul Technical University
#
# SPDX-License-Identifier: MIT License-Filename: LICENSE
# ------------------------------------------------------------------------------
# src/Coordinate/CMakeLists.txt
#
# Coordinate transformations belong to the Environment component (Aetherion::Environment).
# ------------------------------------------------------------------------------
target_sources(AetherionEnvironment PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/ECEFtoGeodetic.cpp
                                            ${CMAKE_CURRENT_SOURCE_DIR}/InertialToLocal.cpp)
