# ------------------------------------------------------------------------------
# Project: Aetherion Copyright (c) 2026, Onur Tuncer, PhD, Istanbul Technical University
#
# SPDX-License-Identifier: MIT License-Filename: LICENSE
# ------------------------------------------------------------------------------
# src/Environment/CMakeLists.txt
#
# Compiled sources of the Environment component (Aetherion::Environment).
# ------------------------------------------------------------------------------
target_sources(
  AetherionEnvironment
  PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/EarthOrientation.cpp
          ${CMAKE_CURRENT_SOURCE_DIR}/Ephemeris.cpp
          ${CMAKE_CURRENT_SOURCE_DIR}/SphericalHarmonicGravity.cpp
          ${CMAKE_CURRENT_SOURCE_DIR}/Thermosphere.cpp
          ${CMAKE_CURRENT_SOURCE_DIR}/WorldMagneticModel.cpp)
