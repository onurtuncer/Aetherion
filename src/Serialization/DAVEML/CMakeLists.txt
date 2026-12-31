# ------------------------------------------------------------------------------
# Project: Aetherion Copyright (c) 2025-2026, Onur Tuncer, PhD, Istanbul Technical University
#
# SPDX-License-Identifier: MIT License-Filename: LICENSE
# ------------------------------------------------------------------------------
# src/Serialization/DAVEML/CMakeLists.txt
#
# Aetherion::DAVEML (ADR-0015): validation of DAVE-ML files, their evaluation and the runner of the check cases in them.
# It depends on Math only. pugixml (vendored via Janus, MIT license) is compiled in and stays private. The F-16 adapters
# in this directory belong to Dynamics, see ../CMakeLists.txt.
# ------------------------------------------------------------------------------

set(PUGIXML_DIR "${PROJECT_SOURCE_DIR}/vendor/Janus/ThirdParty/pugixml")

target_sources(
  AetherionDAVEML
  PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/DAVEMLCheckRunner.cpp
          ${CMAKE_CURRENT_SOURCE_DIR}/DAVEMLImport.cpp
          ${CMAKE_CURRENT_SOURCE_DIR}/DAVEMLModel.cpp
          ${CMAKE_CURRENT_SOURCE_DIR}/DAVEMLPlan.cpp
          ${CMAKE_CURRENT_SOURCE_DIR}/DAVEMLReader.cpp
          ${PUGIXML_DIR}/pugixml.cpp)

target_include_directories(AetherionDAVEML PRIVATE ${PUGIXML_DIR})
