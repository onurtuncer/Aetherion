# ------------------------------------------------------------------------------
# Project: Aetherion Copyright (c) 2025-2026, Onur Tuncer, PhD, Istanbul Technical University
#
# SPDX-License-Identifier: MIT License-Filename: LICENSE
# ------------------------------------------------------------------------------
# src/Examples/RocketAscentEkf/CMakeLists.txt Monte Carlo of the reference invariant EKF on the NASA Scenario 17
# two-stage rocket ascent (ADR-0009).

find_package(Threads REQUIRED)

add_executable(RocketAscentEkf ${CMAKE_CURRENT_SOURCE_DIR}/RocketAscentEkf.cpp)

target_compile_features(RocketAscentEkf PRIVATE cxx_std_23)

target_compile_options(RocketAscentEkf PRIVATE $<$<CXX_COMPILER_ID:MSVC>:/utf-8 /bigobj>)

target_compile_definitions(
  RocketAscentEkf PRIVATE "AETHERION_TWOSTAGE_DML_DIR=\"${PROJECT_SOURCE_DIR}/data/TwoStageRocket_S119_source\"")

target_include_directories(RocketAscentEkf PRIVATE "${PROJECT_SOURCE_DIR}/vendor/Janus/ThirdParty/pugixml")

target_link_libraries(
  RocketAscentEkf
  PRIVATE Aetherion::Aetherion
          Aetherion::Estimation
          Aetherion::Simulation
          CppAD::cppad
          Threads::Threads)
