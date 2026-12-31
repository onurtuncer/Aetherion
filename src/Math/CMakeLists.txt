# ------------------------------------------------------------------------------
# Project: Aetherion Copyright (c) 2025-2026, Onur Tuncer, PhD, Istanbul Technical University
#
# SPDX-License-Identifier: MIT License-Filename: LICENSE
# ------------------------------------------------------------------------------
# src/Math/CMakeLists.txt
#
# Aetherion::Math -- foundational layer of the ADR-0001 component graph: SO(3), SE(3) and SE_2(3) Lie-group primitives,
# scalar/AD abstractions and the spatial algebra. It depends on nothing else in Aetherion (Eigen and, with
# AETHERION_WITH_AD, CppAD); the include-boundary check in tools/architecture enforces this. The legacy
# Aetherion::Aetherion target links it PUBLIC, so existing consumers keep working and no object is compiled twice.
# ------------------------------------------------------------------------------

if(AETHERION_BUILD_SHARED)
  add_library(AetherionMath SHARED)
else()
  add_library(AetherionMath STATIC)
endif()

add_library(Aetherion::Math ALIAS AetherionMath)
set_target_properties(AetherionMath PROPERTIES EXPORT_NAME Math)

target_compile_features(AetherionMath PUBLIC cxx_std_23)

target_include_directories(
  AetherionMath
  PUBLIC $<BUILD_INTERFACE:${PROJECT_SOURCE_DIR}>
         $<BUILD_INTERFACE:${PROJECT_BINARY_DIR}/generated>
         $<BUILD_INTERFACE:${PROJECT_SOURCE_DIR}/vendor/eigen>
         $<INSTALL_INTERFACE:include>)

target_link_libraries(AetherionMath PUBLIC Eigen3::Eigen)
if(AETHERION_WITH_AD)
  target_link_libraries(AetherionMath PUBLIC CppAD::cppad)
endif()

# Trace zones (ADR-0017). PUBLIC: every translation unit that instantiates a template with zones must agree on them.
if(AETHERION_ENABLE_TRACY)
  target_link_libraries(AetherionMath PUBLIC Tracy::TracyClient)
  target_compile_definitions(AetherionMath PUBLIC AETHERION_TRACY)
endif()

target_sources(AetherionMath PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/Lie/SE3.cpp)
