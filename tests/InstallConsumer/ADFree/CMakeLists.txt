# ------------------------------------------------------------------------------
# Project: Aetherion Copyright (c) 2026, Onur Tuncer, PhD, Istanbul Technical University
#
# SPDX-License-Identifier: MIT License-Filename: LICENSE
# ------------------------------------------------------------------------------
# Consumer of an installation built with AETHERION_WITH_AD=OFF (ADR-0007): Dynamics without CppAD.
#
# cmake -S tests/InstallConsumer/ADFree -B <dir> -DCMAKE_PREFIX_PATH=<installation>
# ------------------------------------------------------------------------------
cmake_minimum_required(VERSION 3.26)
project(AetherionADFreeConsumer LANGUAGES CXX)

# Asking for AD must fail here, at configure time.
find_package(Aetherion QUIET COMPONENTS Dynamics AD)
if(Aetherion_FOUND)
  message(FATAL_ERROR "find_package(Aetherion COMPONENTS AD) must fail on an AD-free installation")
endif()

find_package(Aetherion REQUIRED COMPONENTS Dynamics Estimation)
if(Aetherion_WITH_AD)
  message(FATAL_ERROR "Aetherion_WITH_AD is set on an AD-free installation")
endif()
if(TARGET CppAD::cppad)
  message(FATAL_ERROR "an AD-free installation must not define or look for CppAD::cppad")
endif()

add_executable(aetherion_ad_free_consumer main.cpp)
target_link_libraries(aetherion_ad_free_consumer PRIVATE Aetherion::Dynamics Aetherion::Estimation)
if(MSVC)
  target_compile_options(aetherion_ad_free_consumer PRIVATE /utf-8 /bigobj)
endif()
