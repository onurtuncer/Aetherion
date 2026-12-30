# ------------------------------------------------------------------------------
# Project: Aetherion Copyright (c) 2026, Onur Tuncer, PhD, Istanbul Technical University
#
# SPDX-License-Identifier: MIT License-Filename: LICENSE
# ------------------------------------------------------------------------------
# Benchmark programs (ADR-0017). benchmarks/bench.py runs them and records what they were run with.
#
# aetherion_kernels    repeatable kernels, Google Benchmark aetherion_step_host  times every fmi2DoStep of an FMU; links
# nothing of Aetherion
# ------------------------------------------------------------------------------

add_executable(aetherion_kernels kernels.cpp)
target_link_libraries(aetherion_kernels PRIVATE Aetherion::Dynamics benchmark::benchmark)
target_compile_definitions(aetherion_kernels
                           PRIVATE AETHERION_BENCH_DATA_DIR="${PROJECT_SOURCE_DIR}/data/F16_S119_source")
if(MSVC)
  target_compile_options(aetherion_kernels PRIVATE /utf-8 /bigobj)
endif()

add_executable(aetherion_step_host step_host.cpp)
target_compile_features(aetherion_step_host PRIVATE cxx_std_23)
target_include_directories(aetherion_step_host SYSTEM
                           PRIVATE "${PROJECT_SOURCE_DIR}/vendor/fmu4cpp/export/include/fmi2")
target_link_libraries(aetherion_step_host PRIVATE ${CMAKE_DL_LIBS})
