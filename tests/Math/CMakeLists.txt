# ------------------------------------------------------------------------------
# Project: Aetherion Copyright (c) 2025-2026, Onur Tuncer, PhD, Istanbul Technical University
#
# SPDX-License-Identifier: MIT License-Filename: LICENSE
# ------------------------------------------------------------------------------

# ADR-0001: Aetherion::Math must be usable on its own. This test links Math and nothing else from Aetherion (not the
# aggregate), so a dependency of Math on any other component fails to link or compile.
add_executable(test_math_target test_MathTarget.cpp)

target_compile_options(test_math_target PRIVATE $<$<CXX_COMPILER_ID:MSVC>:/utf-8>)

target_link_libraries(test_math_target PRIVATE Aetherion::Math Catch2::Catch2WithMain)

include(Catch)
catch_discover_tests(test_math_target)

# Legacy include paths keep resolving to the Math headers; this one links the aggregate like an existing consumer does.
add_executable(test_math_forwarding_headers test_ForwardingHeaders.cpp)

target_compile_options(test_math_forwarding_headers PRIVATE $<$<CXX_COMPILER_ID:MSVC>:/utf-8>)

target_link_libraries(test_math_forwarding_headers PRIVATE Aetherion Catch2::Catch2WithMain)

catch_discover_tests(test_math_forwarding_headers)
