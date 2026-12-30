# ------------------------------------------------------------------------------
# Project: Aetherion Copyright (c) 2025-2026, Onur Tuncer, PhD, Istanbul Technical University
#
# SPDX-License-Identifier: MIT License-Filename: LICENSE
# ------------------------------------------------------------------------------

if(BUILD_DOCS)
  return()
endif()

# ------------------------------------------------------------------------------
# CppAD -- provided by vcpkg on every platform (see vcpkg.json and cmake/VcpkgToolchain.cmake), or by any prefix on
# CMAKE_PREFIX_PATH when the build is configured with -DAETHERION_USE_VCPKG=OFF. cmake/FindCppAD.cmake defines the
# CppAD::cppad imported target; CppAD ships no CMake package configuration of its own. Not searched for with
# AETHERION_WITH_AD=OFF (ADR-0007).
# ------------------------------------------------------------------------------
if(AETHERION_WITH_AD)
  find_package(CppAD MODULE REQUIRED)
  message(STATUS "Using CppAD ${CppAD_VERSION}: ${CppAD_LIBRARY}")
endif()

# ------------------------------------------------------------------------------
# CppADCodeGen -- host-side only (AETHERION_WITH_CPPADCG, vcpkg feature "codegen"). Header-only and shipped without a
# CMake package configuration. CppADCodeGen::cppadcg is linked by the code-generation tests and nothing else: never by
# the Aetherion library, the examples or the FMUs.
# ------------------------------------------------------------------------------
if(AETHERION_WITH_CPPADCG)
  find_path(CppADCodeGen_INCLUDE_DIR NAMES cppad/cg.hpp DOC "Directory containing cppad/cg.hpp")
  if(NOT CppADCodeGen_INCLUDE_DIR)
    message(FATAL_ERROR "AETHERION_WITH_CPPADCG=ON but cppad/cg.hpp was not found. With vcpkg the 'codegen' manifest "
                        "feature installs it; otherwise put CppADCodeGen on CMAKE_PREFIX_PATH.")
  endif()
  add_library(
    CppADCodeGen::cppadcg
    INTERFACE
    IMPORTED
    GLOBAL)
  target_include_directories(CppADCodeGen::cppadcg INTERFACE "${CppADCodeGen_INCLUDE_DIR}")
  target_link_libraries(CppADCodeGen::cppadcg INTERFACE CppAD::cppad)
  message(STATUS "Using CppADCodeGen (host-side, tests only): ${CppADCodeGen_INCLUDE_DIR}")
endif()

# ------------------------------------------------------------------------------
# Eigen3 (vendored headers)
# ------------------------------------------------------------------------------
set(EIGEN3_VENDOR_DIR "${PROJECT_SOURCE_DIR}/vendor/eigen")

if(EXISTS "${EIGEN3_VENDOR_DIR}/Eigen/Dense")
  message(STATUS "Using vendored Eigen headers in ${EIGEN3_VENDOR_DIR}")

  # IMPORTED GLOBAL (matching CppAD::cppad above): a plain, non-imported target would have to join an Aetherion export
  # set. It carries the name Eigen3::Eigen itself rather than being an ALIAS of an internal name: the export records the
  # real name in Aetherion's INTERFACE_LINK_LIBRARIES, and an internal name (eigen3_vendor, before) is unknown to an
  # installed SDK's consumers, whose AetherionConfig.cmake defines Eigen3::Eigen (pre-DOI audit F07).
  add_library(
    Eigen3::Eigen
    INTERFACE
    IMPORTED
    GLOBAL)
  target_include_directories(Eigen3::Eigen INTERFACE "${EIGEN3_VENDOR_DIR}")
else()
  message(FATAL_ERROR "Eigen3 not found: vendored headers at " "${EIGEN3_VENDOR_DIR}/Eigen/Dense")
endif()

# ------------------------------------------------------------------------------
# nlohmann/json (vendored header-only)
# ------------------------------------------------------------------------------
add_library(nlohmann_json INTERFACE)

target_include_directories(nlohmann_json INTERFACE ${CMAKE_CURRENT_SOURCE_DIR}/vendor)

target_compile_definitions(nlohmann_json INTERFACE NLOHMANN_JSON_HEADER_ONLY)

# ------------------------------------------------------------------------------
# ecos (vendored submodule) -- FMI co-simulation engine, used only by the FMU smoke test under
# tests/ThirdPartyIntegration. It is added only when the tests are built, so the library, examples and FMUs configure
# from a source archive that has no submodules (a `git archive` or a GitHub source tarball -- pre-DOI audit finding
# R01). With tests on, a missing submodule is a clear error instead of CMake's "does not contain a CMakeLists.txt".
# ------------------------------------------------------------------------------
# ecos is used only by the dynamics-side integration tests (ThirdPartyIntegration), so an estimator-only tree skips it.
if((AETHERION_BUILD_TESTS AND AETHERION_BUILD_DYNAMICS) OR AETHERION_BUILD_PX4_BRIDGE)
  if(NOT EXISTS "${PROJECT_SOURCE_DIR}/vendor/ecos/CMakeLists.txt")
    message(
      FATAL_ERROR
        "vendor/ecos is empty: the ecos submodule is needed by the test suite and the PX4 bridge. Run
" "  git submodule update --init vendor/ecos
" "or configure with -DAETHERION_BUILD_TESTS=OFF to build without tests.")
  endif()
  set(ECOS_BUILD_TESTS OFF CACHE BOOL "" FORCE)
  set(ECOS_BUILD_EXAMPLES OFF CACHE BOOL "" FORCE)
  set(ECOS_BUILD_CLI OFF CACHE BOOL "" FORCE)
  set(ECOS_BUILD_CLIB OFF CACHE BOOL "" FORCE)
  set(ECOS_WITH_PROXYFMU OFF CACHE BOOL "" FORCE)
  set(_aetherion_ecos_bin "${CMAKE_CURRENT_BINARY_DIR}/vendor/ecos")
  add_subdirectory("${PROJECT_SOURCE_DIR}/vendor/ecos" "${_aetherion_ecos_bin}" EXCLUDE_FROM_ALL)
  # ecos downloads subprocess.h from the master branch of its repository at configure time, so what the tests compile
  # could change without any change here (second pre-DOI audit). Replace it with the file at a fixed commit, checked by
  # hash; with the hash matching, file(DOWNLOAD) leaves an identical file alone.
  file(
    DOWNLOAD
    "https://raw.githubusercontent.com/Ecos-platform/subprocess.h/b49c56e9fe214488493021017bf3954b91c7c1f5/subprocess.h"
    "${_aetherion_ecos_bin}/thirdparty/subprocess/subprocess.h"
    EXPECTED_HASH SHA256=0bf208a408ba2c7e63739d62a0a492a13f90b0113214776835c855629ef90043
    TLS_VERIFY ON)
endif()

# ------------------------------------------------------------------------------
# Tracy and Google Benchmark -- development tools, only with their options (ADR-0017). Pinned to a commit.
# ------------------------------------------------------------------------------
if(AETHERION_ENABLE_TRACY OR AETHERION_BUILD_BENCHMARKS)
  include(FetchContent)
endif()

if(AETHERION_ENABLE_TRACY)
  # The client is linked into each program and each FMU. It collects nothing until a viewer connects, and only from this
  # computer.
  set(TRACY_STATIC ON CACHE BOOL "" FORCE)
  set(TRACY_ENABLE ON CACHE BOOL "" FORCE)
  set(TRACY_ON_DEMAND ON CACHE BOOL "" FORCE)
  set(TRACY_ONLY_LOCALHOST ON CACHE BOOL "" FORCE)
  set(TRACY_NO_BROADCAST ON CACHE BOOL "" FORCE)
  set(TRACY_NO_SYSTEM_TRACING ON CACHE BOOL "" FORCE)
  FetchContent_Declare(tracy GIT_REPOSITORY https://github.com/wolfpld/tracy.git
                       GIT_TAG 5d542dc09f3d9378d005092a4ad446bd405f819a) # v0.11.1
  FetchContent_MakeAvailable(tracy)
endif()

if(AETHERION_BUILD_BENCHMARKS)
  set(BENCHMARK_ENABLE_TESTING OFF CACHE BOOL "" FORCE)
  set(BENCHMARK_ENABLE_INSTALL OFF CACHE BOOL "" FORCE)
  set(BENCHMARK_ENABLE_WERROR OFF CACHE BOOL "" FORCE)
  FetchContent_Declare(googlebenchmark GIT_REPOSITORY https://github.com/google/benchmark.git
                       GIT_TAG 192ef10025eb2c4cdd392bc502f0c852196baa48) # v1.9.5
  FetchContent_MakeAvailable(googlebenchmark)
endif()
