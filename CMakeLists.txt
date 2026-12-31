# ------------------------------------------------------------------------------
# Project: Aetherion Copyright (c) 2025-2026, Onur Tuncer, PhD, Istanbul Technical University
#
# SPDX-License-Identifier: MIT License-Filename: LICENSE
# ------------------------------------------------------------------------------

cmake_minimum_required(VERSION 3.26)

file(STRINGS "${CMAKE_CURRENT_SOURCE_DIR}/version.txt" projectVersion)

# file(STRINGS) does not register a configure-time dependency, so editing version.txt alone would leave PROJECT_VERSION
# stale in an incremental build -- and that version is what each FMU stamps into modelDescription.xml for downstream
# version-floor checks.
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${CMAKE_CURRENT_SOURCE_DIR}/version.txt")

# version.txt may carry a leading "v"/"V" (e.g. "v0.11.3", matching the git tag convention) -- project(VERSION ...)
# requires a plain numeric MAJOR.MINOR.PATCH, so strip it before use.
string(
  REGEX
  REPLACE "^[vV]"
          ""
          projectVersion
          "${projectVersion}")

# ------------------------------------------------------------------------------
# Dependency provider -- must run before project(), the last point at which CMAKE_TOOLCHAIN_FILE can be set
# ------------------------------------------------------------------------------
include("${CMAKE_CURRENT_SOURCE_DIR}/cmake/VcpkgToolchain.cmake")

project(
  Aetherion
  VERSION ${projectVersion}
  DESCRIPTION "Flight dynamics simulation library with FMI/FMU support"
  LANGUAGES CXX)

# ------------------------------------------------------------------------------
# CMake module path� -- must come before any include() that uses it
# ------------------------------------------------------------------------------
list(APPEND CMAKE_MODULE_PATH "${PROJECT_SOURCE_DIR}/cmake")

# ------------------------------------------------------------------------------
# Options � all option() declarations live here, parsed before anything else
# ------------------------------------------------------------------------------
include(cmake/AetherionOptions.cmake)

# ------------------------------------------------------------------------------
# Global compiler settings
# ------------------------------------------------------------------------------
set(CMAKE_WINDOWS_EXPORT_ALL_SYMBOLS ON)
set(CMAKE_POSITION_INDEPENDENT_CODE ON)

if(AETHERION_WARNINGS_AS_ERRORS)
  if(MSVC)
    add_compile_options(/WX)
  else()
    add_compile_options(-Werror)
  endif()
endif()

if(AETHERION_ENABLE_COVERAGE)
  if(MSVC)
    message(WARNING "[Aetherion] Coverage instrumentation is not supported with MSVC.")
  else()
    # Atomic counters: tests that evaluate one model from several threads lose updates otherwise, and gcov then derives
    # negative branch counts, which gcovr rejects. The preset gcc-debug has the same flag.
    add_compile_options(--coverage -fprofile-update=atomic)
    add_link_options(--coverage)
  endif()
endif()

# ------------------------------------------------------------------------------
# Docs-only build � configure only the doc target and exit early
# ------------------------------------------------------------------------------
if(BUILD_DOCS)
  add_subdirectory(doc)
  return()
endif()

include("cmake/generate_fmu.cmake")
include(GNUInstallDirs)

# ------------------------------------------------------------------------------
# Vendored dependencies
# ------------------------------------------------------------------------------
# --- fmu4cpp vendor integration ---
# BUILD_TESTING is intentionally NOT forced via CACHE here: that would permanently overwrite the global cache entry and
# disable CTest for a parent project consuming Aetherion via FetchContent/add_subdirectory. A plain (non-CACHE)
# directory-scoped set() shadows it for this add_subdirectory() call only, keeping fmu4cpp's own "test" target from
# colliding with CTest's reserved "test" target without touching the outer project's cache.
set(BUILD_TESTING OFF)
set(FMU4CPP_BUILD_TESTS OFF CACHE BOOL "" FORCE)
set(FMU4CPP_TESTS OFF CACHE BOOL "" FORCE)
# Only configured when something uses it: FMUs, the install rules (generateFMU() for consumers), or the dynamics tests
# (the feedthrough FMU). An estimator-only tree does not touch it.
if(AETHERION_BUILD_FMUS OR AETHERION_INSTALL OR (AETHERION_BUILD_TESTS AND AETHERION_BUILD_DYNAMICS))
  add_subdirectory(vendor/fmu4cpp/export EXCLUDE_FROM_ALL)
endif()

# ------------------------------------------------------------------------------
# Other vendored dependencies (Eigen, nlohmann_json, CppAD, ecos, �)
# ------------------------------------------------------------------------------
include(Dependencies)

# ------------------------------------------------------------------------------
# Library + FMU targets
# ------------------------------------------------------------------------------
add_subdirectory(src)

# PX4 SITL bridge (ADR-0008), a host tool over the plant FMUs.
if(AETHERION_BUILD_PX4_BRIDGE)
  add_subdirectory(tools/px4_bridge)
endif()

# Host-side estimator code generator (ADR-0001, step 4) and the estimator maps the golden-vector tests share with it.
if(AETHERION_BUILD_TESTS OR AETHERION_WITH_CPPADCG)
  add_subdirectory(tools/estimator_codegen)
endif()

# ------------------------------------------------------------------------------
# Link-direction guards (ADR-0001) over the finished graph: component targets, FMU infrastructure and host tools.
# ------------------------------------------------------------------------------
aetherion_check_component_graph()

# ------------------------------------------------------------------------------
# Static analysis
# ------------------------------------------------------------------------------
if(ENABLE_STATIC_ANALYSIS)
  include(cppcheck)
endif()

# ------------------------------------------------------------------------------
# Tests
# ------------------------------------------------------------------------------
if(AETHERION_BUILD_TESTS)
  include(CTest)
  enable_testing()
  add_subdirectory(tests)
endif()

# ------------------------------------------------------------------------------
# Benchmarks (ADR-0017)
# ------------------------------------------------------------------------------
if(AETHERION_BUILD_BENCHMARKS)
  add_subdirectory(benchmarks)
endif()

# ------------------------------------------------------------------------------
# Examples
# ------------------------------------------------------------------------------
if(AETHERION_BUILD_EXAMPLES)
  add_subdirectory(src/Examples)
endif()

# ------------------------------------------------------------------------------
# Install rules (optional, guarded by AETHERION_INSTALL=ON)
# ------------------------------------------------------------------------------
if(AETHERION_INSTALL)
  include(CMakePackageConfigHelpers)

  # fmu4cpp OBJECT libraries cannot be installed/exported directly. Wrap them in thin static libraries that can be
  # exported as targets.
  add_library(aetherion_fmu4cpp_base STATIC)
  target_sources(aetherion_fmu4cpp_base PRIVATE $<TARGET_OBJECTS:fmu4cpp_base>)
  target_include_directories(
    aetherion_fmu4cpp_base PUBLIC $<BUILD_INTERFACE:${PROJECT_SOURCE_DIR}/vendor/fmu4cpp/export/include>
                                  $<INSTALL_INTERFACE:include>)
  set_target_properties(aetherion_fmu4cpp_base PROPERTIES EXPORT_NAME fmu4cpp_base)

  add_library(aetherion_fmu4cpp_fmi2 STATIC)
  target_sources(aetherion_fmu4cpp_fmi2 PRIVATE $<TARGET_OBJECTS:fmu4cpp_fmi2>)
  target_compile_definitions(aetherion_fmu4cpp_fmi2 PUBLIC FMI2)
  target_include_directories(
    aetherion_fmu4cpp_fmi2 PUBLIC $<BUILD_INTERFACE:${PROJECT_SOURCE_DIR}/vendor/fmu4cpp/export/include>
                                  $<INSTALL_INTERFACE:include>)
  set_target_properties(aetherion_fmu4cpp_fmi2 PROPERTIES EXPORT_NAME fmu4cpp_fmi2)

  add_library(aetherion_fmu4cpp_fmi3 STATIC)
  target_sources(aetherion_fmu4cpp_fmi3 PRIVATE $<TARGET_OBJECTS:fmu4cpp_fmi3>)
  target_compile_definitions(aetherion_fmu4cpp_fmi3 PUBLIC FMI3)
  target_include_directories(
    aetherion_fmu4cpp_fmi3 PUBLIC $<BUILD_INTERFACE:${PROJECT_SOURCE_DIR}/vendor/fmu4cpp/export/include>
                                  $<INSTALL_INTERFACE:include>)
  set_target_properties(aetherion_fmu4cpp_fmi3 PROPERTIES EXPORT_NAME fmu4cpp_fmi3)

  # Aetherion::FMU (ADR-0001): the optional FMI packaging infrastructure as a component of its own. It carries the
  # fmu4cpp base library and, through the exported descriptionGenerator and generateFMU(), what a consumer needs to
  # build an FMU. The FMI 2 and FMI 3 wrappers stay separate targets because a model links one of them. It knows no
  # concrete plant or estimator: those adapters link Aetherion::Dynamics or Aetherion::Estimation and consume this
  # infrastructure, never the other way round.
  add_library(AetherionFMU INTERFACE)
  add_library(Aetherion::FMU ALIAS AetherionFMU)
  set_target_properties(AetherionFMU PROPERTIES EXPORT_NAME FMU)
  target_link_libraries(AetherionFMU INTERFACE aetherion_fmu4cpp_base)

  # descriptionGenerator tool (needed by generateFMU()). fmu4cpp is added EXCLUDE_FROM_ALL, so without an FMU in the
  # build nothing built it and `cmake --install` failed on the missing executable. It is exported as
  # Aetherion::descriptionGenerator so that generateFMU() in a consumer of the installation can run it (second pre-DOI
  # audit, N05: it was called by bare name).
  set_target_properties(descriptionGenerator PROPERTIES EXCLUDE_FROM_ALL OFF)

  # ── Library targets ──────────────────────────────────────────────────────────
  #
  # One export file per component (ADR-0001), so that find_package(Aetherion COMPONENTS X) defines X and what X needs
  # and nothing else. AetherionConfig.cmake includes AetherionMathTargets.cmake, AetherionEnvironmentTargets.cmake, ...
  # for the requested components and their dependencies; the aggregate Aetherion::Aetherion (every component) is loaded
  # only when no component is named. All files share the namespace Aetherion::, so a component's file refers to the
  # targets of the components it depends on by their final names.
  set(_aetherion_export_dir ${CMAKE_INSTALL_LIBDIR}/cmake/Aetherion)
  set(_aetherion_component_exports
      Math
      Environment
      Estimation
      Replay)
  foreach(_aetherion_component DAVEML Dynamics)
    if(TARGET Aetherion${_aetherion_component})
      list(APPEND _aetherion_component_exports ${_aetherion_component})
    endif()
  endforeach()

  foreach(_aetherion_component IN LISTS _aetherion_component_exports)
    install(
      TARGETS Aetherion${_aetherion_component}
      EXPORT Aetherion${_aetherion_component}Targets
      ARCHIVE DESTINATION ${CMAKE_INSTALL_LIBDIR}
      LIBRARY DESTINATION ${CMAKE_INSTALL_LIBDIR}
      RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR})
    install(
      EXPORT Aetherion${_aetherion_component}Targets
      FILE Aetherion${_aetherion_component}Targets.cmake
      NAMESPACE Aetherion::
      DESTINATION ${_aetherion_export_dir})
  endforeach()

  # The FMI infrastructure: the FMU component, the fmu4cpp wrappers and the description generator generateFMU() runs.
  install(
    TARGETS AetherionFMU
            aetherion_fmu4cpp_base
            aetherion_fmu4cpp_fmi2
            aetherion_fmu4cpp_fmi3
            descriptionGenerator
    EXPORT AetherionFMUTargets
    ARCHIVE DESTINATION ${CMAKE_INSTALL_LIBDIR}
    LIBRARY DESTINATION ${CMAKE_INSTALL_LIBDIR}
    RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR})
  install(
    EXPORT AetherionFMUTargets
    FILE AetherionFMUTargets.cmake
    NAMESPACE Aetherion::
    DESTINATION ${_aetherion_export_dir})

  # The aggregate: loaded only when every component is wanted (no COMPONENTS given).
  install(
    TARGETS Aetherion
    EXPORT AetherionAggregateTargets
    ARCHIVE DESTINATION ${CMAKE_INSTALL_LIBDIR}
    LIBRARY DESTINATION ${CMAKE_INSTALL_LIBDIR}
    RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR})
  install(
    EXPORT AetherionAggregateTargets
    FILE AetherionAggregateTargets.cmake
    NAMESPACE Aetherion::
    DESTINATION ${_aetherion_export_dir})

  # ── Headers ────────────────────────────────────────────────────────────────── Aetherion public headers →
  # include/Aetherion/
  install(
    DIRECTORY Aetherion/
    DESTINATION ${CMAKE_INSTALL_INCLUDEDIR}/Aetherion
    FILES_MATCHING
    PATTERN "*.h"
    PATTERN "*.hpp"
    # SE3.h includes SE3.inl; without it an installed Aetherion::Math cannot compile SE3.
    PATTERN "*.inl")
  # The generated <Aetherion/Config.h>.
  install(FILES "${PROJECT_BINARY_DIR}/generated/Aetherion/Config.h" DESTINATION ${CMAKE_INSTALL_INCLUDEDIR}/Aetherion)

  # fmu4cpp public headers → include/fmu4cpp/ and include/fmi2/ etc.
  install(
    DIRECTORY vendor/fmu4cpp/export/include/
    DESTINATION ${CMAKE_INSTALL_INCLUDEDIR}
    FILES_MATCHING
    PATTERN "*.h"
    PATTERN "*.hpp")

  # Eigen3 headers → include/Eigen/
  install(DIRECTORY vendor/eigen/Eigen DESTINATION ${CMAKE_INSTALL_INCLUDEDIR})

  # nlohmann/json (single header) → include/nlohmann/json.hpp; public Serialization headers include it.
  install(FILES vendor/nlohmann/json.hpp DESTINATION ${CMAKE_INSTALL_INCLUDEDIR}/nlohmann)

  if(AETHERION_WITH_AD)
    # CppAD headers and cppad_lib → alongside Aetherion, so the installed SDK is self-contained (Aetherion's public
    # headers include <cppad/cppad.hpp>). Sources are wherever find_package(CppAD) located them -- vcpkg's
    # vcpkg_installed tree by default. AetherionConfig.cmake prefers a CppAD found on the consumer's own prefix and only
    # falls back to these copies.
    install(
      DIRECTORY "${CppAD_INCLUDE_DIR}/cppad"
      DESTINATION ${CMAKE_INSTALL_INCLUDEDIR}
      FILES_MATCHING
      PATTERN "*.h"
      PATTERN "*.hpp")

    # A shared CppAD from a distribution package is found as an unversioned symlink (libcppad_lib.so ->
    # libcppad_lib.so.N). install(FILES) copies the link, not its target, which left the SDK with a dangling link
    # (pre-DOI audit F07): install the file the link resolves to as well.
    if(CppAD_LIBRARY_RELEASE)
      install(FILES "${CppAD_LIBRARY_RELEASE}" DESTINATION ${CMAKE_INSTALL_LIBDIR})
      get_filename_component(_aetherion_cppad_real "${CppAD_LIBRARY_RELEASE}" REALPATH)
      if(NOT
         _aetherion_cppad_real
         STREQUAL
         CppAD_LIBRARY_RELEASE)
        install(FILES "${_aetherion_cppad_real}" DESTINATION ${CMAKE_INSTALL_LIBDIR})
      endif()
    endif()

    if(CppAD_LIBRARY_DEBUG)
      install(FILES "${CppAD_LIBRARY_DEBUG}" DESTINATION ${CMAKE_INSTALL_LIBDIR}/debug)
    endif()
    # AetherionConfig.cmake calls find_package(CppAD MODULE) — ship the module it needs.
    install(FILES cmake/FindCppAD.cmake DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/Aetherion)
  endif()

  # ── CMake integration ───────────────────────────────────────────────────────── fmu4cpp source template —
  # generate_fmu.cmake needs this to configure FMU stubs
  install(FILES vendor/fmu4cpp/export/src/fmu4cpp/model_identifier.cpp.in
          DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/Aetherion/fmu4cpp/export/src/fmu4cpp)

  install(FILES cmake/generate_fmu.cmake DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/Aetherion)

  write_basic_package_version_file("${CMAKE_CURRENT_BINARY_DIR}/AetherionConfigVersion.cmake" VERSION ${PROJECT_VERSION}
                                   COMPATIBILITY SameMajorVersion)

  configure_package_config_file(cmake/AetherionConfig.cmake.in "${CMAKE_CURRENT_BINARY_DIR}/AetherionConfig.cmake"
                                INSTALL_DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/Aetherion)

  install(FILES "${CMAKE_CURRENT_BINARY_DIR}/AetherionConfig.cmake"
                "${CMAKE_CURRENT_BINARY_DIR}/AetherionConfigVersion.cmake"
          DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/Aetherion)

  # ── Bundled MATLAB/Simulink assets ────────────────────────────────────────── Ships the co-simulation build script
  # (matlab/build_f16_simulink.m) and any other matlab/ content so users can regenerate F16_Autopilot.slx locally with
  # MATLAB + Simulink + FMI Kit; the .slx itself is a CI artifact and is not checked into the repo.
  install(DIRECTORY matlab/ DESTINATION ${CMAKE_INSTALL_DATADIR}/Aetherion/matlab COMPONENT Runtime)

  # ── Versioned interfaces ──────────────────────────────────────────────────── The contracts consumers pin by version
  # and SHA-256 (interfaces/README.md). Installed so that a consumer can check the installation it builds against.
  install(DIRECTORY interfaces/ DESTINATION ${CMAKE_INSTALL_DATADIR}/Aetherion/interfaces COMPONENT Runtime)

  # ── Bundled documentation ──────────────────────────────────────────────────── AETHERION_DOCS_HTML_DIR points at a
  # pre-built Sphinx HTML tree (the doc/ target is not built here -- it requires Doxygen/Sphinx and early-returns from
  # this CMakeLists.txt). Same layout as doc/CMakeLists.txt's own install rule, so docs always land at
  # <prefix>/<docdir>/sphinx/index.html.
  if(AETHERION_DOCS_HTML_DIR)
    if(NOT EXISTS "${AETHERION_DOCS_HTML_DIR}/index.html")
      message(FATAL_ERROR "AETHERION_DOCS_HTML_DIR='${AETHERION_DOCS_HTML_DIR}' has no index.html")
    endif()
    install(DIRECTORY "${AETHERION_DOCS_HTML_DIR}/" DESTINATION ${CMAKE_INSTALL_DOCDIR}/sphinx)
  endif()

  # ── Packaging (CPack / WiX MSI on Windows) ──────────────────────────────────
  include(cmake/Packaging.cmake)
endif()
