# ------------------------------------------------------------------------------
# Project: Aetherion Copyright (c) 2025-2026, Onur Tuncer, PhD, Istanbul Technical University
#
# SPDX-License-Identifier: MIT License-Filename: LICENSE
# ------------------------------------------------------------------------------
# FindAetherion.cmake
#
# Usage: find_package(Aetherion REQUIRED) Exposes: Aetherion::Aetherion (imported target), Aetherion_FOUND,
# Aetherion_INCLUDE_DIR, Aetherion_LIBRARY
#
# Aetherion installs (via AETHERION_INSTALL=ON) its own AetherionConfig.cmake, which is the authoritative description of
# the package -- it wires up Eigen3::Eigen, CppAD::cppad and the generateFMU() helper alongside Aetherion::Aetherion.
# This module first defers to that Config package when it is discoverable on CMAKE_PREFIX_PATH/PATH. It only falls back
# to locating raw headers/libraries (e.g. a manually copied install, with no dependency wiring) when no Config package
# can be found, so that `find_package(Aetherion)` still works in that degraded case on both Windows and Linux.
# ------------------------------------------------------------------------------

include(FindPackageHandleStandardArgs)

# ── Prefer the real Config package, if one can be located ──────────────────────
find_package(
  Aetherion
  ${Aetherion_FIND_VERSION}
  QUIET
  CONFIG
  COMPONENTS ${Aetherion_FIND_COMPONENTS})

if(Aetherion_FOUND)
  find_package_handle_standard_args(Aetherion CONFIG_MODE)
  return()
endif()

# ── Fallback: locate a bare install with no exported Config package ────────────
if(WIN32)
  set(_aetherion_hints
      "$ENV{AETHERION_ROOT}"
      "$ENV{ProgramFiles}/Aetherion"
      "$ENV{ProgramFiles(x86)}/Aetherion"
      "C:/Program Files/Aetherion")
else()
  set(_aetherion_hints
      "$ENV{AETHERION_ROOT}"
      "/usr/local"
      "/usr"
      "/opt/aetherion")
endif()

find_path(
  Aetherion_INCLUDE_DIR
  NAMES Aetherion/Aetherion.h
  HINTS ${_aetherion_hints}
  PATH_SUFFIXES include)

# The aggregate Aetherion::Aetherion is an interface over the compiled components (ADR-0001), so a bare install holds
# one library per component. Aetherion_LIBRARY is the Dynamics library; the others are located next to it.
foreach(
  _aetherion_component
  Dynamics
  DAVEML
  Environment
  Math)
  find_library(
    Aetherion_${_aetherion_component}_LIBRARY
    NAMES Aetherion${_aetherion_component}
    HINTS ${_aetherion_hints}
    PATH_SUFFIXES lib lib64)
  mark_as_advanced(Aetherion_${_aetherion_component}_LIBRARY)
endforeach()
# Dynamics is optional (AETHERION_BUILD_DYNAMICS=OFF installs without it); Aetherion_LIBRARY is the most dependent
# library.
if(Aetherion_Dynamics_LIBRARY)
  set(Aetherion_LIBRARY "${Aetherion_Dynamics_LIBRARY}")
else()
  set(Aetherion_LIBRARY "${Aetherion_Environment_LIBRARY}")
endif()

unset(_aetherion_hints)

find_package_handle_standard_args(
  Aetherion
  REQUIRED_VARS
    Aetherion_LIBRARY
    Aetherion_Environment_LIBRARY
    Aetherion_Math_LIBRARY
    Aetherion_INCLUDE_DIR)

if(Aetherion_FOUND AND NOT TARGET Aetherion::Aetherion)
  foreach(
    _aetherion_component
    Math
    Environment
    DAVEML
    Dynamics)
    if(NOT Aetherion_${_aetherion_component}_LIBRARY)
      continue()
    endif()
    add_library(Aetherion::${_aetherion_component} UNKNOWN IMPORTED)
    set_target_properties(
      Aetherion::${_aetherion_component} PROPERTIES IMPORTED_LOCATION "${Aetherion_${_aetherion_component}_LIBRARY}"
                                                    INTERFACE_INCLUDE_DIRECTORIES "${Aetherion_INCLUDE_DIR}")
  endforeach()
  set_property(TARGET Aetherion::Environment PROPERTY INTERFACE_LINK_LIBRARIES Aetherion::Math)
  if(TARGET Aetherion::DAVEML)
    set_property(TARGET Aetherion::DAVEML PROPERTY INTERFACE_LINK_LIBRARIES Aetherion::Math)
  endif()
  if(TARGET Aetherion::Dynamics)
    set_property(
      TARGET Aetherion::Dynamics
      PROPERTY INTERFACE_LINK_LIBRARIES
               Aetherion::DAVEML
               Aetherion::Environment
               Aetherion::Math)
  endif()

  add_library(Aetherion::Estimation INTERFACE IMPORTED)
  set_property(TARGET Aetherion::Estimation PROPERTY INTERFACE_LINK_LIBRARIES Aetherion::Environment Aetherion::Math)

  add_library(Aetherion::Replay INTERFACE IMPORTED)
  set_property(TARGET Aetherion::Replay PROPERTY INTERFACE_LINK_LIBRARIES Aetherion::Estimation)

  add_library(Aetherion::Aetherion INTERFACE IMPORTED)
  set_property(TARGET Aetherion::Aetherion PROPERTY INTERFACE_LINK_LIBRARIES Aetherion::Estimation Aetherion::Replay)
  foreach(_aetherion_component DAVEML Dynamics)
    if(TARGET Aetherion::${_aetherion_component})
      set_property(TARGET Aetherion::Aetherion APPEND PROPERTY INTERFACE_LINK_LIBRARIES
                                                               Aetherion::${_aetherion_component})
    endif()
  endforeach()

  message(STATUS "[FindAetherion] Located a bare Aetherion install with no exported "
                 "AetherionConfig.cmake -- Eigen3, CppAD and the generateFMU() helper are NOT wired up. "
                 "Re-install Aetherion with -DAETHERION_INSTALL=ON for full functionality.")
endif()

mark_as_advanced(Aetherion_INCLUDE_DIR Aetherion_LIBRARY)
