# ------------------------------------------------------------------------------
# Project: Aetherion Copyright (c) 2025-2026, Onur Tuncer, PhD, Istanbul Technical University
#
# SPDX-License-Identifier: MIT License-Filename: LICENSE
# ------------------------------------------------------------------------------
# Helpers for the ADR-0001 component targets.
#
# aetherion_add_component(<Name> COMPILED|INTERFACE) Creates AetherionName with the alias Aetherion::Name and the common
# include directories and C++ standard.
#
# aetherion_assert_no_link_path(<target> <forbidden>...) Fails configuration if any forbidden target is reachable
# through the transitive link interface of <target>.
# ------------------------------------------------------------------------------

# Creates the component target Aetherion<name> (COMPILED or INTERFACE) with the alias Aetherion::<name>.
function(aetherion_add_component name kind)
  set(target "Aetherion${name}")
  if(kind STREQUAL "INTERFACE")
    add_library(${target} INTERFACE)
    set(scope INTERFACE)
  elseif(kind STREQUAL "COMPILED")
    if(AETHERION_BUILD_SHARED)
      add_library(${target} SHARED)
    else()
      add_library(${target} STATIC)
    endif()
    set(scope PUBLIC)
  else()
    message(FATAL_ERROR "aetherion_add_component: kind must be COMPILED or INTERFACE, got '${kind}'")
  endif()

  add_library(Aetherion::${name} ALIAS ${target})
  set_target_properties(${target} PROPERTIES EXPORT_NAME ${name})

  target_compile_features(${target} ${scope} cxx_std_23)
  target_include_directories(
    ${target}
    ${scope}
    $<BUILD_INTERFACE:${PROJECT_SOURCE_DIR}>
    $<BUILD_INTERFACE:${PROJECT_BINARY_DIR}/generated>
    $<BUILD_INTERFACE:${PROJECT_SOURCE_DIR}/vendor/eigen>
    $<INSTALL_INTERFACE:include>)
  target_link_libraries(${target} ${scope} Eigen3::Eigen)
  if(AETHERION_WITH_AD)
    target_link_libraries(${target} ${scope} CppAD::cppad)
  endif()
endfunction()

# Collects the targets reachable through LINK_LIBRARIES / INTERFACE_LINK_LIBRARIES (aliases resolved).
function(_aetherion_link_closure target out_var)
  set(todo "${target}")
  set(seen "")
  while(todo)
    list(POP_FRONT todo current)
    if(TARGET ${current})
      get_target_property(aliased ${current} ALIASED_TARGET)
      if(aliased)
        set(current ${aliased})
      endif()
    endif()
    if(current IN_LIST seen OR NOT TARGET ${current})
      continue()
    endif()
    list(APPEND seen ${current})
    get_target_property(type ${current} TYPE)
    set(deps "")
    foreach(prop INTERFACE_LINK_LIBRARIES LINK_LIBRARIES)
      if(NOT
         type
         STREQUAL
         "INTERFACE_LIBRARY"
         OR prop STREQUAL "INTERFACE_LINK_LIBRARIES")
        get_target_property(value ${current} ${prop})
        if(value)
          list(APPEND deps ${value})
        endif()
      endif()
    endforeach()
    foreach(dep IN LISTS deps)
      # Strip $<LINK_ONLY:...> and skip other generator expressions.
      string(
        REGEX
        REPLACE "^\\$<LINK_ONLY:(.*)>$"
                "\\1"
                dep
                "${dep}")
      if(NOT
         dep
         MATCHES
         "^\\$<")
        list(APPEND todo ${dep})
      endif()
    endforeach()
  endwhile()
  set(${out_var} "${seen}" PARENT_SCOPE)
endfunction()

# Fails configuration if CppAD is linked by a component of a build without automatic differentiation (ADR-0007). The
# closure holds names, so a missing CppAD target is caught as well.
function(aetherion_assert_ad_free target)
  if(NOT TARGET ${target})
    return()
  endif()
  _aetherion_link_closure(${target} closure)
  foreach(linked IN LISTS closure)
    get_target_property(libraries ${linked} INTERFACE_LINK_LIBRARIES)
    if(linked STREQUAL "CppAD::cppad" OR "${libraries}" MATCHES "CppAD::cppad")
      message(FATAL_ERROR "ADR-0007: ${target} must not depend on CppAD::cppad with AETHERION_WITH_AD=OFF "
                          "(through ${linked})")
    endif()
  endforeach()
endfunction()

# Fails configuration if any existing <forbidden> target is in the transitive link closure of <target>.
function(aetherion_assert_no_link_path target)
  _aetherion_link_closure(${target} closure)
  foreach(forbidden IN LISTS ARGN)
    if(NOT TARGET ${forbidden})
      continue() # optional targets (e.g. FMU infrastructure) may not exist in this configuration
    endif()
    get_target_property(real ${forbidden} ALIASED_TARGET)
    if(NOT real)
      set(real ${forbidden})
    endif()
    if(real IN_LIST closure)
      message(FATAL_ERROR "ADR-0001/0008: ${target} must not depend on ${forbidden} (link closure: ${closure})")
    endif()
  endforeach()
endfunction()

# The link-direction rules of ADR-0001 in one place. Called from src/CMakeLists.txt once the component targets exist and
# again from the root CMakeLists.txt once the FMU infrastructure and the host tools exist;
# tools/architecture/link_fixtures calls it on deliberately wrong graphs. Targets that do not exist in the configuration
# are ignored.
#
# * Math reaches nothing; Environment and DAVEML (ADR-0015) reach only Math; Estimation and Replay reach neither
#   Dynamics, DAVEML nor the aggregate.
# * No core component and no host tool reaches the FMI infrastructure, whether it is the Aetherion::FMU component or the
#   fmu4cpp libraries underneath it.
# * The FMI infrastructure knows no plant and no estimator: it reaches neither Dynamics, Estimation, Replay nor the
#   aggregate.
function(aetherion_check_component_graph)
  set(_fmi
      Aetherion::FMU
      fmu4cpp_base
      fmu4cpp_fmi2
      fmu4cpp_fmi3
      aetherion_fmu4cpp_base
      aetherion_fmu4cpp_fmi2
      aetherion_fmu4cpp_fmi3)

  aetherion_assert_no_link_path(
    Aetherion::Estimation
    Aetherion::Dynamics
    Aetherion::DAVEML
    Aetherion::Aetherion)
  aetherion_assert_no_link_path(
    Aetherion::Replay
    Aetherion::Dynamics
    Aetherion::DAVEML
    Aetherion::Aetherion)
  aetherion_assert_no_link_path(
    Aetherion::Environment
    Aetherion::Dynamics
    Aetherion::DAVEML
    Aetherion::Estimation
    Aetherion::Replay
    Aetherion::Aetherion)
  aetherion_assert_no_link_path(
    Aetherion::Math
    Aetherion::Environment
    Aetherion::Dynamics
    Aetherion::DAVEML
    Aetherion::Estimation
    Aetherion::Replay
    Aetherion::Aetherion)
  if(TARGET Aetherion::DAVEML)
    aetherion_assert_no_link_path(
      Aetherion::DAVEML
      Aetherion::Environment
      Aetherion::Dynamics
      Aetherion::Estimation
      Aetherion::Replay
      Aetherion::Aetherion)
  endif()

  foreach(
    _core
    Math
    Environment
    DAVEML
    Estimation
    Replay
    Dynamics)
    if(TARGET Aetherion::${_core})
      aetherion_assert_no_link_path(Aetherion::${_core} ${_fmi})
    endif()
  endforeach()

  # Host tools: the estimator generators link Estimation and CppADCodeGen, nothing from the dynamics or FMI side.
  foreach(_tool generate_estimation_cg generate_ekf_c)
    if(TARGET ${_tool})
      aetherion_assert_no_link_path(
        ${_tool}
        Aetherion::Dynamics
        Aetherion::DAVEML
        Aetherion::Aetherion
        ${_fmi})
    endif()
  endforeach()

  # The PX4 bridge (ADR-0008) reaches the plants as FMUs only, and nothing of the library reaches the bridge or the FMU
  # loader it uses.
  foreach(_bridge aetherion_px4_bridge_core aetherion_px4_bridge)
    if(TARGET ${_bridge})
      aetherion_assert_no_link_path(
        ${_bridge}
        Aetherion::Dynamics
        Aetherion::DAVEML
        Aetherion::Estimation
        Aetherion::Replay
        Aetherion::Aetherion)
    endif()
  endforeach()
  foreach(
    _component
    Math
    Environment
    DAVEML
    Estimation
    Replay
    Dynamics
    FMU
    Aetherion)
    if(TARGET Aetherion::${_component})
      aetherion_assert_no_link_path(Aetherion::${_component} aetherion_px4_bridge_core libecos)
    endif()
  endforeach()

  aetherion_assert_no_link_path(
    Aetherion::FMU
    Aetherion::Dynamics
    Aetherion::DAVEML
    Aetherion::Estimation
    Aetherion::Replay
    Aetherion::Aetherion)

  if(NOT AETHERION_WITH_AD)
    foreach(
      _target
      Aetherion
      AetherionMath
      AetherionEnvironment
      AetherionDAVEML
      AetherionEstimation
      AetherionReplay
      AetherionDynamics
      AetherionFMU
      AetherionSimulation)
      aetherion_assert_ad_free(${_target})
    endforeach()
  endif()
endfunction()
