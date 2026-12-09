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
    $<BUILD_INTERFACE:${PROJECT_SOURCE_DIR}/vendor/eigen>
    $<INSTALL_INTERFACE:include>)
  target_link_libraries(
    ${target}
    ${scope}
    Eigen3::Eigen
    CppAD::cppad)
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
      message(FATAL_ERROR "ADR-0001: ${target} must not depend on ${forbidden} (link closure: ${closure})")
    endif()
  endforeach()
endfunction()
