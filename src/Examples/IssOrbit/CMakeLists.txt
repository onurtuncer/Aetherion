# ------------------------------------------------------------------------------
# Project: Aetherion Copyright (c) 2025-2027, Onur Tuncer, PhD, Istanbul Technical University
#
# SPDX-License-Identifier: MIT License-Filename: LICENSE
# ------------------------------------------------------------------------------
# src/Examples/IssOrbit/CMakeLists.txt
#
# Builds the program of doc/tutorials/first_orbit.rst.
# ------------------------------------------------------------------------------

add_executable(IssOrbit ${CMAKE_CURRENT_SOURCE_DIR}/IssOrbit.cpp)

target_compile_features(IssOrbit PRIVATE cxx_std_23)

target_compile_options(IssOrbit PRIVATE $<$<CXX_COMPILER_ID:MSVC>:/utf-8 /bigobj>)

target_link_libraries(IssOrbit PRIVATE Aetherion::Aetherion)

add_custom_command(
  TARGET IssOrbit
  POST_BUILD
  COMMAND ${CMAKE_COMMAND} -E copy_if_different "${PROJECT_SOURCE_DIR}/data/ephemeris/de405_2007-11-19.txt"
          "$<TARGET_FILE_DIR:IssOrbit>/de405_2007-11-19.txt"
  COMMENT "Copying the Sun and Moon ephemeris to the build directory")

# The last rows that the tutorial quotes.
if(BUILD_TESTING OR AETHERION_BUILD_TESTS)
  foreach(
    model
    central
    field
    all
    drag)
    add_test(NAME iss_orbit_${model} COMMAND IssOrbit ${model} WORKING_DIRECTORY "$<TARGET_FILE_DIR:IssOrbit>")
  endforeach()
  set_tests_properties(iss_orbit_central PROPERTIES PASS_REGULAR_EXPRESSION "-1024266[.0-9]+ +-6151091[.0-9]+ +2599979")
  set_tests_properties(iss_orbit_field PROPERTIES PASS_REGULAR_EXPRESSION "-1255261[.0-9]+ +-6089429[.0-9]+ +2656936")
  set_tests_properties(iss_orbit_all PROPERTIES PASS_REGULAR_EXPRESSION "-1255255[.0-9]+ +-6089440[.0-9]+ +265691[23]")
  set_tests_properties(iss_orbit_drag PROPERTIES PASS_REGULAR_EXPRESSION "-1254552[.0-9]+ +-6089894[.0-9]+ +2656111")
endif()
