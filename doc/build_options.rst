.. SPDX-License-Identifier: MIT

Build options: reference
========================

Every CMake option and preset. Set an option with ``-DNAME=VALUE`` when you configure. "Top level"
means ``ON`` when Aetherion is configured by itself and ``OFF`` inside another project.

What is built
-------------

.. list-table::
   :header-rows: 1
   :widths: 38 14 48

   * - Option
     - Default
     - Effect
   * - ``AETHERION_BUILD_TESTS``
     - top level
     - Unit and integration tests, for CTest
   * - ``AETHERION_BUILD_DYNAMICS``
     - ``ON``
     - Equations of motion and all that needs them. ``OFF`` leaves Math, Environment, Estimation and Replay, and turns off the simulation layer, FMUs and examples.
   * - ``AETHERION_BUILD_DAVEML``
     - as Dynamics
     - The DAVE-ML engine. Dynamics needs it; without Dynamics it can be built alone.
   * - ``AETHERION_BUILD_SIMULATION``
     - top level
     - Application layer of the example programs
   * - ``AETHERION_BUILD_EXAMPLES``
     - top level
     - Programs under ``src/Examples``
   * - ``AETHERION_BUILD_FMUS``
     - top level
     - The FMUs of :doc:`fmus`
   * - ``AETHERION_BUILD_PX4_BRIDGE``
     - ``OFF``
     - ``aetherion_px4_bridge``. Needs the FMUs, Dynamics, automatic differentiation and the ``ecos`` submodule.
   * - ``AETHERION_BUILD_BENCHMARKS``
     - ``OFF``
     - Timing programs; downloads Google Benchmark. Needs Dynamics and automatic differentiation.
   * - ``BUILD_DOCS``
     - ``OFF``
     - This documentation, and nothing else

Automatic differentiation
-------------------------

.. list-table::
   :header-rows: 1
   :widths: 38 14 48

   * - Option
     - Default
     - Effect
   * - ``AETHERION_WITH_AD``
     - ``ON``
     - Use CppAD. ``OFF`` removes the implicit integrators, the trim solver and what is built on them (:doc:`howto/build_without_ad`).
   * - ``AETHERION_WITH_CPPADCG``
     - ``OFF``
     - The C code generator of the filter (:doc:`howto/generate_filter_code`). Needs ``AETHERION_WITH_AD``.

Library and installation
------------------------

.. list-table::
   :header-rows: 1
   :widths: 38 14 48

   * - Option
     - Default
     - Effect
   * - ``AETHERION_BUILD_SHARED``
     - ``OFF``
     - Shared instead of static libraries
   * - ``AETHERION_INSTALL``
     - ``OFF``
     - Rules for ``cmake --install``
   * - ``AETHERION_DOCS_HTML_DIR``
     - empty
     - Directory with built HTML documentation to install too

Dependencies
------------

.. list-table::
   :header-rows: 1
   :widths: 38 14 48

   * - Option
     - Default
     - Effect
   * - ``AETHERION_USE_VCPKG``
     - ``ON``
     - Get CppAD and others through vcpkg. ``OFF`` takes what CMake finds.
   * - ``AETHERION_VCPKG_ROOT``
     - empty
     - vcpkg clone to use, before ``VCPKG_ROOT``

Development and CI
------------------

.. list-table::
   :header-rows: 1
   :widths: 38 14 48

   * - Option
     - Default
     - Effect
   * - ``AETHERION_WARNINGS_AS_ERRORS``
     - ``OFF``
     - Compiler warnings are errors
   * - ``ENABLE_STATIC_ANALYSIS``
     - ``OFF``
     - Run ``cppcheck`` in the build
   * - ``AETHERION_ENABLE_COVERAGE``
     - ``OFF``
     - Coverage counters, GCC and Clang. Turns the tests on.
   * - ``AETHERION_ENABLE_MUTATION_TESTING``
     - ``OFF``
     - Mutation tests with Clang 19 and Mull
   * - ``AETHERION_PAPER_TESTS``
     - ``OFF``
     - Register the slow studies of the papers with CTest, label ``paper``
   * - ``AETHERION_ENABLE_TRACY``
     - ``OFF``
     - Trace zones for the Tracy profiler. Excludes ``AETHERION_INSTALL``.

fmu4cpp
-------

.. list-table::
   :header-rows: 1
   :widths: 38 14 48

   * - Option
     - Default
     - Effect
   * - ``FMU4CPP_MSVC_STATIC_CRT``
     - ``ON``
     - Static runtime of MSVC in the FMUs
   * - ``FMU4CPP_BUILD_TESTS``
     - ``OFF``
     - Always set to ``OFF``
   * - ``FMU4CPP_TESTS``
     - ``OFF``
     - Always set to ``OFF``

Presets
-------

``cmake --preset=NAME``, then ``cmake --build --preset=NAME``. All of them build the tests, and all
but the last need vcpkg with the code generator.

.. list-table::
   :header-rows: 1
   :widths: 30 20 50

   * - Preset
     - Platform
     - Use
   * - ``debug``
     - Windows
     - Debug
   * - ``release``
     - Windows
     - Release
   * - ``debug-with-relinfo``
     - Windows
     - Release with debug information
   * - ``gcc-release``
     - Linux
     - Release, with ``-ffloat-store``
   * - ``gcc-debug``
     - Linux
     - Debug with coverage and the undefined behaviour sanitizer
   * - ``clang-debug``
     - Linux
     - Debug with Clang
   * - ``gcc-asan``
     - Linux
     - Address sanitizer
   * - ``gcc-msan``
     - Linux
     - Memory sanitizer
   * - ``gcc-tsan``
     - Linux
     - Thread sanitizer
   * - ``gcc-ubsan``
     - Linux
     - Undefined behaviour sanitizer
   * - ``windows-docs-unixmake``
     - Windows
     - This documentation, no tests
