.. ------------------------------------------------------------------------------
.. Project: Aetherion
.. Copyright (c) 2025-2026, Onur Tuncer, PhD, Istanbul Technical University
..
.. SPDX-License-Identifier: MIT
.. License-Filename: LICENSE
.. ------------------------------------------------------------------------------
.. _howto_run_tests:

How to run the tests
====================

.. code-block:: bash

   git submodule update --init --recursive      # the tests need vendor/ecos
   cmake -B build -DCMAKE_BUILD_TYPE=Release
   cmake --build build --parallel
   ctest --test-dir build --output-on-failure -j "$(nproc)"

Tests are built by default when Aetherion is the top-level project. A source
archive without submodules builds everything except the tests; with tests on,
configure stops and tells you to initialise the submodule.

Only the estimator tests
------------------------

The estimation tests need neither the submodule nor the Dynamics side. Build
without Dynamics (:doc:`build_without_dynamics`) and run:

.. code-block:: bash

   cmake --build build/estimator-only --target test_estimation
   ctest --test-dir build/estimator-only --output-on-failure

Sanitizers
----------

``CMakePresets.json`` has presets for address, memory, thread and undefined-behaviour
sanitizers on Linux:

.. code-block:: bash

   cmake --preset gcc-asan
   cmake --build build/gcc-asan --parallel
   ctest --test-dir build/gcc-asan --output-on-failure

The other presets are ``gcc-msan``, ``gcc-tsan`` and ``gcc-ubsan``, and the
build directory is ``build/<preset>``.

Running one test
----------------

.. code-block:: bash

   ctest --test-dir build -N                    # list the tests
   ctest --test-dir build -R Estimation -V      # run those matching a name, verbosely
