.. ------------------------------------------------------------------------------
.. Project: Aetherion
.. Copyright (c) 2025-2026, Onur Tuncer, PhD, Istanbul Technical University
..
.. SPDX-License-Identifier: MIT
.. License-Filename: LICENSE
.. ------------------------------------------------------------------------------
.. _howto_use_installed_package:

How to use an installed Aetherion from your own CMake project
=============================================================

Aetherion installs one export file per component, so a project that asks for
one component gets that component and what it needs, and nothing else.

Install it
----------

.. code-block:: bash

   cmake -B build -DCMAKE_BUILD_TYPE=Release -DAETHERION_INSTALL=ON \
         -DCMAKE_INSTALL_PREFIX=$HOME/aetherion-install
   cmake --build build --parallel
   cmake --install build

CMake finds CppAD through vcpkg, as described in :doc:`../tutorials/first_simulation`.
Add ``-DAETHERION_BUILD_TESTS=OFF`` if you do not want the test suite built.

Ask for the components you need
-------------------------------

.. code-block:: cmake

   cmake_minimum_required(VERSION 3.25)
   project(my_estimator LANGUAGES CXX)
   set(CMAKE_CXX_STANDARD 23)
   set(CMAKE_CXX_STANDARD_REQUIRED ON)

   find_package(Aetherion REQUIRED COMPONENTS Estimation)

   add_executable(my_estimator main.cpp)
   target_link_libraries(my_estimator PRIVATE Aetherion::Estimation)

Configure your project with the install prefix on the search path:

.. code-block:: bash

   cmake -S . -B build -DCMAKE_PREFIX_PATH=$HOME/aetherion-install

The components, and what each one brings with it:

.. list-table::
   :header-rows: 1
   :widths: 20 30 50

   * - Component
     - Also loaded
     - Kind
   * - ``Math``
     - nothing
     - compiled
   * - ``Environment``
     - ``Math``
     - compiled
   * - ``DAVEML``
     - ``Math``
     - compiled; absent from an installation built without it
       (:doc:`build_without_dynamics`)
   * - ``Estimation``
     - ``Math``, ``Environment``
     - header-only
   * - ``Replay``
     - ``Estimation``, ``Math``, ``Environment``
     - header-only
   * - ``Dynamics``
     - ``Math``, ``Environment``, ``DAVEML``
     - compiled; absent from an installation built without Dynamics
       (:doc:`build_without_dynamics`)
   * - ``FMU``
     - nothing
     - the FMU helper targets
   * - ``AD``
     - nothing
     - no target; found if the installation was built with CppAD
       (:doc:`build_without_ad`)

Every target is named ``Aetherion::<Component>``. Each component defines its
own ``Aetherion_<Component>_FOUND`` variable.

Two behaviours to know
----------------------

* With no ``COMPONENTS``, ``find_package(Aetherion)`` loads the aggregate
  target ``Aetherion::Aetherion`` and every component the installation has. Ask
  for components when you can: it is the way to keep the dependencies of your
  project small.
* A component that is not available, because the name is unknown or because
  the installation does not contain it, is reported as not found. That fails
  the request when the component is listed under ``COMPONENTS`` together with
  ``REQUIRED``, and is skipped when it is listed under ``OPTIONAL_COMPONENTS``.
  For an unknown name the message lists the known components.

Worked examples are ``tests/InstallConsumer/EstimationOnly`` and ``DAVEMLOnly`` in the
repository, which continuous integration builds against relocated installations.
