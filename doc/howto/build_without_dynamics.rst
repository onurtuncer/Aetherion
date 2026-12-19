.. ------------------------------------------------------------------------------
.. Project: Aetherion
.. Copyright (c) 2025-2026, Onur Tuncer, PhD, Istanbul Technical University
..
.. SPDX-License-Identifier: MIT
.. License-Filename: LICENSE
.. ------------------------------------------------------------------------------
.. _howto_build_without_dynamics:

How to build without Dynamics
=============================

The estimator, the replay harness and the models they need do not depend on the
dynamics core or on the simulation layer. To build and install only those,
configure with ``AETHERION_BUILD_DYNAMICS=OFF``:

.. code-block:: bash

   cmake -B build/estimator-only -DCMAKE_BUILD_TYPE=Release \
         -DAETHERION_BUILD_DYNAMICS=OFF -DAETHERION_WITH_CPPADCG=OFF \
         -DAETHERION_INSTALL=ON -DCMAKE_INSTALL_PREFIX=$HOME/aetherion-estimator
   cmake --build build/estimator-only --parallel
   ctest --test-dir build/estimator-only --output-on-failure
   cmake --install build/estimator-only

What the option removes
-----------------------

The option removes the Dynamics side from the build, not only from the install:
there is no ``AetherionDynamics`` library, no simulation or serialization
layer, no ``ecos`` submodule requirement, no plant FMU and no ``EkfReplay``
executable. What remains is ``Math``, ``Environment``, ``Estimation``,
``Replay`` and the FMU helper targets. The test target ``test_estimation``
remains and runs without the submodule.

``AETHERION_WITH_CPPADCG=OFF`` also leaves out code generation, which is not
part of this configuration.

Using the result
----------------

Consumers ask for the components in the usual way
(:doc:`use_installed_package`). A project that asks for ``Dynamics`` under
``COMPONENTS`` with ``REQUIRED`` fails to configure against this installation,
because the component is reported as not found; the same request through
``OPTIONAL_COMPONENTS`` is skipped.

The continuous-integration job ``estimator_only`` builds, tests, installs,
relocates the installation and builds a consumer against it, and
``tests/InstallConsumer/check_component_isolation.py <prefix> --no-dynamics``
checks which targets each request defines.
