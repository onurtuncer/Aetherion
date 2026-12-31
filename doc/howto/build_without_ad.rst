.. ------------------------------------------------------------------------------
.. Project: Aetherion
.. Copyright (c) 2026, Onur Tuncer, PhD, Istanbul Technical University
..
.. SPDX-License-Identifier: MIT
.. License-Filename: LICENSE
.. ------------------------------------------------------------------------------
.. _howto_build_without_ad:

How to build without CppAD
==========================

CppAD supplies the derivatives for the implicit integrators and the trim
solver. A project that needs neither, for example firmware that uses the
double-precision models and the generated estimator code, can leave it out:

.. code-block:: bash

   cmake -B build/ad-free -DCMAKE_BUILD_TYPE=Release \
         -DAETHERION_WITH_AD=OFF -DAETHERION_WITH_CPPADCG=OFF \
         -DAETHERION_INSTALL=ON -DCMAKE_INSTALL_PREFIX=$HOME/aetherion-ad-free
   cmake --build build/ad-free --parallel
   ctest --test-dir build/ad-free --output-on-failure
   cmake --install build/ad-free

CppAD is then not searched for, linked, installed or asked of a consumer. With
vcpkg it is not downloaded either: it belongs to the manifest feature ``ad``.
Combine the option with ``AETHERION_BUILD_DYNAMICS=OFF``
(:doc:`build_without_dynamics`) for the smallest tree.

What stays and what goes
------------------------

.. list-table::
   :header-rows: 1
   :widths: 50 50

   * - Available
     - Not available
   * - Math, Environment, Estimation, Replay
     - ``RadauIIA_RKMK_ProductSE3``, ``RadauIIA_RKMK_SE3`` and their Newton solver
   * - Force, moment and mass policies; DAVE-ML models
     - ``TrimSolver``
   * - ``ExplicitRK4_RKMK_ProductSE3`` and ``ExplicitDop853_RKMK_ProductSE3``, and
       ``SixDoFStepper`` with them
     - ``SixDoFStepper`` with its default integrator
   * - The names and units of a model's inputs (``tapeCoordinates()``)
     - ``linearize()``, the derivative of a step
   * - F16Autopilot FMU, ``EkfReplay`` example
     - F16Plant and TwoStageRocket FMUs, the PX4 bridge, the benchmarks, the other examples
   * - Generated estimator C code
     - The code generators themselves

Nothing switches to another method by itself. To step a vehicle, name the
explicit integrator:

.. code-block:: cpp

   using VF = Aetherion::RigidBody::VectorField<MyGravity, MyAero>;
   using RK4 = Aetherion::ODE::RKMK::Integrators::ExplicitRK4_RKMK_ProductSE3<
       Aetherion::RigidBody::KinematicsXiField, VF, 7>;
   using Stepper = Aetherion::RigidBody::SixDoFStepper<VF, 7, RK4>;

It needs a step short enough for the fastest mode of the vehicle. For the choice
between the two, see :doc:`choose_integrator`.

If the compiler mentions ``AETHERION_WITH_AD=OFF``
--------------------------------------------------

The code uses something from the right-hand column. Use the explicit
integrator, or rebuild Aetherion with ``AETHERION_WITH_AD=ON``. To find this out
when your project is configured rather than compiled, ask for ``AD``:

.. code-block:: cmake

   find_package(Aetherion REQUIRED COMPONENTS Dynamics AD)

If you write your own model
---------------------------

Test ``AETHERION_HAS_AD`` from ``<Aetherion/Config.h>``, never the presence of the
CppAD headers: the macro says how the library you link was built. Take
elementary functions from ``<Aetherion/Math/Scalar.h>`` (``sin_s``, ``sqrt_s``,
``atan2_s``, ``condexp_lt`` ...). They work for ``double`` with and without
CppAD.
