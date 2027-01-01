.. ------------------------------------------------------------------------------
.. Project: Aetherion
.. Copyright (c) 2025, Onur Tuncer, PhD, Istanbul Technical University
..
.. SPDX-License-Identifier: MIT
.. License-Filename: LICENSE
.. ------------------------------------------------------------------------------

.. Documentation master file
   It should at least
   contain the root `toctree` directive.

.. _mainpage:

.. Flight Dynamics with Spatial Vector Algebra documentation master file

Flight Dynamics with Spatial Vector Algebra
===========================================

.. raw:: html

   <p><strong>Author:</strong> Onur Tuncer, PhD<br>
   Istanbul Technical University, Dept. of Aeronautical Engineering<br>
   Maslak, Istanbul, Türkiye<br>
   <a href="mailto:onur.tuncer@itu.edu.tr">onur.tuncer@itu.edu.tr</a><br>
   <strong>Version:</strong> 0.24.1 (December 28th, 2026)</p>

.. toctree::
   :maxdepth: 2
   :caption: Start here

   intro
   software_impl

.. toctree::
   :maxdepth: 2
   :caption: Tutorials

   tutorials

.. toctree::
   :maxdepth: 2
   :caption: How-to guides

   examples/index
   codegen
   howto/use_installed_package
   howto/build_without_dynamics
   howto/measure_performance
   howto/build_without_ad
   howto/regenerate_figures
   howto/run_tests
   howto/run_fmu
   howto/daveml
   howto/fly_f16_with_px4_bridge
   howto/linearize_step
   howto/choose_integrator
   howto/use_gravity_field
   howto/set_earth_orientation
   howto/add_sun_and_moon
   howto/add_drag_in_orbit
   howto/fly_f16_with_px4_probe
   howto/add_px4_airframe

.. toctree::
   :maxdepth: 2
   :caption: Reference

   api
   fmus
   px4_bridge
   px4_measurement_contract
   benchmarks
   frames_notation
   unified_notation
   aero_wind_policies
   gravity_models
   daveml
   appendices

.. toctree::
   :maxdepth: 2
   :caption: Explanation

   sva_basics
   kinematics_forces_dynamics
   launch_initialization
   space_environment
   product_manifolds
   group_exp_log
   rkmk
   sensor_fusion
   fmu_signal_paths
   px4_sitl
   adr/index

:ref:`genindex`
