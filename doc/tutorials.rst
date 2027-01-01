.. ------------------------------------------------------------------------------
.. Project: Aetherion
.. Copyright (c) 2025-2026, Onur Tuncer, PhD, Istanbul Technical University
..
.. SPDX-License-Identifier: MIT
.. License-Filename: LICENSE
.. ------------------------------------------------------------------------------

.. _tutorials:

Tutorials
=========

A tutorial takes a newcomer from nothing to a working result along one path,
with no choices to make on the way.

.. toctree::
   :maxdepth: 1

   tutorials/first_simulation
   tutorials/drag_and_wind
   tutorials/f16_trim
   tutorials/first_orbit

A further tutorial, replaying a recorded flight through the invariant EKF, is
planned. It needs sensor logs from a Hemerion co-simulation run, which this
repository does not ship, so it is not written yet. Until it exists, the
closest material is:

* the *Tutorial* section of :doc:`codegen`, which builds with CppADCodeGen,
  generates the filter's C code and calls it;
* the replay harness and the ``EkfReplay`` executable, described in
  :doc:`sensor_fusion`.

How the documentation is organised
----------------------------------

The pages follow the Diátaxis framework, which separates four kinds of
documentation by what the reader is trying to do:

.. list-table::
   :header-rows: 1
   :widths: 18 40 42

   * - Kind
     - The reader wants to
     - Where it is here
   * - Tutorials
     - learn by doing
     - :doc:`tutorials/first_simulation`, :doc:`tutorials/drag_and_wind`,
       :doc:`tutorials/f16_trim`, :doc:`tutorials/first_orbit`
   * - How-to guides
     - get a specific task done
     - :doc:`examples/index` (run a validation case), :doc:`codegen`,
       :doc:`howto/use_installed_package`, :doc:`howto/build_without_dynamics`,
       :doc:`howto/regenerate_figures`, :doc:`howto/run_tests`,
       :doc:`howto/run_fmu`, :doc:`howto/daveml`,
       :doc:`howto/fly_f16_with_px4_bridge`, :doc:`howto/add_px4_airframe`,
       :doc:`howto/fly_f16_with_px4_probe`, :doc:`howto/build_without_ad`,
       :doc:`howto/linearize_step`, :doc:`howto/measure_performance`,
       :doc:`howto/choose_integrator`, :doc:`howto/use_gravity_field`,
       :doc:`howto/set_earth_orientation`, :doc:`howto/add_sun_and_moon`,
       :doc:`howto/add_drag_in_orbit`
   * - Reference
     - look a fact up
     - :doc:`api`, :doc:`fmus`, :doc:`px4_bridge`, :doc:`px4_measurement_contract`,
       :doc:`benchmarks`, :doc:`gravity_models`, notation and frames, models and policies
   * - Explanation
     - understand why
     - the mathematics (spatial algebra, Lie groups, RKMK, sensor fusion),
       :doc:`space_environment`, :doc:`px4_sitl` and the architecture decision records

A new page should say which of the four it is, and keep to it.
