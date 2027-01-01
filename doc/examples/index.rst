.. ------------------------------------------------------------------------------
.. Project: Aetherion
.. Copyright (c) 2025-2026, Onur Tuncer, PhD, Istanbul Technical University
..
.. SPDX-License-Identifier: MIT
.. License-Filename: LICENSE
.. ------------------------------------------------------------------------------

.. _examples:

Examples
========

Each check-case example runs one check case from NASA TM-2015-218675 (the NESC
atmospheric and space flight vehicle check cases) and compares the result with
the published reference runs. A case page gives the physics model, the initial
conditions, how to build and run it, the output format, the validation
results and the comparison plots.

Read :doc:`reading_validation_numbers` first: the NASA reference runs do not
agree with each other, so "the error against the reference" depends on which
run is used.

.. toctree::
   :maxdepth: 1
   :caption: Reading the results

   reading_validation_numbers

.. toctree::
   :maxdepth: 1
   :caption: Cases

   dragless_sphere
   tumbling_brick
   tumbling_brick_damped
   sphere_with_drag
   steady_wind
   2d_wind_shear
   eastward_cannonball
   northward_cannonball
   f16_steady_flight
   f16_case_12
   f16_scenario_13p1
   f16_scenario_13p2
   f16_scenario_13p3
   f16_scenario_13p4
   f16_scenario_15
   f16_scenario_16
   two_stage_rocket
   orbital_cases

.. toctree::
   :maxdepth: 1
   :caption: State estimation on a check case

   rocket_ascent_ekf
