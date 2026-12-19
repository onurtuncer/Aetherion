.. ------------------------------------------------------------------------------
.. Project: Aetherion
.. Copyright (c) 2025-2026, Onur Tuncer, PhD, Istanbul Technical University
..
.. SPDX-License-Identifier: MIT
.. License-Filename: LICENSE
.. ------------------------------------------------------------------------------

.. _tutorial_drag_and_wind:

Tutorial: add drag and wind
===========================

In :doc:`first_simulation` the sphere fell with no air resistance. Here you
fly the same drop twice more, first with atmospheric drag and then with drag
and a steady wind, and see what each one changes. You need the build from the
first tutorial; the steps are the same, only the target differs.

The reference is again NASA TM-2015-218675: Atmospheric Scenario 6 (sphere
with drag) and Scenario 7 (the same drop in a 6.096 m/s eastward wind).

1. Drag
-------

From the repository root, build and run the drag case. The sphere has the same
mass and release point as before, and a constant drag coefficient of 0.1.

.. code-block:: bash

   REPO=$PWD
   cmake --build build --target SphereWithAtmosphericDrag --parallel
   cd "$(dirname "$(find build -name SphereWithAtmosphericDrag -type f | head -n 1)")"

   ./SphereWithAtmosphericDrag \
       --inputFileName  nasa_2015_scenario6_sphere_with_drag.json \
       --outputFileName atmos_06_output.csv \
       --startTime 0.0 --endTime 30.0 --timeStep 0.002 --writeInterval 50

Read ``altitudeMsl_m`` at ``time`` 30. It is now about 4 964.0 m. Without drag
it was about 4 754.5 m, so air resistance has held the sphere about 210 m
higher after 30 s. Its true airspeed is about 263.3 m/s, against about 292.7 m/s
for the free fall.

Compare with the NASA run. The reference file is in the repository, not next to
the executable:

.. code-block:: bash

   python3 compare_sim_validation.py atmos_06_output.csv \
       "$REPO/data/Atmos_06_SphereWithDrag/Atmos_06_sim_01_si_units.csv" \
       --interp --no-show

At 30 s the altitude differs from the reference by about 0.44 m.

2. Drag and wind
----------------

Go back to the repository root and run the wind case:

.. code-block:: bash

   cd "$REPO"
   cmake --build build --target DroppedSphereSteadyWind --parallel
   cd "$(dirname "$(find build -name DroppedSphereSteadyWind -type f | head -n 1)")"

   ./DroppedSphereSteadyWind \
       --inputFileName  nasa_2015_scenario7_dropped_sphere_steady_wind.json \
       --outputFileName atmos_07_output.csv \
       --startTime 0.0 --endTime 30.0 --timeStep 0.002 --writeInterval 50

The sphere now starts with a true airspeed of 6.096 m/s, because the air is
moving past it, although it is at rest relative to the ground. After 30 s the
altitude is about 4 964.2 m: a wind blowing sideways hardly changes how fast
the sphere falls, since drag acts on the speed relative to the air and the
fall speed dominates. What the wind changes is where the sphere goes. The drop is on the equator, so
the eastward distance is the change in ``longitude_rad`` times the Earth radius,
6.378 × 10\ :sup:`6` m. In the NASA reference runs the sphere ends 30 s about
6 m east of its release point without the wind (Earth rotation alone does
that) and about 14 m east with it. Work out the same figure from your two output
files.

Compare with the reference, whose file is again in the repository:

.. code-block:: bash

   python3 compare_sim_validation.py atmos_07_output.csv \
       "$REPO/data/Atmos_07_DroppedSphereSteadyWind/Atmos_07_sim_01_si_units.csv" \
       --interp --no-show

(``compare_sim_validation.py`` is copied next to the first two executables you
ran. If it is missing here, run it from ``$REPO/scripts`` instead.)

What you have done
------------------

You changed one physical effect at a time and read its size off the same
output column. The next cases add moving wind (:doc:`../examples/2d_wind_shear`)
and rotation (:doc:`../examples/tumbling_brick`). For how the drag and wind
models are chosen, see :doc:`../aero_wind_policies`.
