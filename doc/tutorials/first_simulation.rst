.. ------------------------------------------------------------------------------
.. Project: Aetherion
.. Copyright (c) 2025-2026, Onur Tuncer, PhD, Istanbul Technical University
..
.. SPDX-License-Identifier: MIT
.. License-Filename: LICENSE
.. ------------------------------------------------------------------------------

.. _tutorial_first_simulation:

Tutorial: your first simulation
===============================

By the end of this tutorial you will have built Aetherion, flown a sphere
dropped from 9 144 m for 30 s, and compared the result with the NASA reference
run. It takes about half an hour, most of it the first build.

The case is NASA TM-2015-218675 Atmospheric Scenario 1: a sphere released from
rest, with J\ :sub:`2` gravity and no drag. It is the simplest check case, so
whatever you see is the library and not the vehicle.

What you need
-------------

* Git, CMake 3.26 or newer, and a C++23 compiler (a recent GCC or Clang, or
  Visual Studio).
* `vcpkg <https://vcpkg.io>`_, which supplies CppAD.
* Python 3 with ``numpy``, ``pandas`` and ``matplotlib``, for the last step.

1. Get the source
-----------------

.. code-block:: bash

   git clone https://github.com/onurtuncer/Aetherion.git
   cd Aetherion

You do not need the submodule: it is used by the test suite only, and this
tutorial builds without tests.

2. Point CMake at vcpkg
-----------------------

.. code-block:: bash

   git clone https://github.com/microsoft/vcpkg.git ~/vcpkg
   ~/vcpkg/bootstrap-vcpkg.sh
   export VCPKG_ROOT=~/vcpkg

On Windows use ``C:\vcpkg`` and ``bootstrap-vcpkg.bat``. CMake installs CppAD
from ``vcpkg.json`` during configuration; there is no separate install step.

3. Build the example
--------------------

.. code-block:: bash

   cmake -B build -DCMAKE_BUILD_TYPE=Release -DAETHERION_BUILD_TESTS=OFF
   cmake --build build --target DraglessSphere --parallel

The first configuration downloads and builds CppAD, so it is slow. The build
ends with the line *Copying NASA Atmos-01 config, validation data and
comparison script to build directory*: three files are copied next to the
executable, and the rest of the tutorial works from that directory.

4. Run it
---------

Go to the directory that holds the executable:

.. code-block:: bash

   cd "$(dirname "$(find build -name DraglessSphere -type f | head -n 1)")"
   ls

You should see ``DraglessSphere``, ``nasa_2015_scenario1_dragless_sphere.json``,
``Atmos_01_sim_01_si_units.csv`` and ``compare_sim_validation.py``. Now fly
the case:

.. code-block:: bash

   ./DraglessSphere \
       --inputFileName  nasa_2015_scenario1_dragless_sphere.json \
       --outputFileName atmos_01_output.csv \
       --startTime 0.0 --endTime 30.0 --timeStep 0.002 --writeInterval 50

The run integrates 30 s in steps of 2 ms and writes one row every 50 steps,
that is every 0.1 s, to ``atmos_01_output.csv``.

5. Look at the result
---------------------

Open ``atmos_01_output.csv``. The columns carry the NASA names. Read the
``altitudeMsl_m`` column down to the row with ``time`` equal to 30. The sphere
started at 9 144 m and should now be at about 4 754.5 m, falling at about
292.7 m/s.

6. Compare with the reference
-----------------------------

.. code-block:: bash

   python3 compare_sim_validation.py atmos_01_output.csv \
       Atmos_01_sim_01_si_units.csv --interp --no-show

The script writes plots of every column, with the error against the NASA run,
to ``comparison_output/``. Open ``overview_dashboard.png`` there. The curves
lie on top of each other, and the error traces are close to zero. The altitude
and velocity agree with the reference to a relative error below
1.2 × 10\ :sup:`-7`.

What you have done
------------------

You built the library, ran a check case and compared it with an independent
reference. From here:

* every other check case runs the same way; see :doc:`../examples/index`, and
  read :doc:`../examples/reading_validation_numbers` before comparing numbers;
* to see how this simulator is built, start with :doc:`../software_impl` and
  the explanation pages on spatial algebra and the RKMK integrators.
