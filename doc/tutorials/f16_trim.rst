.. ------------------------------------------------------------------------------
.. Project: Aetherion
.. Copyright (c) 2025-2026, Onur Tuncer, PhD, Istanbul Technical University
..
.. SPDX-License-Identifier: MIT
.. License-Filename: LICENSE
.. ------------------------------------------------------------------------------


.. _tutorial_f16_trim:

Tutorial: trim an F-16 and fly it straight and level
====================================================

The first two tutorials dropped spheres. This one flies an aircraft. Aetherion
first solves for the trim, the angle of attack, elevator angle and throttle at
which the F-16 holds level flight, then integrates 180 s from that state with
no pilot and no autopilot. If the trim is a true equilibrium of the equations
being integrated, the aircraft stays where it was put. That makes this a
sharp test of the whole stack: the aerodynamic tables, the engine, the gravity
model, the rotating Earth and the integrator.

The case is NASA TM-2015-218675 Atmospheric Scenario 11: 10 013 ft over Kitty
Hawk, heading 45°, 335 knots true airspeed (Mach 0.525). You need the build
from :doc:`first_simulation`.

1. Build and run
----------------

From the repository root:

.. code-block:: bash

   cmake --build build --target F16SteadyFlight --parallel
   cd "$(dirname "$(find build -name F16SteadyFlight -type f | head -n 1)")"

   ./F16SteadyFlight --timeStep 0.01 --startTime 0 --endTime 180 \
       --writeInterval 10 --outputFileName f16_s11.csv

2. Read the trim
----------------

Before it integrates anything the program prints what it found. The start of
the log looks like this:

.. code-block:: text

   Running trim solver  (W = 20423.0 lbf, V = 565.68 ft/s, h = 10013 ft) ...
   Trim converged:
     alpha = 2.6391 deg
     el    = -3.2325 deg
     pwr   = 13.8738 %
     |r|   = 4.3e-07 lbf

The angle of attack, 2.6391°, falls between the two NASA reference simulations
that hold altitude, 2.6387° and 2.6389°. The residual, 4.3 × 10\ :sup:`-7` lbf,
says the forces and moment balance to well below the solver's tolerance. The
weight in the first line, 20 423 lbf, is lower than the aircraft's static
weight of 20 509 lbf: it is the apparent weight, after the relief from the
Earth's rotation. :ref:`trim_rotating_earth` explains why that matters.

3. Check that it stayed put
---------------------------

Open ``f16_s11.csv``. The altitude column starts at 3 051.96 m (10 013 ft).
At ``time`` 180 it should read about 3 051.92 m, which is 10 012.87 ft: the
aircraft has moved 0.13 ft in three minutes of unpiloted flight.

Now compare with the NASA run:

.. code-block:: bash

   python3 plot_f16_s11_nasa.py

The script finds the NASA reference files that CMake copied beside the
executable and writes ``figures/`` with a plot for each group of channels. Open
``figures/fig_overview.png``. The Aetherion and NASA curves overlay, and
``figures/error_summary.csv`` lists the error of each channel.

One effect is visible and is correct: the roll angle drifts slowly to about
−0.08°. That is the aircraft's spiral mode answering the Coriolis acceleration,
and the NASA simulation 05 shows the same drift, −0.073° at 180 s against
−0.078° in Aetherion.

What you have done
------------------

You trimmed a six-degree-of-freedom aircraft model and checked the trim by
integrating it. To see how the trim is computed and which data tables feed it,
read :doc:`../examples/f16_steady_flight`. The next case, :doc:`../examples/f16_case_12`,
repeats this at Mach 2.
