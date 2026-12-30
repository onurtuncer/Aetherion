.. ------------------------------------------------------------------------------
.. Project: Aetherion
.. Copyright (c) 2026, Onur Tuncer, PhD, Istanbul Technical University
..
.. SPDX-License-Identifier: MIT
.. License-Filename: LICENSE
.. ------------------------------------------------------------------------------
.. _howto_measure_performance:

How to measure performance
==========================

Three questions, three tools. Start with the first and go on only if you need
to: is a simulation step fast enough, which part of it is slow, and is that part
slow on its own? :doc:`../benchmarks` lists every option and file.

Build
-----

.. code-block:: bash

   cmake -B build/bench -DCMAKE_BUILD_TYPE=Release -DAETHERION_BUILD_BENCHMARKS=ON
   cmake --build build/bench --parallel --target aetherion_kernels aetherion_step_host F16Plant_fmi2

Time the steps of the F-16
--------------------------

.. code-block:: bash

   python benchmarks/bench.py steps --build build/bench --out runs/before

This flies 200 s in turbulence and times every ``fmi2DoStep``. Read p99 and the
number of steps longer than the communication interval, not only the median.

Compare the wall-clock and CPU rows. If a step is slow only on the wall clock, the
program was waiting for the processor. That is the computer, not the model.

Find out whether a change made it faster
----------------------------------------

Build the old and the new version in two directories with the same options, then:

.. code-block:: bash

   python benchmarks/bench.py ab --baseline build/old --candidate build/new --out runs/ab

It runs them in turn, so that a warmer or busier computer affects both, and
reports the ratio with its range over the rounds. If the range includes 1, you
have not shown a difference.

The comparison is refused if the results differ, because a faster wrong answer is
no speedup. If your change alters round-off on purpose, state how much is
acceptable with ``--tolerance`` and justify it (:ref:`adr-0005`).

See where a slow step spends its time
-------------------------------------

Use a separate build with trace zones, and `Tracy
<https://github.com/wolfpld/tracy>`_ 0.11.1 to look at it:

.. code-block:: bash

   cmake -B build/tracy -DCMAKE_BUILD_TYPE=Release \
         -DAETHERION_BUILD_BENCHMARKS=ON -DAETHERION_ENABLE_TRACY=ON
   cmake --build build/tracy --parallel --target aetherion_step_host F16Plant_fmi2
   python benchmarks/bench.py steps --build build/tracy --out runs/trace --steps 3000 --pause 5

Connect the Tracy profiler to ``127.0.0.1`` during the pause, or record with
``tracy-capture -a 127.0.0.1 -o step.tracy``. Sort the *communication step* zones by
duration, open a slow one and look at the plots below it: more Newton iterations,
or a tape recording, explain most of them.

Do not take times from this build. ``bench.py compare`` refuses them.

Time one kernel
---------------

.. code-block:: bash

   python benchmarks/bench.py kernels --build build/bench --out runs/kernels --filter stage_jacobian

Count instructions
------------------

.. code-block:: bash

   python benchmarks/bench.py perf --build build/bench --out runs/perf

Needs Linux and ``perf``. Instruction counts vary far less than times, so they
show small changes on a busy computer. A counter the computer does not offer is
reported as missing. Virtual machines often offer none.

If the numbers do not repeat
----------------------------

* Close other programs, and keep a laptop on mains power.
* Pin the run to one processor: ``taskset -c 2 python benchmarks/bench.py ...``. Do it
  for both runs; the manifest records it and the comparison checks it.
* Run ``ab`` with the same build twice. The range it prints is the smallest
  difference you can see on this computer.
