.. SPDX-License-Identifier: MIT
.. _adr-0025:

ADR-0025: Plant FMUs a hundred times faster than real time
==========================================================

:Status: Accepted, implemented
:Date: 2027-01-02
:Depends on: :ref:`adr-0015`, :ref:`adr-0017`, :ref:`adr-0024`

Context
-------

Hemerion steps the plant FMUs in closed loop with sensor models, firmware and PX4, and flies the same case with many
seeds. The plant has to take a small part of the time. The F-16 plant took most of a millisecond for a step of 10 ms in
turbulence, nearly all of it for the Newton iterations of the implicit Radau IIA. The flight is not stiff, so that
work buys nothing.

Decision
--------

**A target.** The median step of every plant FMU, at a communication step of 10 ms, takes at most 0.1 ms of computing:
100 times faster than real time.

**The F-16 plant flies with DOP853.** ``solver.implicit = 1`` brings Radau back. The three other ``solver`` parameters
that concern Newton's method stay, and act only then. A step above the error limits of :ref:`adr-0024` is logged once.

**So do the F-16 example programs**, by ``F16ExplicitIntegrator``.

**No -ffloat-store.** The ``gcc-release`` preset had this flag. It writes every intermediate number to memory. That
matters on the old x87 unit of 32-bit processors; x86-64 and ARM64 compute in double precision anyway.

**CI holds the target.** The benchmark job fails if the median step of ``F16Plant`` in turbulence or of
``TwoStageRocket`` is slower than 100 times real time. It reads the CPU time of the thread, so waiting does not count.
All other times stay advisory, as :ref:`adr-0017` says.

Evidence
--------

``F16Plant``, case 11 in turbulence of :math:`W_{20}` = 8 m/s, 20 000 steps of 10 ms, GCC 13, one core of a cloud machine:

.. list-table::
   :header-rows: 1
   :widths: 46 18 18 18

   * - Build
     - Median
     - p99
     - Mean
   * - Radau IIA, ``-ffloat-store``
     - 0.738 ms
     - 1.522 ms
     - 0.905 ms
   * - DOP853, ``-ffloat-store``
     - 0.043 ms
     - 0.088 ms
     - 0.048 ms
   * - DOP853
     - 0.026 ms
     - 0.050 ms
     - 0.028 ms

That is 32 times less on average, and about 370 times faster than real time at the median. ``TwoStageRocket`` takes
0.023 ms, 440 times faster than real time.

* **Same flight.** Over the 200 s the two integrators differ by 7 nm in altitude and by less than 1e-11 rad in attitude.
* **Same numbers without the flag.** All 42 outputs are equal bit for bit over the 20 000 steps.
* **All F-16 check cases.** With the step lengths of the documentation, no step is poor, and the largest difference in
  position between the integrators is:

.. list-table::
   :header-rows: 1
   :widths: 50 20 30

   * - Case
     - Step
     - Largest difference
   * - 11, steady flight
     - 10 ms
     - 5e-10 m
   * - 12, supersonic
     - 100 ms
     - 8e-9 m
   * - 13.1, altitude change
     - 20 ms
     - 2.5e-6 m
   * - 13.2, airspeed change
     - 20 ms
     - 3.4e-9 m
   * - 13.3, heading change
     - 20 ms
     - 2.8e-5 m
   * - 13.4, lateral side-step
     - 20 ms
     - 6.4e-6 m
   * - 15, circle at the North Pole
     - 20 ms
     - 3.3e-8 m
   * - 16, circle at the equator
     - 20 ms
     - 1.3e-7 m

**In the loop with PX4 and Hemerion.** 200 s of flight with steps of 4 ms, unmodified PX4 SITL, run as fast as it goes on two cores:

.. list-table::
   :header-rows: 1
   :widths: 64 18 18

   * - Loop
     - Computing
     - Real time
   * - Hemerion's sensors, turbulence 1e-3, Radau IIA
     - 108.9 s
     - 1.8 times
   * - Hemerion's sensors, turbulence 1e-3, DOP853
     - 25.4 s
     - 7.9 times
   * - Hemerion's sensors, calm, DOP853
     - 24.4 s
     - 8.2 times
   * - The bridge's own ideal sensors, turbulence 1e-3, DOP853
     - 16.6 s
     - 12.1 times

The flights pass the same checks. The plant is no longer the limit: its 50 000 steps take about 1.5 s. Hemerion's sensors add 9 s.
Their drivers and models talk through shared memory, and both sides wait for each other by yielding the processor. Most of the rest is PX4,
which spends 14 of its 20 s of processor time in the operating system.
Hemerion's ADR-0002 has since removed most of that waiting: about 10 times real time.

Alternatives
------------

* **RK4** takes a third of the time of DOP853 and is accurate enough in these flights. It has no error estimate, and the
  target does not need it.
* **A faster Newton iteration** was the earlier route (kept tape, one sweep for the Jacobian). It gave a factor of ten, and ends where
  the derivatives themselves cost more than the whole explicit step.

Consequences
------------

* A new parameter ``solver.implicit`` on ``F16Plant``. Value references behind it move by one; names do not change.
* Recorded runs of ``F16Plant`` differ from earlier ones in the last digits. A comparison bit for bit needs
  ``solver.implicit = 1``.
* The F-16 example programs fly with DOP853 too, 10 to 30 times faster. No digit of their published tables changes. The
  default of ``ISimulator`` stays Radau, which the other examples use.
* A plant that turns out stiff, with fast actuators for example, can return to Radau by its parameter.
