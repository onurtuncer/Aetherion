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
repository does not ship, so it is not written yet. With logs of your own,
follow :doc:`howto/replay_flight_log`.

How the documentation is organised
----------------------------------

The pages follow the Diátaxis framework, which separates four kinds of
documentation by what the reader is trying to do:

.. list-table::
   :header-rows: 1
   :widths: 20 30 50

   * - Kind
     - The reader wants to
     - What is in it
   * - Tutorials
     - learn by doing
     - One path to a result, no choices
   * - How-to guides
     - get a specific task done
     - Steps for a goal, and the NASA check cases with their results
   * - Reference
     - look a fact up
     - Interfaces, ports, options, file formats, models and their limits
   * - Explanation
     - understand why
     - The mathematics, results of studies, and the architecture decision records

The menu is sorted by these kinds. A new page belongs to one of the four and keeps to
it. ``tools/docs/check_docs.py`` checks that every page is in the menu and in the right place.
