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
with no choices to make on the way. Aetherion does not have standalone
tutorials yet; two are planned:

* run a first simulation (the dropped sphere) from a clean checkout to a plot;
* replay a recorded flight through the invariant EKF.

Until they exist, the closest material is:

* the *Tutorial* section of :doc:`codegen`, which builds with CppADCodeGen,
  generates the filter's C code and calls it;
* the *Building and Running* section of each case in :doc:`examples/index`.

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
     - this page, until the tutorials above are written
   * - How-to guides
     - get a specific task done
     - :doc:`examples/index` (run a validation case), :doc:`codegen`
   * - Reference
     - look a fact up
     - :doc:`api`, :doc:`fmus`, notation and frames, models and policies
   * - Explanation
     - understand why
     - the mathematics (spatial algebra, Lie groups, RKMK, sensor fusion)
       and the architecture decision records

A new page should say which of the four it is, and keep to it.
