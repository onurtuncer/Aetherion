.. ------------------------------------------------------------------------------
.. Project: Aetherion
.. Copyright (c) 2025-2026, Onur Tuncer, PhD, Istanbul Technical University
..
.. SPDX-License-Identifier: MIT
.. License-Filename: LICENSE
.. ------------------------------------------------------------------------------
.. _howto_regenerate_figures:

How to regenerate the validation figures
========================================

The comparison figures on the case pages for Scenarios 1, 2, 3, 6, 7, 8, 9 and
10 are produced by one script, so they can be brought up to date after a change
to the integrator or the models. The F-16 cases and the two-stage rocket have
their own scripts.

.. code-block:: bash

   cmake --preset gcc-release
   cmake --build build/gcc-release --parallel
   pip install numpy pandas matplotlib

   python3 scripts/regenerate_atmos_figures.py                  # all eight scenarios
   python3 scripts/regenerate_atmos_figures.py --scenario 6     # one scenario
   python3 scripts/regenerate_atmos_figures.py --scenario 1 2 3

For each scenario the script runs the example at the documented parameters
(30 s, step 2 ms, one row per 50 steps), compares the output with the NASA
reference run ``Atmos_XX_sim_01_si_units.csv`` and writes the plots, the
overview dashboard and ``error_summary.csv`` to ``doc/_static/atmosXX``.

The script looks for the executables in ``build/gcc-release``,
``build/gcc-debug``, ``build/src/Examples`` and the ``out/build`` trees used
by the Windows presets, and stops with a message if it finds none. These
outputs go into the documentation, so check the changes with ``git diff``
before committing them.

Options
-------

.. list-table::
   :widths: 30 70

   * - ``--scenario N [N ...]``
     - regenerate only these scenarios
   * - ``--sim-dir DIR``
     - keep the simulation CSVs in ``DIR`` (default: a temporary directory)
   * - ``--skip-sim``
     - reuse the CSVs already in ``--sim-dir`` instead of running the examples
   * - ``--dry-run``
     - print the commands without running them

The other cases
---------------

* F-16 cases: ``scripts/plot_f16_s11_nasa.py`` and the other
  ``scripts/plot_f16_s*_nasa.py``. Each is documented at its head and is also
  copied next to its example executable; see :doc:`../tutorials/f16_trim`.
* Two-stage rocket: ``scripts/plot_atmos17_scenario17.py``.
