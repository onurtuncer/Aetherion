.. SPDX-License-Identifier: MIT

How to replay a recorded flight through the filter
==================================================

``EkfReplay`` runs the reference filter on the logs of a Hemerion co-simulation and compares
it with the truth. The files and columns it reads are in :doc:`../replay_log_contract`.

Build it
--------

.. code-block:: bash

   cmake --build build --target EkfReplay

It is one of the examples, so ``AETHERION_BUILD_EXAMPLES`` must be ``ON`` (:doc:`../build_options`). It
needs no CppAD.

Run it
------

Give the directory with the sensor logs and the truth log of the host:

.. code-block:: bash

   EkfReplay --logs run1 --truth run1/f16_truth.csv --output run1/ekf

The run configuration is read from ``run1/f16_truth.config``, which must exist; use ``--sidecar`` if
it has another name. If the logs have no GNSS velocity, choose the configuration without it:
``--config nav-baro-gnss``.

Read the result
---------------

* The summary on the screen: how many records were used and rejected, the clock fit, and the
  consistency statistics of the second half. ANEES and NIS per dimension near 1 mean that the
  filter's covariance fits its errors.
* ``run1/ekf_states.csv``: estimate, truth, error and sigmas for each IMU sample.
* ``run1/ekf_updates.csv``: one row for each measurement, with its NIS.

``--csv off`` prints the summary only.

If the statistics are bad
-------------------------

.. list-table::
   :header-rows: 1
   :widths: 50 50

   * - What you see
     - What it usually is
   * - ANEES far above 1, every NIS near 1
     - Filter and measurements agree, and the truth does not: a time stamp or a frame. Try
       ``--imu-time-shift``.
   * - NIS of one sensor far from 1
     - Its noise is set wrong: ``--baro-sigma`` or one of the ``--gnss-*-scale`` options.
   * - The program stops and names columns
     - The log has another format than the contract.

``EkfReplay --help`` lists every option. To change the tuning for more than one flight, see
:doc:`tune_filter`.
