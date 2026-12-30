.. ------------------------------------------------------------------------------
.. Project: Aetherion
.. Copyright (c) 2026, Onur Tuncer, PhD, Istanbul Technical University
..
.. SPDX-License-Identifier: MIT
.. License-Filename: LICENSE
.. ------------------------------------------------------------------------------

.. _howto_fly_f16_with_px4_probe:

How to fly the F-16 with PX4 using the probe
============================================

``tools/px4_bridge/probe/px4_probe.py`` connects the ``F16Plant`` FMU to stock
PX4 SITL. ``F16Autopilot`` flies until PX4 arms, then PX4 flies to a point
ahead. It is the script that showed the approach works. For new work use the
bridge: :doc:`fly_f16_with_px4_bridge`. The probe's sensors are ideal, with small white noise. To fly on Hemerion's
sensors, use ``examples/f16_px4/f16_px4.py`` in Hemerion.

Build PX4
---------

On Linux or in WSL2:

.. code-block:: bash

   git clone --recursive --branch v1.18.0 https://github.com/PX4/PX4-Autopilot.git
   bash PX4-Autopilot/Tools/setup/ubuntu.sh
   make -C PX4-Autopilot px4_sitl_default

Build the FMUs
--------------

In the Aetherion checkout:

.. code-block:: bash

   cmake --build build --target F16Plant_fmi2 F16Autopilot_fmi2 --parallel
   pip install fmpy pymavlink numpy

Fly
---

.. code-block:: bash

   python tools/px4_bridge/probe/px4_probe.py \
       --px4 ../PX4-Autopilot/build/px4_sitl_default \
       --fmus build/models/fmi2 --turbulence 1.8

PX4 arms after about 66 s of simulated time. Expect a climb of up to about
300 m at the handover. The run ends after 200 s with the largest deviations
in altitude, airspeed and bank, and ``PASS`` or ``FAIL``. PX4's own output is
in ``px4_probe.log``. Add ``--ulog flight.ulg`` to keep PX4's flight log.

The script installs the airframe file in a temporary directory, so the PX4
checkout stays unchanged. Ports 4560 (TCP) and 14550 (UDP) must be free, so
close QGroundControl first.

Use another sensor source
-------------------------

From a script of your own, call ``fly(options, make_sensors)``.
``make_sensors(options, truth)`` returns an object with two methods:

* ``measure(k, truth)`` returns a dictionary with the ports of the
  :ref:`measurement contract <px4_measurement_contract>` after step ``k``;
* ``close()`` ends the source.

The probe stops if the contract version is not 1 or if the IMU count does not
rise by exactly one per step.

If it fails
-----------

.. list-table::
   :header-rows: 1
   :widths: 40 60

   * - Symptom
     - Cause
   * - ``Address already in use``
     - Another simulator or PX4 is running.
   * - ``no controls from PX4``
     - PX4 stopped. Look at the end of ``px4_probe.log``.
   * - ``arm command result: 1``
     - PX4 refused to arm. ``px4_probe.log`` names the failed check.

See also
--------

* :doc:`../px4_sitl` for how the parts fit together
* :doc:`add_px4_airframe` for the airframe file
* :ref:`adr-0008` for the results and what they do not show
