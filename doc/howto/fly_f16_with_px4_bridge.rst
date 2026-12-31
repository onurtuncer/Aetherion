.. ------------------------------------------------------------------------------
.. Project: Aetherion
.. Copyright (c) 2026, Onur Tuncer, PhD, Istanbul Technical University
..
.. SPDX-License-Identifier: MIT
.. License-Filename: LICENSE
.. ------------------------------------------------------------------------------

.. _howto_fly_f16_with_px4_bridge:

How to fly the F-16 with PX4
============================

``aetherion_px4_bridge`` connects the ``F16Plant`` FMU to stock PX4 SITL.
``tools/px4_bridge/fly.py`` starts both, arms PX4 and checks the flight. PX4
runs on Linux or in WSL2; these steps are for a computer that runs everything
there.

Build PX4
---------

.. code-block:: bash

   git clone --recursive --branch v1.18.0 https://github.com/PX4/PX4-Autopilot.git
   bash PX4-Autopilot/Tools/setup/ubuntu.sh
   make -C PX4-Autopilot px4_sitl_default

Build the bridge and the FMUs
-----------------------------

In the Aetherion checkout, with the ``ecos`` submodule present:

.. code-block:: bash

   git submodule update --init vendor/ecos
   cmake -B build -DCMAKE_BUILD_TYPE=Release -DAETHERION_BUILD_PX4_BRIDGE=ON
   cmake --build build --target aetherion_px4_bridge F16Plant_fmi2 F16Autopilot_fmi2 --parallel
   pip install pymavlink

``unzip`` and, with GCC, ``libtbb-dev`` must be installed.

Fly
---

.. code-block:: bash

   python tools/px4_bridge/fly.py \
       --px4 ../PX4-Autopilot/build/px4_sitl_default \
       --bridge build/tools/px4_bridge/aetherion_px4_bridge \
       --fmus build/models/fmi2 --scenario 1e-2

``F16Autopilot`` flies first. PX4 arms after about 66 s of simulated time and
flies on at the same altitude, within about 10 m. After 200 s the script prints the
largest deviations from the start and ``PASS`` or ``FAIL``.

Useful options:

* ``--scenario``: ``calm``, or turbulence named by how rarely it is exceeded:
  ``1e-2``, ``1e-3``, ``1e-5``, which stand for 1.8, 2.9 and 7.0 m/s RMS.
  The airframe file is tuned for the first two; ``1e-5`` can exceed the limits
  (:ref:`adr-0008-status`).
* ``--instance N``: fly several at once, one instance number each.
* ``--speed max``: as fast as the computer allows. Two runs are not identical at
  any speed, because PX4's threads and the arm command are not in lockstep: two
  calm runs held altitude within 2.6 m and 3.3 m.
* ``--ulog flight.ulg``: keep PX4's flight log.

The bridge writes one row per step to ``px4_bridge.csv``, and PX4's console
output goes to ``px4.log``.

Use Hemerion's sensors
----------------------

``examples/f16_px4/fly_bridge.py`` in Hemerion puts its IMU, barometer, GNSS and
magnetometer FMUs into this profile and starts ``fly.py``. For other sensors, copy
``tools/px4_bridge/profiles/f16.json``, add the sensor FMUs and the decoder under
``sensors.fmus``, set the channels they supply to ``"fmu"``, and pass the file with
``--profile``. :doc:`../px4_bridge` has the format.

PX4 on another computer
-----------------------

The bridge listens on loopback only. With the bridge on Windows and PX4 in
WSL2, start the bridge by hand with ``--bind`` and an address PX4 can reach, and
set ``PX4_SIM_HOST_ADDR`` to it. The link has no authentication, so do not bind
to a network you do not trust.

If it fails
-----------

.. list-table::
   :header-rows: 1
   :widths: 42 58

   * - Message
     - Cause
   * - ``cannot listen on 127.0.0.1:4560``
     - Another simulator is running.
   * - ``PX4 did not connect``
     - PX4 did not start. Look at the end of ``px4.log``.
   * - ``no controls from PX4``
     - PX4 stopped or hangs. Look at the end of ``px4.log``.
   * - ``arm command result: 1``
     - PX4 refused to arm. ``px4.log`` names the failed check.
   * - ``... does not fit the MAVLink field ...``
     - The vehicle left the range of the interface, for example 327 m/s along
       one axis.
   * - ``FMU ... has version ...; the profile needs at least ...``
     - Build the FMUs again.
