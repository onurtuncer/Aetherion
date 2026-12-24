.. ------------------------------------------------------------------------------
.. Project: Aetherion
.. Copyright (c) 2026, Onur Tuncer, PhD, Istanbul Technical University
..
.. SPDX-License-Identifier: MIT
.. License-Filename: LICENSE
.. ------------------------------------------------------------------------------

.. _howto_add_px4_airframe:

How to add a PX4 airframe file
==============================

An airframe file is a short shell script of PX4 parameters. It tells PX4 what
kind of vehicle it flies, which output drives which surface, and the limits
and gains. This guide installs the F-16 file into PX4 v1.18 SITL and shows how
to write one for another vehicle.

.. note::

   ``aetherion_px4_bridge`` does not exist yet. To fly the F-16 file now, use
   the probe script: :doc:`fly_f16_with_px4_probe`. The file is not tuned.
   Its installation was tested with PX4 v1.18.0 on Linux.

Where the file goes
-------------------

.. list-table::
   :header-rows: 1
   :widths: 20 80

   * - Copy
     - Path
   * - Source, in Git
     - ``tools/px4_bridge/airframes/22016_aetherion_f16`` in Aetherion
   * - Used by PX4
     - ``build/px4_sitl_default/etc/init.d-posix/airframes/`` in the PX4
       checkout

Edit the first and copy it to the second. The PX4 source tree stays
unchanged. The build directory is overwritten by a clean build, so copy the
file again after one.

The name is ``<ID>_<name>`` without a dot. PX4 finds the file by its ID, so
the ID must not be used by another file in that directory.

Install the F-16 file
---------------------

On Linux or in WSL2, with PX4 v1.18 checked out next to Aetherion:

.. code-block:: bash

   cd PX4-Autopilot
   make px4_sitl_default
   cp ../Aetherion/tools/px4_bridge/airframes/22016_aetherion_f16 \
      build/px4_sitl_default/etc/init.d-posix/airframes/

Check that PX4 loads it
-----------------------

.. code-block:: bash

   PX4_SYS_AUTOSTART=22016 ./build/px4_sitl_default/bin/px4

PX4 prints ``env SYS_AUTOSTART: 22016`` and then waits for the simulator:

.. code-block:: text

   INFO  [simulator_mavlink] Waiting for simulator to accept connection on TCP port 4560

It stays there until a simulator connects. Stop it with Ctrl-C. If it prints
``no autostart file found`` instead, the file is not in the directory above.

If the simulator runs on another host, such as Windows with PX4 in WSL2, set
``PX4_SIM_HOST_ADDR`` to that host's address.

Write a file for another vehicle
--------------------------------

1. Copy the F-16 file under a new, unused ID.
2. Keep ``rc.fw_defaults`` for a fixed-wing aircraft. Other vehicle types have
   their own defaults file in ``ROMFS/px4fmu_common/init.d``.
3. Describe each control surface with ``CA_SV_CS<n>_TYPE`` and its torque sign
   with ``CA_SV_CS<n>_TRQ_{R,P,Y}``.
4. Assign the outputs with ``PWM_MAIN_FUNC<n>``: 101 is the first motor, 201
   the first control surface. The order must match the actuator map in the
   vehicle's bridge profile.
5. Set the airspeeds. PX4 expects calibrated airspeed in m/s. If any north or
   east velocity can exceed 100 m/s, raise ``EKF2_VEL_LIM``: PX4 clamps its
   estimate there, without a message.
6. Set the gains last, in flight tests with the plant.

Do not set the GNSS delay in the airframe file. PX4's simulator start-up
script runs later and replaces the default. Pass it in the environment, where
it takes precedence, for example ``PX4_PARAM_SENS_GPS0_DELAY=100``.

See also
--------

* :doc:`../px4_measurement_contract` for the F-16 actuator map
* :doc:`../px4_sitl` for how the parts fit together
