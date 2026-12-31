.. ------------------------------------------------------------------------------
.. Project: Aetherion
.. Copyright (c) 2026, Onur Tuncer, PhD, Istanbul Technical University
..
.. SPDX-License-Identifier: MIT
.. License-Filename: LICENSE
.. ------------------------------------------------------------------------------

.. _px4_bridge:

PX4 bridge reference
====================

``aetherion_px4_bridge`` steps a plant FMU, a hold controller and optional sensor
FMUs in lockstep with PX4 SITL v1.18. For the reasons behind it see
:doc:`px4_sitl`; to use it, :doc:`howto/fly_f16_with_px4_bridge`.

Command line
------------

.. list-table::
   :header-rows: 1
   :widths: 30 20 50

   * - Option
     - Default
     - Meaning
   * - ``--profile FILE``
     - required
     - Vehicle profile.
   * - ``--fmus DIR``
     - required
     - Directory the profile's relative FMU paths start from.
   * - ``--scenario NAME``
     - ``calm``
     - Parameters to add, from the profile.
   * - ``--duration S``
     - 200
     - Simulated time.
   * - ``--speed realtime|max``
     - ``realtime``
     - Limit to real time, or not.
   * - ``--instance N``
     - 0
     - Listens on port 4560 + N.
   * - ``--bind ADDRESS``
     - 127.0.0.1
     - Local IPv4 address.
   * - ``--timeout S``
     - 60
     - Longest wait for PX4: to connect, and for each step.
   * - ``--log FILE``
     - none
     - CSV log.

Exit status 0 means that the run reached its end. Any broken rule ends it with
a message and status 1.

One step
--------

Step *k* ends at :math:`t_k = k\cdot 4` ms and does the following in this order:

#. Plant inputs: from the hold controller in ``HOLD``, from PX4's answer to step
   *k* − 1 in ``PX4``.
#. Sensor FMUs with ``every`` above 1 whose interval starts here, from the plant
   at the start of the step. They hold their outputs until their next step.
#. Plant, then the other sensor FMUs in the order of the profile. Each may read
   the plant and the FMUs before it.
#. ``HIL_SENSOR``, ``HIL_GPS`` when there is a new fix, and
   ``HIL_STATE_QUATERNION``, all from the state at :math:`t_k`.
#. Wait for the ``HIL_ACTUATOR_CONTROLS`` stamped :math:`t_k`.

PX4 stamps its answer with the time of the last ``HIL_SENSOR``. An answer to an
earlier step is dropped and counted; one for a later step is an error. Until
PX4's first answer the bridge does not wait and runs in real time.

The mode is ``PX4`` while bit 7 of the answer's ``mode`` field is set, and
``HOLD`` otherwise.

Profile
-------

A JSON file. An unknown key is an error. ``tools/px4_bridge/profiles/f16.json`` is
a complete example.

.. list-table::
   :header-rows: 1
   :widths: 34 66

   * - Key
     - Meaning
   * - ``schema``
     - 1.
   * - ``name``
     - For messages and the log.
   * - ``step_us``
     - Length of a step [µs]. PX4 expects 4000.
   * - ``px4.airframe``, ``px4.versions``
     - ID of the airframe file; PX4 versions tested.
   * - ``plant``, ``hold``
     - An FMU (next table). A source without an instance name in ``hold.inputs``
       is a plant output.
   * - ``truth``
     - Plant output for each truth value. All are required.
   * - ``actuators``
     - List of ``channel`` (1 to 16), ``port``, ``scale``, ``min``, ``max``, and
       optionally ``offset`` and ``from_trim``. The input is offset + scale ×
       output, limited. ``from_trim`` adds the value after the trim solve to the
       offset.
   * - ``sensors.channels``
     - Source of ``imu`` (required), ``baro``, ``gnss``, ``mag`` and ``diffp``:
       ``"ideal"`` or ``"fmu"``. A channel left out is not sent.
   * - ``sensors.date``
     - Decimal year for the World Magnetic Model.
   * - ``sensors.seed``
     - Seed of the dither on ideal channels.
   * - ``sensors.fmus``
     - List of FMUs with a ``name``, stepped in this order.
   * - ``sensors.decoder``
     - The one that publishes the :doc:`px4_measurement_contract`.
   * - ``scenarios``
     - Name → FMU instance → parameters.

.. list-table:: An FMU
   :header-rows: 1
   :widths: 34 66

   * - Key
     - Meaning
   * - ``fmu``
     - Path.
   * - ``min_version``
     - Lowest accepted ``version`` attribute (x.y.z).
   * - ``parameters``
     - Set during initialisation.
   * - ``inputs``
     - Input port → ``"instance:port"``. Real, Integer, Boolean and String ports.
       For another unit, a Real port takes ``{"from": "instance:port", "scale": 1,
       "offset": 0}``: scale × port + offset. A sensor FMU can also read
       ``field:x_ut``, ``field:y_ut`` and ``field:z_ut``: the World Magnetic
       Model's field at the vehicle on ``sensors.date``, body axes, in µT.
   * - ``initial_inputs``
     - Sensor FMUs only: the same, but set once, from the state at the start.
   * - ``every``
     - Sensor FMUs only: steps of the run in one step of this FMU, 1 if left out.
       Above 1, its inputs can come from the plant and the field only, and it cannot be the
       decoder.

Sensors from FMUs, as an example:

.. code-block:: json

   "sensors": {
     "channels": {"imu": "fmu", "baro": "fmu", "gnss": "fmu", "mag": "ideal", "diffp": "ideal"},
     "date": 2026.75,
     "seed": 1,
     "fmus": [
       {"name": "imu", "fmu": "/path/imu.fmu", "inputs": {"truth_fx": "plant:out.specificForce_x_m_s2"}},
       {"name": "gnc", "fmu": "/path/gnc.fmu", "inputs": {"spi_miso": "imu:spi_miso"}}
     ],
     "decoder": "gnc"
   }

Ideal channels
--------------

Truth in the units and frames of the messages: IMU every step, barometer,
magnetometer and differential pressure every 5th, GNSS every 25th. They are not
sensor models. A uniform dither is added because PX4 rejects a sensor that
repeats its value for more than 100 samples:

.. list-table::
   :header-rows: 1
   :widths: 50 50

   * - Quantity
     - Half width
   * - Accelerometer
     - 2e-5 m/s²
   * - Gyro
     - 5e-6 rad/s
   * - Static and differential pressure
     - 0.05 Pa
   * - Magnetometer
     - 0.001 µT

Log
---

Lines that start with ``#`` give the profile, the scenario, every parameter set,
the FMU versions, the source of every channel and the dither. Then one row per
step: time, mode, truth (position, true airspeed, attitude) and the plant
inputs. The numbers are written so that reading them back gives the same bits.
