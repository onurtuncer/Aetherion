.. ------------------------------------------------------------------------------
.. Project: Aetherion
.. Copyright (c) 2025-2026, Onur Tuncer, PhD, Istanbul Technical University
..
.. SPDX-License-Identifier: MIT
.. License-Filename: LICENSE
.. ------------------------------------------------------------------------------
.. _howto_run_fmu:

How to run the F16Plant FMU from Python
=======================================

The plant FMUs are FMI 2.0 Co-Simulation units, so any master can drive them.
This guide uses `FMPy <https://github.com/CATIA-Systems/FMPy>`_, which is what
the repository's own FMU test uses. The port names are listed in :doc:`../fmus`.

Build the FMU
-------------

.. code-block:: bash

   cmake --build build --target F16Plant_fmi2 --parallel   # or AetherionPlantFMUs for both plants
   pip install fmpy numpy

The archive is written to ``build/models/fmi2/F16Plant/F16Plant.fmu`` (under
the build directory of the configuration you used; the Windows presets put it
below ``out/build/<preset>/``).

Run it
------

.. code-block:: python

   import tempfile
   from fmpy import read_model_description, extract
   from fmpy.fmi2 import FMU2Slave

   fmu = "build/models/fmi2/F16Plant/F16Plant.fmu"
   md = read_model_description(fmu)
   vr = {v.name: v.valueReference for v in md.modelVariables}
   unzipdir = extract(fmu, tempfile.mkdtemp(prefix="f16plant_"))

   slave = FMU2Slave(guid=md.guid, unzipDirectory=unzipdir,
                     modelIdentifier=md.coSimulation.modelIdentifier,
                     instanceName="f16")
   slave.instantiate()
   slave.setupExperiment(startTime=0.0)
   slave.enterInitializationMode()
   # Parameters keep the Scenario 11 defaults unless set here, before the next call.
   slave.setReal([vr["vt0_fps"]], [565.685])
   slave.exitInitializationMode()          # the trim solve runs here

   t, dt = 0.0, 0.05
   for _ in range(int(60 / dt)):
       slave.doStep(t, dt, True)
       t += dt
   alt, vt, alpha = slave.getReal([vr["out.alt_m"], vr["out.vt_m_s"], vr["out.alpha_deg"]])
   print(f"t = {t:.1f} s   alt = {alt:.2f} m   TAS = {vt:.2f} m/s   alpha = {alpha:.3f} deg")

   slave.terminate()
   slave.freeInstance()

The elevator and throttle inputs start at their trim values, so a run in which
you set no inputs is the open-loop trim case of :doc:`../tutorials/f16_trim`.
Parameters can only be set between ``enterInitializationMode`` and
``exitInitializationMode``; the fixed-step size is yours to choose, and the
turbulence filters assume it does not change during a run.

Set the conditions
------------------

Pass any of these to ``setReal`` in the initialisation block:

.. list-table::
   :header-rows: 1
   :widths: 30 70

   * - Parameters
     - Effect
   * - ``vt0_fps``, ``alt0_ft``, ``heading0_deg``
     - the trim flight condition
   * - ``lat0_deg``, ``lon0_deg``
     - where on the Earth the run starts
   * - ``wind.north_mps``, ``wind.east_mps``, ``wind.down_mps``
     - a steady wind in NED
   * - ``turb.sigma_u_mps``, ``turb.sigma_v_mps``, ``turb.sigma_w_mps``
     - Dryden gust intensity; all three zero means turbulence off
   * - ``turb.seed``
     - the turbulence noise stream, so a run can be repeated gust for gust

The defaults and units of every port are in :ref:`fmu_f16plant`.

Checkpoint and roll back
------------------------

The plant FMUs declare ``canGetAndSetFMUstate``, so a master can save a state
and return to it:

.. code-block:: python

   state = slave.getFMUState()      # at t = 5 s, say
   ...                              # step on
   slave.setFMUState(state)         # back to the checkpoint; step again from there
   slave.freeFMUState(state)

A rolled-back run reproduces the original exactly, turbulence included. The
autopilot FMU keeps no state of its own and does not offer this.

Check the version that built it
-------------------------------

The Aetherion release is the ``version`` attribute of ``fmiModelDescription``
inside the archive. Read it from there, and not from a CMake package
configuration, which can be newer than a stale build tree:

.. code-block:: python

   import zipfile
   import xml.etree.ElementTree as ET

   with zipfile.ZipFile(fmu) as z:
       print(ET.fromstring(z.read("modelDescription.xml")).get("version"))

Ports that arrived in later releases (for example the ``wind.*`` and ``turb.*``
ports in 0.16.0) are listed with their first version in :ref:`fmu_version`.

Run the repository's FMU test
-----------------------------

.. code-block:: bash

   python3 src/FMU/F16Plant/test_f16plant.py --fmu build/models/fmi2/F16Plant/F16Plant.fmu

It checks trim stability, save and restore (calm and turbulent), a nonzero start
time and the start values in the model description. It also runs under CTest
when Python with ``fmpy`` was found at configure time.
