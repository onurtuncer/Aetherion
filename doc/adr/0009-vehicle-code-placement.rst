.. SPDX-License-Identifier: MIT
.. _adr-0009:

ADR-0009: Placement of vehicle and simulation code used by FMU adapters
=======================================================================

:Status: Proposed (undecided; options below, no choice has been made)
:Date: 2026-12-11
:Depends on: :ref:`adr-0001`, :ref:`adr-0008`

Context
-------

Seven include edges are recorded in ``baseline_violations.json`` because they
point against the declared component graph:

* ``Aetherion/Aetherion.h`` (the aggregate) includes
  ``Aetherion/Simulation/Application.h`` and
  ``Aetherion/Simulation/EntryPoint.h``.
* ``src/FMU/F16Plant/F16PlantFMU.cpp`` includes
  ``Aetherion/Examples/F16SteadyFlight/F16Types.h`` and the simulation headers
  ``BodySpecificForce.h``, ``MakeSnapshot1.h`` and ``Snapshot1.h``.
* ``src/FMU/TwoStageRocket/TwoStageRocketFMU.cpp`` includes
  ``Aetherion/Examples/TwoStageRocket/TwoStageRocketSimulator.h``.

The FMU adapters wrap vehicle models that live under ``Examples`` and snapshot
helpers that live under ``Simulation``. The adapters are production artifacts
(the plant FMUs are tested under FMPy), while ``Examples`` and ``Simulation``
are applications built on top. An adapter depending on an application layer
inverts the intended direction. The aggregate header pulls the simulation entry
points into every consumer that includes it.

Options
-------

A. Vehicles component. Move the F16 and two-stage rocket models and their
   types into a new component (for example ``Aetherion::Vehicles``) that links
   Dynamics. FMU adapters and examples both link it. Clearest direction, most
   code moved, one more export.

B. Move into Dynamics. Place the vehicle models and snapshot helpers under
   Dynamics. No new target, but Dynamics grows to hold vehicle-specific data
   and the library is heavier for consumers that want only the integrators.

C. Move into the FMU adapter layer. The adapters own the vehicle code they
   wrap and the examples include it from there. Smallest change for the
   adapters, but examples then depend on FMU sources and the vehicle models
   are not reusable without FMU infrastructure.

The aggregate edges are separate: remove the two Simulation includes from
``Aetherion.h`` and ship them in a header of the Simulation target. Consumers
that include ``Aetherion.h`` for those entry points must include the new header.
This is a source-compatible change only if a forwarding include is kept for one
release.

Recommendation
--------------

Option A for the vehicle code, plus the aggregate change above. This is a
recommendation, not a decision: it moves the most code and the choice of
component names and of the deprecation period belongs to the maintainer.

Consequences and acceptance
---------------------------

Whichever option is chosen, the seven baseline entries are removed in the same
change, the boundary check passes with an empty baseline, the plant FMUs build
and pass the FMPy checks unchanged, and the numerical results of the examples
and the NESC verification cases are identical to the pinned baseline.
