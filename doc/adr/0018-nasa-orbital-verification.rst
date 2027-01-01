.. SPDX-License-Identifier: MIT
.. _adr-0018:

ADR-0018: NASA NESC orbital 6-DoF verification and coverage roadmap
===================================================================

:Status: Accepted; all 26 cases compared at the full hours
:Date: 2026-12-30
:Depends on: :ref:`adr-0002`, :ref:`adr-0003`, :ref:`adr-0005`, :ref:`adr-0006`

Context
-------

Atmospheric scenario 17 exercises ascent through orbital insertion.
A separate verification suite is needed to expose long-duration phase
error, frame initialization mistakes and coupling between orbital motion
and attitude. For example, a spacecraft at rest relative to its local
orbital frame rotates relative to inertial space. A position-only test
can miss that error entirely.

Decision
--------

Track all 26 Earth-orbital entries in the
`NASA NESC 2015 catalogue <https://nescacademy.nasa.gov/flightsim/2015>`_
as a distinct verification programme under ADR-0006. Use NASA/TM-2015-218675,
Volume II, Appendix C together with the case pages, their errata and
the delivered reference histories. Keep separate identifiers for
atmospheric and orbital cases. Lunar cases are a future extension.

Use the existing rigid-body dynamics and geometric integrators. Supply
the environment, vehicle and prescribed loads through model policies.
Keep NASA file formats, initial-condition conversions and reference
comparisons in the verification harness. A case-specific correction to
the propagated state would invalidate the comparison.

The gravity models for the cases are the subject of :ref:`adr-0019`.

Coverage roadmap
----------------

Priorities apply within this programme. Each identifier has its own
result, including variants that share a model. All start as planned.

.. list-table::
   :header-rows: 1
   :widths: 12 28 60

   * - Priority
     - Orbital cases
     - Verification focus
   * - P0
     - 2
     - Establish the ISS inverse-square baseline and phase error.
   * - P0
     - 8A, 8B
     - Isolate free attitude motion with zero and nonzero inertial rates.
   * - P0
     - 10A, 10B, 10C, 10D
     - Exercise gravity-gradient torque on a cylinder across two orbit
       shapes and two initial rate conditions.
   * - P1
     - 3A, 3B
     - Compare degree and order 4 and 8 Earth gravity on the ISS model.
   * - P1
     - 4
     - Isolate Sun and Moon perturbations with pinned ephemerides.
   * - P1
     - 5A, 5B, 5C
     - Exercise MET density and ISS drag across solar activity levels.
   * - P1
     - 6A, 6B, 6C, 6D
     - Compare sphere drag models, then verify the timing and direction
       of cylinder manoeuvres.
   * - P1
     - 7A, 7B, 7C, 7D
     - Separate drag and gravity truncation effects in eccentric motion.
   * - P1
     - 9A, 9B, 9C, 9D
     - Check forced ISS rotation and the addition of translational loads.
   * - P2
     - FULL
     - Combine 8 by 8 gravity, gravity-gradient torque, third bodies
       and MET-driven drag in the highly elliptical ISS case.

Reference inputs and frames
---------------------------

Keep a machine-readable manifest per case. Pin source URLs, retrieval
date, file digests, simulator IDs, errata, epoch, time scale, duration,
sampling grid, constants, mass properties, force and moment frames,
model switches and initialization precision. Record the gravity
coefficient normalization, Earth rotation model, ephemeris and atmosphere
inputs where used. Report missing inputs as blocked. A simplified run
can isolate an error but cannot qualify the original case.

Check the initial state independently before integration. Convert J2000
position and velocity, local vertical/local horizontal (LVLH) attitude
and body rates to the conventions in ADR-0002. Record the direction of
each rotation and both the reference and expression frames of each rate.
For inertial frame I, local frame L and body B, use

.. math::

   {}^B\omega_{B/I} = {}^B\omega_{B/L}
                       + R_{B\leftarrow L}\,{}^L\omega_{L/I}.

Include regression fixtures for the following NASA corrections.

* `Case 8A <https://nescacademy.nasa.gov/flightsim/2015/orbital/occ08a>`_
  specifies attitude relative to LVLH and zero inertial angular rate.
* `Case 10A <https://nescacademy.nasa.gov/flightsim/2015/orbital/occ10a>`_
  starts with zero LVLH-relative rate. Use the corrected inertial pitch
  rates for 10A and 10C and the corrected 1-2-3 attitude sequence for
  10A through 10D. Preserve the case-specific precision.
* `FULL <https://nescacademy.nasa.gov/flightsim/2015/orbital/occfull>`_
  uses time-varying MET density. Record the correction to the report.

Verification and acceptance
---------------------------

#. Start with the entire 28,800 seconds of
   `case 2 <https://nescacademy.nasa.gov/flightsim/2015/orbital/occ02>`_.
   Independently propagate the two-body translation with a Kepler solver.
   Check position, velocity, phase, specific energy and angular momentum.
   Include the prescribed attitude and rate histories. Track drift over
   time since small energy error alone can hide along-track error.
#. For 8A and 8B check torque-free rotational energy and inertial angular
   momentum. For the 10 series test the torque sign independently, zero
   torque on a principal-axis alignment and the inverse-cube dependence
   at fixed orientation. Apply invariants only when the loads permit.
#. Compare histories on common timestamps with each selected NASA run.
   Record sample gaps, alignment and interpolation. Split integration
   at prescribed load changes. Never interpolate across a discontinuity.
   Report peak, RMS and final position, velocity, attitude and angular
   rate errors with units and time of peak. Use the rotation angle of
   the relative orientation so opposite quaternion signs agree.
#. Compare explicit RK4 RKMK and implicit Radau IIA RKMK at successively
   halved step sizes. Record nonlinear tolerances and failed solves.
   Separate numerical convergence from differences among reference
   simulations. Set per-case, per-observable tolerances under ADR-0005
   before qualification. Reference spread alone is insufficient.
#. Publish case status, configuration, commit, residual histories and
   reproduction commands. Distinguish planned, blocked, running, failed
   and verified cases. Only a complete run passing every required check
   counts as verified. Keep the denominator fixed at 26. Run small
   frame and physics tests on pull requests and the full available suite
   on scheduled and release builds. Flag lost coverage explicitly.

Results
-------

2027-01-01: all 26 cases are flown by ``tests/Validation/Orbital`` on every pull request and agree
with NASA's simulations. The numbers, the reading of them and the faults in the reference data are
in :ref:`orbital_cases`.

Tolerances are to the closest NASA simulation: 0.2 mm where all programs solve the same equations,
20 mm with the gravity field, 10 mm for the burns, and 1.5 m with drag. The second closest must be no
farther than NASA's simulations are from each other.

Open before a case counts as *verified* in the sense above:

* The reference data are an extract at the full hours (``data/Orbital_checkcases/README.md``). The
  histories with a sample every minute are in NASA's archive, which could not be downloaded from the
  machine where this was done. Peaks between the hours are not checked.
* The comparison uses ``DOP853``. The implicit integrator was not run on these cases.

Alternatives and consequences
-----------------------------

Starting with FULL would make a discrepancy hard to assign to a frame,
force model or integrator. A separate orbit-only propagator would bypass
the six-degree-of-freedom path used by atmospheric vehicles. The staged
approach adds reference-data maintenance and long-running tests, while
letting each new physical effect be checked independently. Agreement
with the NASA simulations is verification evidence. Experimental
validation and flight qualification require separate evidence.
