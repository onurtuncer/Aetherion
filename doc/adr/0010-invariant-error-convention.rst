.. SPDX-License-Identifier: MIT
.. _adr-0010:

ADR-0010: Invariant error convention as a template parameter
============================================================

:Status: Proposed (records a decision already taken for the code)
:Date: 2026-12-11
:Depends on: :ref:`adr-0003`, :ref:`adr-0004`, :ref:`adr-0005`

Context
-------

The reference invariant EKF on SE_2(3) x R^7 can linearise about a
right-invariant error (X Xhat^-1, world-frame components) or a left-invariant
error (Xhat^-1 X, body-frame components). :ref:`adr-0003` fixes the names and
the side of the correction but does not choose between the two. The choice
affects the Jacobians, the meaning of the covariance coordinates, the
float32 behaviour of the filter and the configuration of the generated flight
code. Evidence for the choice depends on the vehicle: the maintainer's
priority is the rocket, not the VTOL case.

Decision
--------

The convention is a template parameter of the process model, the measurement
models and the filter (``ErrorConvention`` in ``Aetherion/Estimation/Blocks.h``;
``InvariantEKF<S, C>``). Both filters exist on the same models and share one
implementation of everything that does not depend on the side. The convention
is named in the configuration descriptor, so each choice has its own
configuration hash and generated artifacts carry it. The default stays
right-invariant, provisionally.

Only the configuration that is generated for the flight computer has to commit
to one convention. That commit is taken on replay evidence for the intended
vehicles, both conventions run on the same logs, and is recorded as an
amendment to this ADR.

Alternatives and consequences
-----------------------------

* Fix right-invariant now: simplest, but commits before the evidence exists
  and would force a rewrite if the left-invariant filter performs better for
  the rocket.
* Fix left-invariant now: same objection.
* A run-time switch: rejected; the two filters differ in types and in the
  generated code, and a run-time branch would hide the difference from the
  hash.

Both conventions must be kept tested and numerically qualified until the
decision is taken, which doubles part of the estimator test and replay load.

Acceptance and enforcement
--------------------------

* Every estimator test and replay that depends on the convention runs for
  both, or states why one is enough.
* The descriptor hash differs between the two conventions and is pinned in
  ``tests/Estimation/test_Configuration.cpp``.
* The decision amendment cites a replay table for both conventions on the
  rocket case at default tuning before any tuning change.

Related documents
-----------------

* :doc:`../sensor_fusion`, section "Error convention"
