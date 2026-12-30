.. SPDX-License-Identifier: MIT
.. _adr-0002:

ADR-0002: Reference frames, units and conventions
=================================================

:Status: Accepted, partly implemented (see :doc:`evidence`)
:Date: 2026-12-08
:Depends on: :ref:`adr-0001`

Context
-------

Dynamics, estimation, coordinate transformations and FMI interchange share
physical quantities but not necessarily their coordinate representations.
The existing notation distinguishes W, I (ECI), E (ECEF), body B and local
frames; the estimator uses a launch-centred inertial frame (LCI).
An unlabeled velocity can mean inertial velocity or velocity relative to
the rotating Earth, even when both are expressed in the same axes.

Decision
--------

* Use SI internally: metres, seconds, kilograms, radians, pascals and
  derived units. Convert legacy or external units exactly once at a named
  boundary. Do not silently reinterpret input; document units in schemas,
  public signatures or parameter descriptions.
* All physical frames are right handed. NED means north, east, down.
  Body axes and reference points must be declared by the model; aerospace
  forward/right/down is the default where applicable.
* R_AB maps components in B into A, so R_AC = R_AB R_BC. A position
  transformation includes origin translation; a free vector does not.
  R_BA is the transpose of R_AB. Document quaternion coefficient ordering
  at every serialization boundary, multiplication order, and the
  equivalence of q and -q. Do not infer ordering from Eigen storage.
* W denotes the chosen inertial world frame; I denotes Earth-centred
  inertial, E Earth-fixed. Do not identify W and I unless their origins,
  axes and epoch are explicitly aligned. LCI is inertially fixed after
  initialization; it is not a continuously rotating local NED frame.
* Express the frame, origin, reference point, relative-motion definition
  and time/epoch of every position, velocity, angular velocity, wrench,
  inertia and covariance. Distinguish geodetic from geocentric latitude
  and ellipsoidal from orthometric or pressure altitude.
* ECEF/ECI conversions use the declared Earth rotation and time model.
  Velocity conversion includes the transport term (omega cross r) when
  changing relative motion; merely rotating components is a different
  operation. Use the same epoch for related quantities. Do not silently
  substitute reception time for measurement time.
* Spatial twists use angular then linear components; wrenches use moment
  then force. Their reference point and frame must match for power
  pairing. A wrench shifted to another origin requires its moment shift.
* Covariances and Jacobians declare both source and target coordinates,
  including the error chart; transform covariance as J P J^T.

Prefer existing canonical conversion functions over local copies.
Introduce frame- or unit-aware types incrementally where they remove
ambiguity without sacrificing scalar genericity. This ADR does not
mandate a new units library or invalidate existing documented APIs.

Alternatives and consequences
-----------------------------

Untyped vectors with informal conventions are easy to write but invite
silent frame and unit errors. Mandating a new strong-type system everywhere
would be disruptive. Explicit contracts plus targeted typed boundaries
preserve compatibility while making ambiguities reviewable.

Acceptance and enforcement
--------------------------

* Inventory public frame/units contracts and external schemas, including
  FMI and reference data, with links to their conversion implementation.
* Test identity, inverse and composition, known basis-vector rotations,
  quaternion sign equivalence and round trips; include poles, longitude
  wrapping and declared domains of coordinate conversions.
* Verify rotating-frame velocity against an independent reference,
  including a stationary Earth-fixed point; test epoch and origin changes.
* Verify spatial power invariance under compatible twist/wrench changes
  and covariance transformation against finite perturbations.
* Run existing dynamics and estimation regressions on GCC and MSVC;
  record any numerical changes separately. Review rejects unlabeled new
  frame-sensitive interfaces and duplicated conversion formulas.

Evidence: existing :doc:`../frames_notation`, :doc:`../unified_notation`
and :doc:`../sensor_fusion` describe baseline conventions. The first
inventory of frame and unit contracts is :doc:`0002-inventory`, with its
findings; ``tests/Coordinate/test_FrameConventions.cpp`` pins composition,
inverse, right handedness, quaternion sign equivalence, longitude wrapping,
the poles and rotating-Earth velocity against independent references.
The canonical velocity-transport functions are ``Coordinate/RotatingEarth.h``.
The Earth-rate literals in examples now use the WGS-84 constant.
Chart-change covariance (``test_ChartTransform``) and spatial power under point shifts
(``test_PointShift``) are checked against finite perturbations. Source and target coordinates of
the measurement Jacobians are declared in ``Estimation/Charts.h`` and checked against the
models (``test_JacobianCharts``). The MSVC regressions are pending. This is a decision, not a claim of
project-wide compliance.
