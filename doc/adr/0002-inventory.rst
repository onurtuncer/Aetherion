.. SPDX-License-Identifier: MIT
.. License-Filename: LICENSE
.. _adr-0002-inventory:

ADR-0002 inventory: frame and unit contracts
============================================

Inventory required by :ref:`adr-0002`. It records what the code does at
2026-12-13 (version 0.20.0); it is not a claim of compliance. Each row names
the contract, where it is implemented and which test pins it. Findings are
listed separately so that follow-up work can be sized.

Canonical conversion functions
------------------------------

All in ``Aetherion/Coordinate/`` (header-only templates, scalar generic, except
``ECEFToGeodeticWGS84`` which is explicitly specialised for ``double`` in
``src/Coordinate/ECEFtoGeodetic.cpp``). Vectors are ``std::array`` triples,
matrices row-major, quaternions ``[w, x, y, z]`` rotating body into ECI.

.. list-table::
   :header-rows: 1
   :widths: 24 30 46

   * - Function
     - Contract
     - Pinned by
   * - ``GeodeticToECEF(lat, lon, h)``
     - Geodetic latitude, longitude [rad], ellipsoidal height [m] to ECEF
       position [m] (WGS-84, constants from ``Environment/WGS84.h``)
     - ``test_GeodeticToECEF``, ``test_FrameConventions`` (wrapping, poles)
   * - ``ECEFToGeodeticWGS84(r, lat, lon, h)``
     - Inverse; longitude returned in (-pi, pi]; undefined longitude on the
       poles (any finite value)
     - ``test_FrameConventions`` round trip, date line and poles
   * - ``ECEFToECI(v, theta)``, ``ECIToECEF(v, theta)``
     - Rotation of components about Z by the Earth Rotation Angle theta [rad].
       Free-vector operation: no origin term, **no transport term**
     - ``test_ECEFtoECI``, ``test_FrameConventions`` (composition, inverse,
       norm)
   * - ``NEDToECEF(v, lat, lon)``, ``ECEFToNED(v, lat, lon)``
     - Rotation of components between local NED and ECEF at the geodetic
       latitude and longitude; N x E = D
     - ``test_FrameConventions`` (reference basis, right handedness)
   * - ``ECIToNED(v, lat, lon, theta)``
     - ``ECEFToNED(ECIToECEF(v))``; the transpose of ``R_IN``
     - ``test_ECItoNED``, ``test_FrameConventions``
   * - ``NEDToInertialRotationMatrix(lat, lon, theta)``
     - ``R_IN``: columns are N, E, D expressed in ECI; ``v_eci = R_IN v_ned``
     - ``test_FrameConventions`` (columns, det +1, composition ``R3 R_EN``)
   * - ``InertialVelocityFromECEFRelative``, ``ECEFRelativeVelocityFromInertial``,
       ``EarthSurfaceVelocity``, ``EarthRotationVector``
     - ``Coordinate/RotatingEarth.h``. Velocity across the rotating Earth:
       ``v_I = R_IE v_E + omega_E x r_I`` and ``v_E = R_EI v_I - omega_E x r_E``;
       scalar generic
     - ``test_RotatingEarth`` (finite-difference reference, inverse, 465 m/s at
       the equator), ``test_FrameConventions``
   * - ``MotionTransformMatrix``, ``ForceTransformMatrix``, ``TransformMotion``,
       ``TransformForce``, ``ShiftWrenchToNewPoint``
     - Spatial twist ``[omega; v]`` and wrench ``[M; F]``. The translation ``r``
       is the position of the **source** origin relative to the **target** origin
       in target axes; twist and wrench must be moved together for power to be
       invariant
     - ``test_Transform``, ``test_Power``, ``test_PointShift`` (rigid-body
       rules, composition, power invariance, exact mismatch if only one moves)
   * - ``EstimationState::retract`` / ``error`` and ``SE23::Adjoint``
     - Right- and left-invariant error charts, ``xi_R = Ad_X xi_L`` exactly;
       a covariance moves as ``J P J^T`` with ``J = diag(Ad_X, I)``
     - ``test_ChartTransform`` (finite-difference Jacobian, sigma-point
       covariance, negative controls)
   * - ``Estimation/Charts.h`` (measurement Jacobians, innovations, ``P``, ``R``)
     - Declared frames of every block's error and every measurement's
       innovation per convention (right: LCI, left: body); exact maps
       ``errorMap`` / ``innovationMap`` between conventions. Not hashed
     - ``test_JacobianCharts`` (models' own ``H``, ``z``, ``R`` in one convention
       equal the declared conversion of the other; chart-independent NIS;
       wrong maps detected; hash unchanged)
   * - ``MakeLaunchStateECI(...)``
     - Position in ECI, body-forward direction and body-to-ECI quaternion;
       body axes x forward, y right, z down; roll 0 gives z down
     - ``test_InitialStateCalculations``, ``test_FrameConventions``
       (columns of ``R(q_EB)`` are the body axes in ECI)
   * - ``BodyQuaternionInNED(q_EB, ...)``, ``InvertLaunchStateToLocalNED``
     - Body attitude relative to local NED; q and -q give the same rotation
     - ``test_inertial_to_local``, ``test_RandomRoundTripConversion``,
       ``test_FrameConventions``
   * - ``detail::QuaternionToRotationMatrix``, ``detail::RotationMatrixToQuaternion``
     - Coefficient order [w, x, y, z]; the matrix is independent of the sign of
       q; the reverse returns q or -q
     - ``test_Math``, ``test_FrameConventions``

Constants
---------

* ``Environment::WGS84::kRotationRate_rad_s = 7.2921150e-5`` is the single
  authoritative Earth rotation rate. ``test_FrameConventions`` pins its value.
* ERA is modelled linearly, ``theta(t) = theta0 + omega_E t``, in
  ``BuildInitialState.h`` and in the vehicle simulators. No sidereal-time or
  UT1 model exists; the epoch is the simulation start time.

Unit boundaries
---------------

Internal state is SI. The places where other units are converted, each once:

.. list-table::
   :header-rows: 1
   :widths: 30 30 40

   * - Boundary
     - External unit
     - Conversion
   * - Run configuration (``cfg.pose``)
     - degrees (latitude, longitude, azimuth, zenith, roll)
     - ``RigidBody/BuildInitialState.h`` (``deg2rad``)
   * - F-16 plant FMU parameters
     - feet, ft/s (trim speed and altitude, CG offset)
     - ``src/FMU/F16Plant/F16PlantFMU.cpp``; outputs are SI and radians
   * - TwoStageRocket FMU
     - degrees at the parameter boundary, SI outputs
     - ``src/FMU/TwoStageRocket/TwoStageRocketFMU.cpp``
   * - F-16 autopilot FMU
     - degrees at the interface
     - ``src/FMU/F16Autopilot/F16AutopilotFMU.cpp`` (``kDeg2Rad``)
   * - Hemerion co-simulation logs (``Estimation/Replay/Logs.h``)
     - degrees (latitude, longitude), metres, m/s, rad/s, Pa
     - converted when the replay builds measurements (``Replay.h``)
   * - Trim solvers
     - degrees (``kDegRad`` constants in ``TrimSolver.h``, ``TrimBodyRates.h``,
       ``TrimWeight.h``)
     - converted inside those headers
   * - DAVE-ML tables
     - as declared by the file (imperial for the NASA F-16)
     - ``Serialization/DAVEML/DAVEMLReader.cpp``

Findings
--------

These are observations, not changes. None alters behaviour and none has been
fixed in this record.

1. **Velocity transport (resolved).** ``ECEFToECI`` rotates
   components only, as ADR-0002 requires of a free-vector operation, and the
   rotating-frame term ``omega_E x r`` used to be written by hand at ten
   ``omega_E`` constructions in six files. ``Coordinate/RotatingEarth.h`` is now
   the single implementation, used by ``BuildInitialState.h``,
   ``MakeSnapshot1.h``, ``MakeSnapshot2.h``, ``AirRelative.h``,
   ``AeroPolicies.h`` and ``Examples/F16AltitudeChange``. The existing
   dynamics and replay regressions are unchanged by the substitution; the new
   functions are checked against a finite-difference derivative of position.
   One remaining use of ``omega_E`` is the body-rate term in
   ``BuildInitialState.h`` (a rotation rate, not a velocity transport).
2. **Earth-rate literals (resolved).** ``7.2921150e-5`` was repeated in seven
   example simulator headers and eight example programs; all now use
   ``Environment::WGS84::kRotationRate_rad_s``. The one remaining literal is
   deliberate: ``tests/FlightDynamics/test_BuildInitialStateVector.cpp`` and
   ``test_FrameConventions.cpp`` keep an independent copy as the oracle that
   pins the library constant. ``tools/architecture/check_constants.py`` (run in the
   Architecture workflow, with negative controls) now fails if the literal
   reappears in non-test sources.
3. **A stale duplicate of the conversion header sits under ``tests/``.**
   ``tests/Coordinate/test_ECEFtoGeodetic.cpp`` is not a test: it is a
   ``#pragma once`` copy of conversion code (``ECIToECEF``, geodetic
   conversion) and is not listed in any CMake target. It duplicates
   formulas that live in ``Aetherion/Coordinate/``. Removing it is a separate,
   behaviour-neutral change for the maintainer to decide.
4. **Frame labels live in comments, not types.** ``Vec3`` is
   ``std::array<Scalar, 3>`` for every frame, so the frame of a velocity or
   rate is documented in the function comment only (for example ``Snapshot1``
   fields and the FMU ``out.*`` descriptions). ADR-0002 allows this ("introduce
   frame-aware types incrementally"); the ``Snapshot`` types and the FMU
   output descriptions are the interfaces where an unlabeled
   inertial-versus-ECEF-relative velocity is most likely to be misread.
5. **No epoch model.** All Earth-fixed to inertial conversions take the angle
   theta directly; the time scale and epoch it comes from are not part of any
   signature.

6. **Documentation of the transform translation was backwards (fixed).**
   The comments on ``MotionTransformMatrix``, ``ForceTransformMatrix``,
   ``TransformMotion`` and ``TransformForce`` described ``r`` as running from the
   source origin to the target origin. The code does the opposite, and
   agrees with ``ShiftWrenchToNewPoint``: ``r = O_source - O_target``. The comments now say so, and
   ``test_PointShift`` pins it against the rigid-body point-velocity and
   moment-shift rules. No numerical behaviour changed.

Not yet covered by this inventory
---------------------------------

* The source and target coordinates of the *generated* estimator code carry no
  chart comment: emitting one would change the generated text that Hemerion
  verifies byte for byte, so it is a separate decision.
* The MSVC leg of the acceptance criteria ("existing dynamics and estimation
  regressions on GCC and MSVC").
