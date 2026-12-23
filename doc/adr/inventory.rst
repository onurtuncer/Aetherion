.. SPDX-License-Identifier: MIT

ADR inventories (P0 baseline)
=============================

:Baseline commit: e849a5a619cfca094f815e509a41cf103f0c1ad4 (Math paths superseded by the extraction PR)
:Date: 2026-12-09
:Scope: P0 inventories for ADR-0001, ADR-0002 and ADR-0003
:Status: Partial. Include-graph inventory and boundary check exist, and CMake
         link directions are enforced at configure time with negative controls
         (``tools/architecture/test_link_guards.py``); the full
         frame/unit/epoch register and independent dexp verification do not.
         The recorded snapshot was regenerated after the generator moved to
         ``tools/estimator_codegen``, which is now scanned and enforced.

These are inventories, not conformance claims. Classification of source files
into components is provisional: it follows paths, not a reviewed extraction
plan, and Simulation/Examples are placed in an "Application" layer that
ADR-0001 does not define.

Include-boundary inventory (ADR-0001)
-------------------------------------

Run from the repository root::

   python3 tools/architecture/check_dependencies.py --inventory dependency_inventory.json
   python3 tools/architecture/test_check_dependencies.py

Component rules and the allowed DAG are in tools/architecture/components.json.
The recorded snapshot is doc/adr/data/dependency_inventory.json. It lists the
files per component, aggregated component edges, forbidden file edges, external
dependencies and CMake link edges. Only
``public`` (Aetherion/) and ``src`` sources are enforced; test edges are
inventoried but not enforced.

At the baseline the scan covers 321 C++ files and 1131 include edges
(comments stripped, vendor excluded). No Math-to-Environment/Dynamics/Estimation
edge and no Estimation-to-Dynamics edge occurs under this classification. Seven
include edges left the ADR-0001 graph at that baseline; they are resolved and
tools/architecture/baseline_violations.json is empty:

* Aetherion/Aetherion.h includes Simulation/Application.h and
  Simulation/EntryPoint.h. The aggregate is the legacy client umbrella over those
  entry-point headers, so the graph now lets Aggregate depend on Application;
  nothing may include the aggregate.
* The F-16 and two-stage-rocket plant FMUs included vehicle-model headers that
  sat under Simulation/ and Examples/. They include only Math, Environment and
  Dynamics headers, so they moved into the Dynamics component: Snapshot1/2,
  MakeSnapshot1/2 and BodySpecificForce to ``Aetherion/FlightDynamics/Observation/``,
  F16Types to ``Aetherion/FlightDynamics/Policies/F16/``, and the rocket simulator,
  stage model and aero policy to ``Aetherion/FlightDynamics/TwoStageRocket/``, with
  ``RocketStageModel.cpp`` and the simulator instantiation compiled into
  ``Aetherion::Dynamics`` (``src/FlightDynamics/TwoStageRocket``). Forwarding
  headers remain at every old path, so client code keeps compiling; the C++
  namespaces are unchanged. The checker also fails if a plant FMU's CMake file
  compiles a source from ``src/Examples`` or ``src/Simulation``.

The check fails on a new forbidden edge, on a baseline entry that disappeared
(remove it so the debt only shrinks), on an unclassified source file, on an
unresolved ``Aetherion/`` include and on a cycle in the declared component graph.
The fixtures under tools/architecture/fixtures (Math including Dynamics, a
component including the aggregate header) are the negative controls.

Not covered by the include checker: file-level include cycles. CMake link
directions are asserted at configure time instead (``cmake/AetherionComponents.cmake``).

Exp differential (dexp) caller register (ADR-0003)
--------------------------------------------------

ADR-0003 defines ``J_l`` and ``J_r`` explicitly. The names below are legacy.
"Documented meaning" is what the code comment states. The mapping to the ADR
definitions and the independent two-sided tests are in :doc:`0003-inventory`.

.. list-table::
   :header-rows: 1
   :widths: 30 34 36

   * - Symbol and location
     - Documented meaning
     - Callers
   * - ``SO3::LeftJacobian``, ``SO3::LeftJacobianInverse``
       (ODE/RKMK/Lie/SO3.h:72-121)
     - ``J_l(w)``, closed form with CondExp small-angle branch
     - ``SE3.inl:58``, ``Math/SE23.h:76,86``; tests/ODE/test_SO3.cpp:118-154,
       tests/Estimation/test_ProcessModel.cpp:107
   * - ``SE3::dexp_inv(x)`` (Lie/SE3.h:102, SE3.inl:64)
     - Inverse of the exponential differential at ``x``
     - ``SE3::dexp_inv(x,y)`` (SE3.h:108); Core/Concepts.h:138;
       StageResidualRadauIIASE3.h:105; tests/ODE/test_SE3.cpp:226-246
   * - ``SE3::dexp_inv_left(x)`` (Lie/SE3.h:124)
     - ``dexp_inv(-x)``, left-trivialised velocity
     - ExplicitRK4_RKMK_ProductSE3.h:87,96,105; StageResidualRadauIIASE3.h:126
   * - ``detail::se3_dexp_inv`` and ``se3_dexp_inv_left``
       (Core/StageResidualRadauIIASE3.h:101-128)
     - Duck-typed lookup of ``dexp_inv``, ``dexpInv``, ``left_jacobian_inv``,
       ``LeftJacobianInv``
     - StageResidualRadauIIASE3.h:226; StageResidualIRKProductSE3.h:167
   * - Test-local references (test_SE3.cpp:66,88; test_Scalar.cpp:86)
     - Integral and series definitions of ``J_l`` and ``dexp``
     - Used as independent references for SO(3) and the small-x SE(3) case only

Observations to resolve under ADR-0003:

* Two spellings of the left-trivialised inverse exist (``dexp_inv(-x)`` and
  ``dexp_inv_left(x)``). The Radau residual probes four names for the same
  operation; the extra names are not defined anywhere in the tree.
* In the tests inspected for this register, only the SO(3) block and a small-x
  SE(3) series are checked against an independent reference. The SE(3) translational block and both sides of any
  documented branch threshold are not.
* ``SE23.h`` uses ``J_l`` on velocity and position blocks; the SE_2(3)
  translational Jacobian blocks are listed as lacking independent two-sided
  differential tests in :doc:`evidence`; this inventory did not re-verify that.

Frame, unit and epoch register (ADR-0002), Coordinate and Environment only
---------------------------------------------------------------------------

Taken from header documentation at the baseline commit. Estimation, Serialization
and FMI boundaries are not yet inventoried.

.. list-table::
   :header-rows: 1
   :widths: 26 36 38

   * - Interface
     - Declared frames, units, time
     - Gap against ADR-0002
   * - ``ECIToECEF``, ``ECEFToECI``
       (Coordinate/InertialToLocal.h:27, LocalToInertial.h:135)
     - Position/free vector, R3(+/-theta); theta is Earth Rotation Angle [rad]
     - Free-vector rotation only: no transport term for velocity; the epoch and
       time model behind theta is supplied by the caller and not recorded here
   * - ``ECEFToGeodeticWGS84``, ``GeodeticToECEF``
       (InertialToLocal.h:53, LocalToInertial.h:26)
     - WGS-84, geodetic latitude, ellipsoidal height [m], angles [rad]
     - Pole and longitude-wrap behaviour not documented. Resolved: longitude
       wrap and the poles are pinned by ``test_FrameConventions``; a point
       exactly on the polar axis used to return a NaN latitude and height
       (``h = p / cos(lat) - N`` divided by ``cos(lat)`` of about 6e-17) and now
       returns the true latitude and height; the domain (any point but the
       Earth's centre) is in the header
   * - ``ECEFToNED``, ``ECIToNED``, ``NEDToECEF``
       (InertialToLocal.h:69,103, LocalToInertial.h:97)
     - Free-vector DCM at the NED origin (lat, lon [rad])
     - Origin-dependent; velocity relative to the rotating Earth is not distinguished
   * - ``Quat<Scalar>`` (Coordinate/Math.h:22)
     - [w, x, y, z], body to ECI
     - Ordering fixed by comment only; serialization boundaries not audited
   * - ``QuaternionToAzZenRollNED`` (QuaternionToLocalNED.h:47)
     - Body to inertial and NED to inertial quaternions; angles [rad]
     - Body-axes reference point not declared
   * - ``CentralGravity``, ``J2`` (Environment/Gravity.h:34,72)
     - Input named ``r_W`` but documented as ECI position [m]; output [m/s^2]
     - W and I were used interchangeably (ADR-0002 requires W != I unless aligned).
       Resolved: the parameter is now ``r_geo`` and the contract is stated as
       any Earth-centred axes, output in the same axes, with ``J2`` also
       requiring the third axis along the polar axis (true of I and E, not of
       NED, LCI or an unaligned W). Names and comments only; no code change.
   * - ``GeometricAltitude_m`` (GeometricAltitude.h:66)
     - ECI position [m] to height above the WGS-84 ellipsoid [m]
     - Name says geometric altitude; ellipsoidal vs geopotential not stated in name
   * - ``US1976Atmosphere`` (Atmosphere.h:145,244)
     - Altitude [m] to T [K], p [Pa], rho [kg/m^3], a [m/s]
     - Geopotential vs geometric altitude input to be confirmed per caller
   * - Wind models (Environment/WindModels.h)
     - Config structs in NED [m/s]; models return ECI wind [m/s]
     - Epoch and time-base handling inside the wind models not audited
