.. ------------------------------------------------------------------------------
.. Project: Aetherion
.. Copyright (c) 2025-2026, Onur Tuncer, PhD, Istanbul Technical University
..
.. SPDX-License-Identifier: MIT
.. License-Filename: LICENSE
.. ------------------------------------------------------------------------------

.. _daveml:

DAVE-ML Models
==============

Overview
--------

**DAVE-ML** (Dynamic Aerospace Vehicle Exchange Markup Language) is an
XML-based standard for encoding aerodynamic databases, flight-dynamics
models, and control-system definitions in a tool-neutral, human-readable
format. It is governed by AIAA Standard S-119 and uses
**MathML 2.0 Content** markup to express both lookup-table interpolation
and arbitrary algebraic calculations, while embedding self-contained
check-cases that allow any compliant reader to validate its implementation
against the original data source.

A DAVE-ML file (``.dml``) contains four principal element types:

- ``<variableDef>`` — declares every scalar quantity (constant, input,
  output, or intermediate calculated variable) with its identifier,
  units, description, and optional ``initialValue`` or MathML body.
- ``<breakpointDef>`` — defines a sorted vector of independent-variable
  breakpoints used to index gridded tables.
- ``<griddedTableDef>`` — stores a row-major, multi-dimensional lookup
  table and references the ``<breakpointDef>`` entries that span each
  axis.
- ``<functionDef>`` — binds a ``<griddedTableDef>`` to a set of input
  ``<variableDef>`` identifiers, making the table callable by name in
  MathML expressions.

The Aetherion project uses DAVE-ML exclusively to encode the **F-16
Fighting Falcon** aerodynamic, propulsion, inertia, and control-law data
that originated in Stevens & Lewis [SL03]_ and were adapted by Morelli
for NASA TM-2003-212145 [Mo03]_.

Aetherion supports a subset of DAVE-ML 2.0, not the whole standard. The subset
is versioned and listed in :ref:`daveml_profile`.


C++ Architecture
----------------

The DAVE-ML subsystem lives under ``Aetherion/Serialization/DAVEML/`` and
is in two CMake components:

.. list-table::
   :header-rows: 1
   :widths: 26 74

   * - Component
     - Contents
   * - ``Aetherion::DAVEML``
     - The engine, for any file: ``DAVEMLModel`` (:ref:`daveml_model`),
       ``DAVEMLReader``, ``ValidateDAVEML`` (:ref:`daveml_profile`) and
       ``RunDAVEMLChecks`` (:ref:`daveml_check_cases`). It needs ``Aetherion::Math``
       and knows no vehicle.
   * - ``Aetherion::Dynamics``
     - The F-16 models on that engine, ``DAVEMLAeroModel``, ``DAVEMLPropModel`` and
       ``DAVEMLControlModel``, and ``LoadInertiaFromDAVEML``.

.. _daveml_reader:

DAVEMLReader
~~~~~~~~~~~~

A **lightweight, zero-dependency XML reader** for ``.dml`` files that
contain only ``<variableDef>`` elements: constants, inputs and MathML
calculations. A file with tables is rejected.

*Supported MathML operators:* those of :ref:`daveml_aero`.

*Typical use:* loading inertial properties from ``F16_inertia.dml``.

.. code-block:: cpp

   #include "Aetherion/Serialization/DAVEML/DAVEMLReader.h"

   DAVEMLReader r("data/F16_S119_source/F16_inertia.dml");

   double Ixx = r.getValueSI("XIXX");      // kg·m²
   double mass = r.getValueSI("XMASS");    // kg

   // Re-evaluate calculated outputs at a new input value.
   r.setInput("CG_PCT_MAC", 30.0);
   double dx = r.getValue("DXCG");         // ft (native units)

Key methods:

.. list-table::
   :header-rows: 1
   :widths: 40 60

   * - Method
     - Description
   * - ``getValue(varID)``
     - Return the variable's value in its native (file) units. Throws if the
       file gives it none and it has not been set.
   * - ``getValueSI(varID)``
     - Return the value after converting to SI
       by the table below. Throws for a unit that is not in it.
   * - ``getValueIn(varID, units)``
     - Return the value converted to ``units``. Throws if the dimensions
       differ.
   * - ``setInput(varID, value)``
     - Override an input variable and re-evaluate all downstream
       calculated variables that depend on it. Throws if the file does not
       declare it.
   * - ``hasVar(varID)``
     - Return ``true`` if the identifier is present in the file.

Units known to ``getValueSI`` and ``getValueIn``:

.. list-table::
   :header-rows: 1
   :widths: 20 20 60

   * - DAVE-ML units
     - SI units
     - Factor
   * - ``slug``
     - kg
     - 14.593 902 937
   * - ``slugft2``, ``slug*ft^2``, ``slug-ft2``
     - kg·m²
     - 1.355 817 948
   * - ``ft``, ``ft2``
     - m, m²
     - 0.304 8, 0.304 8²
   * - ``ft_s``, ``nmi_h``
     - m/s
     - 0.304 8, 1852/3600
   * - ``lbf``
     - N
     - 4.448 221 615
   * - ``ftlbf``
     - N·m
     - 1.355 817 948
   * - ``deg``, ``deg_s``
     - rad, rad/s
     - π/180
   * - ``pct``
     - (dimensionless)
     - 0.01
   * - ``nd``, ``frac``, ``rad``, ``rad_s``, ``sec``, ``m``, ``m2``, ``m_s``,
       ``kg``, ``kgm2``, ``kg_s``, ``N``, ``Nm``
     - the same
     - 1


.. _daveml_aero:

DAVEMLAeroModel
~~~~~~~~~~~~~~~

The F-16 aerodynamic model: a ``DAVEMLModel`` (:ref:`daveml_model`) with the
inputs, coefficients and reference geometry of ``F16_aero.dml``.

.. _daveml_model:

DAVEMLModel
~~~~~~~~~~~

The **evaluator for any** ``.dml`` file of the import profile: breakpoint tables,
gridded N-D linear interpolation, piecewise branching and full MathML arithmetic,
in ``double`` and ``CppAD::AD<double>``. The aerodynamic, propulsion and
control-law models share it. It is read-only after construction, so any number of
threads can use one model.

*Supported MathML operators* (full set):

.. list-table::
   :header-rows: 1
   :widths: 30 70

   * - Operator(s)
     - Notes
   * - ``<times>``, ``<plus>``, ``<minus>``, ``<divide>``, ``<power>``
     - Standard arithmetic; ``<minus>`` with one operand is unary negation.
   * - ``<abs>``
     - Absolute value.
   * - ``<sqrt>``
     - Square root; equivalent to ``<power>`` with exponent 0.5 but
       more readable and handled as a dedicated case.
   * - ``<cos>``, ``<sin>``, ``<tan>``
     - Trigonometric functions (argument in radians).
   * - ``<csymbol definitionURL="…">atan2</csymbol>``
     - DAVE-ML named function ``atan2(y, x)`` via ``<csymbol>``
       encoding.  Required by ``F16_gnc.dml`` for circumnavigator
       bearing calculations.
   * - ``<lt>``, ``<gt>``, ``<leq>``, ``<geq>``, ``<eq>``
     - Comparison operators; each returns 1.0 (true) or 0.0 (false).
       The comparison is made on ``S``: for the AD path CppAD evaluates
       it on the current values and records it on the tape, so a later
       evaluation on the other side is reported by
       ``compare_change_number()`` (see *CppAD strategy* below).
   * - ``<piecewise>`` / ``<piece>`` / ``<otherwise>``
     - Conditional selection; first matching ``<piece>`` is evaluated.
       Inner ``<piecewise>`` blocks are supported (required by the
       :math:`\pm 180°` track-angle wrap in ``F16_gnc.dml``).

*Output clamping.* ``<variableDef>`` elements that carry
``minValue`` and/or ``maxValue`` XML attributes have their computed
result clamped to the declared range immediately after evaluation.
For ``S = double`` the clamp uses ``std::clamp``; for
``S = CppAD::AD<double>`` it is realised through
``CppAD::CondExpLt`` / ``CondExpGt`` so the tape remains smooth.
This is required by ``F16_control.dml``, where several variables
(e.g. ``deltaThetaCmd``, ``totLongStk``, ``totThrottle``) carry
explicit saturation limits.

*Evaluation order* is established once at construction time using
**Kahn's topological sort** of the variable dependency graph, ensuring
each calculated output is evaluated after all its inputs are ready. Ties
follow the order of declaration. The file is lowered to indexed operations when it
is loaded, so evaluation reads no XML and looks up no name (:ref:`adr-0015`).

*CppAD strategy* — the class is templated on a scalar type ``S``.  A
tape records one region of the model: the ``<piece>`` taken by every
``<piecewise>`` and the segment of every table the inputs fell in when
it was recorded.  Every decision that selects that region is a
comparison made on ``S``, which CppAD records, so ``ADFun::Forward(0, x)``
at an ``x`` in another region reports it through
``compare_change_number()`` (change tracking is off by default on an
``ADFun``; the holder calls ``compare_change_count(1)``), and the holder
re-records the tape at ``x``.  The Newton evaluators in
``ODE/RKMK/Core/Newton.h`` do exactly that.  Until v0.17.2 the branch
operands were reduced to ``double`` with ``CppAD::Value()``, which recorded
nothing: a tape kept across a breakpoint or a piecewise boundary silently
evaluated the other region's expression, and an implicit step could report
convergence on it (pre-DOI audit finding F01).  Arithmetic inside the
selected region is carried out in ``S``, so first derivatives are exact
inside a segment; at a boundary they are one-sided.  The kept tape's
arithmetic is the old region's and need not be defined at the new ``x``
(``sqrt(-x)`` recorded for ``x < 0`` and evaluated at ``x > 0``), so the
evaluators run that first pass with CppAD's NaN check off; if a
comparison changed, the result is discarded and the re-recorded tape is
evaluated with the check as configured, and if none changed the tape is
evaluated again with the check on, so a genuine invalid operation is
still reported exactly as before.  (Until v0.17.4 a build without
``NDEBUG`` aborted on the stale tape before the branch change could be
seen; Release builds were unaffected -- second audit, N08.)

*Generic access* via ``evaluateRaw``: accepts and returns a
``std::unordered_map<std::string, S>`` keyed by DAVE-ML variable
identifiers, making it usable for any DML file without needing a
typed wrapper.

.. code-block:: cpp

   #include "Aetherion/Serialization/DAVEML/DAVEMLAeroModel.h"

   DAVEMLAeroModel model("data/F16_S119_source/F16_aero.dml");

   DAVEMLAeroModel::Inputs<double> in;
   in.vt_fps    = 300.0;   // ft/s
   in.alpha_deg =   5.0;   // deg
   in.beta_deg  =   0.0;
   in.p_rps = in.q_rps = in.r_rps = 0.0;
   in.el_deg = in.ail_deg = in.rdr_deg = 0.0;

   auto out = model.evaluate(in);
   // out.cx, out.cy, out.cz, out.cl, out.cm, out.cn

   // AD path — identical call, different scalar type:
   DAVEMLAeroModel::Inputs<CppAD::AD<double>> in_ad;
   // ... fill in_ad ...
   auto out_ad = model.evaluate(in_ad);

*An adapter with ports of its own* binds them once and then exchanges values by
position. This is what the wrappers below do, and much faster than a map:

.. code-block:: cpp

   constexpr std::array inputs{DAVEMLPort{"PWR", "pct"}, DAVEMLPort{"ALT", "ft"},
                               DAVEMLPort{"RMACH", "nd"}};
   constexpr std::array outputs{DAVEMLPort{"FEX", "lbf"}};

   DAVEMLModel engine("data/F16_S119_source/F16_prop.dml");
   const auto binding = engine.bind("my adapter", inputs, outputs);

   const std::array<double, 3> x{13.9, 10013.0, 0.52}; // in the order of inputs
   std::array<double, 1> y;
   engine.evaluateBound<double>(binding, x, y);

*Working memory* can be kept between evaluations, which then allocate nothing:

.. code-block:: cpp

   DAVEMLWorkspace<double> workspace;                 // one per thread
   engine.evaluateBound<double>(binding, x, y, workspace);

Each evaluation resets the workspace, so it can go from one model to another. A
``DAVEMLWorkspace<CppAD::AD<double>>`` can outlive a tape, but serves one recording at a
time. The typed ``evaluate()`` of the wrappers takes a workspace as an optional last
argument.

*What a file holds* is listed by ``variables()``, one ``DAVEMLVariable`` for each
declared variable, in the order of evaluation:

.. list-table::
   :header-rows: 1
   :widths: 30 70

   * - Member
     - Meaning
   * - ``varID``, ``name``, ``units``
     - As written in the file. Values are exchanged in these units.
   * - ``role``
     - ``Input``: it has ``<isInput/>``, or nothing in the file gives it a value.
       ``Constant``: its ``initialValue``. ``Calculated``: its ``<calculation>``.
       ``Table``: a ``<function>``.
   * - ``initialValue``
     - Empty if the file gives none.
   * - ``minValue``, ``maxValue``
     - Infinite if the file gives none.
   * - ``hasValue``
     - False if it must be supplied to every evaluation.
   * - ``line``
     - Line of the definition in the file; 0 if unknown.

``planBytes()`` and ``workspace.bytes()`` return the memory of the lowered file and of
the workspace. Expressions of numbers and constants are computed when the file is
loaded.

.. _daveml_prop:

DAVEMLPropModel
~~~~~~~~~~~~~~~

A thin **propulsion wrapper** around :ref:`daveml_aero` for
``F16_prop.dml``. It converts the model's native outputs (lbf, ft·lbf)
to SI (N, N·m) before returning them.

.. code-block:: cpp

   #include "Aetherion/Serialization/DAVEML/DAVEMLPropModel.h"

   DAVEMLPropModel prop("data/F16_S119_source/F16_prop.dml");

   DAVEMLPropModel::Inputs<double> pin;
   pin.pwr_pct = 50.0;   // military (dry) throttle
   pin.alt_ft  =  0.0;   // sea level
   pin.mach    =  0.0;

   auto pout = prop.evaluate(pin);
   // pout.fx_N  — forward thrust force [N]
   // pout.fy_N, pout.fz_N — lateral/normal thrust [N]
   // pout.mx_Nm, pout.my_Nm, pout.mz_Nm — thrust moments [N·m]

   // Scalar convenience helper (double only):
   double T_lbf = prop.thrustX_lbf(50.0, 0.0, 0.0);

Unit conversion constants:

.. list-table::
   :header-rows: 1
   :widths: 25 25 50

   * - Native
     - SI
     - Factor
   * - lbf
     - N
     - 4.448 221 615 260 751
   * - ft·lbf
     - N·m
     - 1.355 817 948 329 279

.. _daveml_control_model:

DAVEMLControlModel
~~~~~~~~~~~~~~~~~~

A **double-only wrapper** around :ref:`daveml_model` ``evaluateBound()``
that provides a typed interface for ``.dml`` files defining flight
control or GNC laws — specifically ``F16_control.dml`` and
``F16_gnc.dml``.

Unlike ``DAVEMLAeroModel``, the control model is never placed on a
CppAD differentiation tape: control surface commands are computed in
plain ``double`` once per integration step (zero-order hold) and then
applied to the vector-field policies before the ODE stepper runs.

.. code-block:: cpp

   #include "Aetherion/Serialization/DAVEML/DAVEMLControlModel.h"

   DAVEMLControlModel ctrl("data/F16_S119_source/F16_control.dml");

   DAVEMLControlModel::Inputs in;
   // Mode flags
   in.sasOn = 1.0;   in.apOn = 1.0;
   // Autopilot commands
   in.altCmd_ft       = 10113.0;   // commanded altitude [ft]
   in.keasCmd_kt      = 287.81;    // commanded EAS [kt]
   in.baseChiCmd_deg  =  45.0;     // commanded course [deg]
   // Sensor feedbacks
   in.altMsl_ft  = 10013.0;
   in.Vequiv_kt  = 287.98;
   in.alpha_deg  =  2.65;
   in.theta_deg  =  2.65;
   in.phi_deg    = -0.17;
   in.qb_rad_s   =  0.0;
   // (remaining fields default to zero)

   DAVEMLControlModel::Outputs out = ctrl.evaluate(in);
   // out.el_deg   — elevator [deg, TED+]
   // out.ail_deg  — aileron  [deg, LWD+]
   // out.rdr_deg  — rudder   [deg, TEL+]
   // out.pwr_pct  — throttle [0–100 %]

The ``Inputs`` struct covers every ``<isInput/>`` variable in both
``F16_control.dml`` and ``F16_gnc.dml``:

.. list-table::
   :header-rows: 1
   :widths: 25 10 65

   * - Field
     - varID
     - Description
   * - ``throttle_frac``
     - ``throttle``
     - Pilot throttle [0, 1]; ignored when ``apOn`` = 1
   * - ``longStk_frac``
     - ``longStk``
     - Pilot longitudinal stick [−1, +1]; ignored when ``apOn`` = 1
   * - ``latStk_frac``
     - ``latStk``
     - Pilot lateral stick [−1, +1]; ignored when ``apOn`` = 1
   * - ``pedal_frac``
     - ``pedal``
     - Pilot rudder pedal [−1, +1]; ignored when ``apOn`` = 1
   * - ``sasOn``
     - ``sasOn``
     - Stability-augmentation engage flag (0/1)
   * - ``apOn``
     - ``apOn``
     - Autopilot engage flag (0/1; forces SAS on)
   * - ``altCmd_ft``
     - ``altCmd``
     - Commanded altitude [ft]
   * - ``keasCmd_kt``
     - ``keasCmd``
     - Commanded equivalent airspeed [kt]
   * - ``baseChiCmd_deg``
     - ``baseChiCmd``
     - Commanded ground-track course [deg]
   * - ``latOffset_ft``
     - ``latOffset``
     - Lateral offset from course [ft, +right]
   * - ``altMsl_ft``
     - ``altMsl``
     - Current altitude MSL [ft]
   * - ``Vequiv_kt``
     - ``Vequiv``
     - Current equivalent airspeed [kt]
   * - ``alpha_deg``
     - ``alpha``
     - Angle of attack [deg]
   * - ``beta_deg``
     - ``beta``
     - Sideslip angle [deg]
   * - ``phi_deg``
     - ``phi``
     - Roll angle [deg]
   * - ``theta_deg``
     - ``theta``
     - Pitch angle [deg]
   * - ``psi_deg``
     - ``psi``
     - Yaw angle [deg]
   * - ``pb_rad_s``
     - ``pb``
     - Body roll rate [rad/s]
   * - ``qb_rad_s``
     - ``qb``
     - Body pitch rate [rad/s]
   * - ``rb_rad_s``
     - ``rb``
     - Body yaw rate [rad/s]
   * - ``throttleTrim``
     - ``throttleTrim``
     - Trim throttle fraction (default 0.139 from DML)
   * - ``longStkTrim``
     - ``longStkTrim``
     - Trim longitudinal stick fraction (default 0.130 from DML)
   * - ``ownshipN_deg``
     - ``ownshipN_deg``
     - Ownship latitude [deg] — ``F16_gnc.dml`` circumnavigator only
   * - ``ownshipE_deg``
     - ``ownshipE_deg``
     - Ownship longitude [deg] — ``F16_gnc.dml`` circumnavigator only
   * - ``circlePoleSW``
     - ``circlePoleSW``
     - Navigation mode selector — ``F16_gnc.dml`` only

.. _load_inertia:

LoadInertiaFromDAVEML
~~~~~~~~~~~~~~~~~~~~~

A convenience **free function** that reads ``F16_inertia.dml`` and
returns a populated ``RigidBody::InertialParameters`` struct with all
values converted to SI.

.. code-block:: cpp

   #include "Aetherion/Serialization/DAVEML/LoadInertiaFromDAVEML.h"

   // Default CG position (35 % MAC):
   auto I = LoadInertiaFromDAVEML(
       "data/F16_S119_source/F16_inertia.dml");

   // Override CG to 30 % MAC (5 % forward of reference):
   auto I_fwd = LoadInertiaFromDAVEML(
       "data/F16_S119_source/F16_inertia.dml",
       {{"CG_PCT_MAC", 30.0}});

The variable-ID-to-struct-member mapping is:

.. list-table::
   :header-rows: 1
   :widths: 15 20 20 45

   * - VarID
     - Field
     - Native units
     - Notes
   * - ``XMASS``
     - ``mass``
     - slug
     - Total aircraft mass
   * - ``XIXX``
     - ``Ixx``
     - slug·ft²
     - Roll moment of inertia
   * - ``XIYY``
     - ``Iyy``
     - slug·ft²
     - Pitch moment of inertia
   * - ``XIZZ``
     - ``Izz``
     - slug·ft²
     - Yaw moment of inertia
   * - ``XIZX``
     - ``Ixz``
     - slug·ft²
     - XZ cross-product of inertia
   * - ``XIXY``
     - ``Ixy``
     - slug·ft²
     - XY cross-product (zero for F-16)
   * - ``XIYZ``
     - ``Iyz``
     - slug·ft²
     - YZ cross-product (zero for F-16)
   * - ``DXCG``
     - ``dx``
     - ft
     - Longitudinal CG offset from moment reference (calculated)
   * - ``DYCG``
     - ``dy``
     - ft
     - Lateral CG offset (zero for F-16)
   * - ``DZCG``
     - ``dz``
     - ft
     - Vertical CG offset (zero for F-16)


.. _daveml_profile:

Import profile
--------------

The profile is the part of DAVE-ML the evaluator implements. Its version is
``kDAVEMLProfileVersion``, currently **1.0**; it changes when the table below
does, and is independent of the revision of any model file.

``ValidateDAVEML(path)`` checks a file against the profile and returns a
``DAVEMLImportReport`` with every violation: element, identifier, offending
value and reason. ``DAVEMLAeroModel``, ``DAVEMLPropModel``,
``DAVEMLControlModel``, ``DAVEMLReader`` and ``LoadInertiaFromDAVEML`` run the
same check when they load a file, and throw ``DAVEMLImportError`` for a
rejected one.

.. list-table:: Elements and attributes
   :header-rows: 1
   :widths: 40 20 40

   * - Construct
     - Support
     - Notes
   * - ``variableDef`` with ``initialValue``, ``minValue``, ``maxValue``,
       ``isInput``, ``calculation``
     - evaluated
     - ``varID`` and ``units`` are required
   * - ``breakpointDef``, ``griddedTableDef``, ``griddedTableRef``
     - evaluated
     - top level or inside ``functionDefn``; at least two strictly increasing
       breakpoints per axis
   * - ``independentVarRef`` with ``min``, ``max``, ``extrapolate``
     - evaluated
     - default ``extrapolate="neither"``
   * - ``interpolate="linear"``
     - evaluated
     - also the default when the attribute is absent
   * - ``interpolate`` = ``discrete``, ``floor``, ``ceiling``,
       ``quadraticSpline``, ``cubicSpline``
     - rejected
     - planned in :ref:`adr-0016`
   * - ``checkData/staticShot``
     - evaluated
     - by ``RunDAVEMLChecks`` only
   * - ``fileHeader``, ``description``, ``provenance``, ``isOutput``,
       ``isStdAIAA``, ``uncertainty``, ``sign``, ``symbol``, ``axisSystem``,
       ``alias``
     - metadata
     - accepted, no effect on values
   * - ``isControl``, ``isDisturbance``, ``isState``, ``isStateDeriv``
     - rejected
     - the evaluator has no control, disturbance or state variables
   * - ``independentVarPts``, ``dependentVarPts``, ``griddedTable``,
       ungridded tables
     - rejected
     -
   * - Any other element or attribute
     - rejected
     - so a misspelt ``initialValue`` is an error

.. list-table:: MathML
   :header-rows: 1
   :widths: 45 15 20 20

   * - Operator
     - Operands
     - Values
     - Derivatives
   * - ``plus``, ``times``
     - 1 or more
     - yes
     - yes
   * - ``minus``
     - 1 or 2
     - yes
     - yes
   * - ``divide``, ``power``, ``csymbol`` ``atan2``
     - 2
     - yes
     - yes
   * - ``abs``, ``sqrt``, ``sin``, ``cos``, ``tan``
     - 1
     - yes
     - yes; one-sided at a kink
   * - ``lt``, ``gt``, ``leq``, ``geq``, ``eq``
     - 2
     - as a condition only
     - recorded on the tape
   * - ``piecewise``
     - ``piece`` ..., ``otherwise``
     - yes
     - inside the selected branch
   * - Linear table lookup
     - 1 per axis
     - yes
     - inside a segment

The check cases below verify values, on the ``double`` path and on a replayed
CppAD tape. They do not verify derivatives.

Strict import also rejects:

* a root element or namespace other than DAVE-ML's, and MathML outside its own
  namespace;
* a duplicate or missing identifier, and a reference to one that is not
  defined, in any branch of an expression whether or not it is ever selected;
* a number with trailing characters, a non-finite or overflowing one, limits in
  the wrong order, and a table whose size does not match its breakpoints;
* a variable with two producers, an input that is also computed, and a
  same-step cycle, which is reported with its path (``f -> y -> f``);
* a ``piecewise`` that does not end with ``otherwise``.

A variable with no value, producer or ``isInput`` is a *warning*:
``twostage_inertia.dml`` declares its three inputs that way. A strict model
treats it as a required input.

No DTD validation is performed and nothing is fetched from the network.

.. _daveml_binding:

Binding and import modes
------------------------

A wrapper exchanges a fixed set of variables with its file, in fixed units.
``DAVEMLModel::bind`` checks them once, when the wrapper is constructed: a
required variable the file does not declare, one it declares in units that are
not numerically the same, an input the file needs that the wrapper does not
supply, and a required input that the file defines itself, whose supplied value
would have no effect. ``DAVEMLPropModel``, ``DAVEMLControlModel``, ``RocketStageModel`` and
``RocketAeroPolicy`` bind their own ports. ``F16AeroPolicy`` and ``TrimSolver``
bind those of ``evaluate()``: its nine inputs, the six coefficients, and
``sref`` [ft²], ``cbar`` [ft] and ``bspan`` [ft].

.. list-table:: Variables that may be absent
   :header-rows: 1
   :widths: 30 35 35

   * - Wrapper
     - Variables
     - Then
   * - ``DAVEMLControlModel``
     - ``latOffset``, ``baseChiCmd``, ``ownshipN_deg``, ``ownshipE_deg``,
       ``circlePoleSW``
     - the value in ``Inputs`` has no effect
   * - ``LoadInertiaFromDAVEML``
     - ``XIZX``, ``XIXY``, ``XIYZ``, ``DXCG``, ``DYCG``, ``DZCG``
     - zero

The import mode is the last constructor argument.

.. list-table:: Import modes
   :header-rows: 1
   :widths: 34 22 22 22

   * - Case
     - ``Strict`` (default)
     - ``Legacy``
     - ``Unchecked``
   * - File outside the profile
     - throws
     - throws
     - read as far as it can be
   * - Port in other units
     - throws
     - throws
     - used unconverted
   * - Required port or input missing
     - throws
     - zero, reported
     - zero, unreported
   * - Required input that the file defines itself
     - throws
     - value of the file, reported
     - value of the file, unreported
   * - Input with ``initialValue`` not supplied
     - ``initialValue``
     - ``initialValue``
     - ``initialValue``

What ``Legacy`` replaced is listed by ``binding().fallbacks`` of the wrapper,
``fallbacks()`` of the reader, or the last argument of
``LoadInertiaFromDAVEML``. A model loaded in that mode is not verified, even if
its check cases pass. ``Unchecked`` exists for tests of the evaluator on
fragments of a file. ``evaluateRaw`` has no wrapper, so outside ``Unchecked``
it throws for any missing input that has no ``initialValue``.

.. _daveml_check_cases:

Embedded check cases
--------------------

``RunDAVEMLChecks(path, scalar)`` imports the file strictly, evaluates each
``staticShot`` from its ``checkInputs`` alone, and compares every
``checkOutputs`` signal with the absolute tolerance the file gives it:
:math:`|y - y_\mathrm{ref}| \le \mathrm{tol}`. Signals are matched by the
declared ``name`` and by units that convert; ``internalValues`` are matched by
``varID``. An internal value has no tolerance, so its difference is reported
and does not decide the result.

``DAVEMLCheckReport::verified()`` is true if there is at least one shot, every
signal could be compared and every output is within tolerance. An unmatched or
ambiguous signal, an invalid tolerance, a non-finite value and an evaluation
error each make it false, and so does a file without check cases.

.. list-table:: Bundled files under profile 1.0
   :header-rows: 1
   :widths: 34 10 16 18 22

   * - File
     - Shots
     - Outputs in tolerance
     - Internal values
     - Largest internal difference
   * - ``F16_aero.dml``
     - 16
     - 144 of 144
     - 800
     - 3.6 × 10⁻¹⁵
   * - ``F16_prop.dml``
     - 9
     - 54 of 54
     - 39
     - 1.8 × 10⁻¹²
   * - ``F16_inertia.dml``, ``F16_control.dml``, ``F16_gnc.dml``,
       ``twostage_aero.dml``, ``twostage_inertia.dml``, ``twostage_prop.dml``
     - 0
     - unverified
     - 0
     - --

The ``double`` and tape results are the same to the digits shown (GCC 13,
Release). The largest output difference in ``F16_prop.dml`` is 95 % of its
tolerance of 10⁻⁵ lbf: the reference values are written to five decimals.


F-16 DAVE-ML Data Files
------------------------

All five ``.dml`` files reside in ``data/F16_S119_source/``.  They
implement the F-16 model described in Stevens & Lewis [SL03]_ as adapted
and corrected by Morelli (NASA TM-2003-212145 [Mo03]_), encoded to
DAVE-ML 2.0 conformance.  The dataset was obtained from the NASA NESC
Academy Flight Simulation Resources page.

.. _dml_aero:

F16_aero.dml — Aerodynamic Coefficients
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~

**Purpose.** Computes the six non-dimensional aerodynamic coefficients
used to form body-axis forces and moments via the standard aerodynamic
expansion

.. math::

   \begin{aligned}
   F_X &= \bar{q}\,S\,C_X, &
   F_Y &= \bar{q}\,S\,C_Y, &
   F_Z &= \bar{q}\,S\,C_Z, \\
   L   &= \bar{q}\,S\,b\,C_l, &
   M   &= \bar{q}\,S\,\bar{c}\,C_m, &
   N   &= \bar{q}\,S\,b\,C_n,
   \end{aligned}

where :math:`\bar{q} = \tfrac{1}{2}\rho V_T^2` is dynamic pressure.

**Reference geometry** (embedded in the file):

.. list-table::
   :header-rows: 0
   :widths: 40 20 40

   * - Wing reference area :math:`S`
     - 300.0 ft²
     - 27.87 m²
   * - Mean aerodynamic chord :math:`\bar{c}`
     - 11.32 ft
     - 3.450 m
   * - Wing span :math:`b`
     - 30.0 ft
     - 9.144 m

**Inputs:**

.. list-table::
   :header-rows: 1
   :widths: 15 15 70

   * - VarID
     - Units
     - Description
   * - ``vt``
     - ft/s
     - True airspeed :math:`V_T`
   * - ``alpha``
     - deg
     - Angle of attack :math:`\alpha`
   * - ``beta``
     - deg
     - Angle of sideslip :math:`\beta`
   * - ``p``
     - rad/s
     - Body roll rate
   * - ``q``
     - rad/s
     - Body pitch rate
   * - ``r``
     - rad/s
     - Body yaw rate
   * - ``el``
     - deg
     - Elevator deflection (+ trailing-edge down)
   * - ``ail``
     - deg
     - Aileron deflection (+ right trailing-edge down)
   * - ``rdr``
     - deg
     - Rudder deflection (+ trailing-edge left)

**Outputs:**

.. list-table::
   :header-rows: 1
   :widths: 15 15 70

   * - VarID
     - Sign
     - Description
   * - ``cx``
     - + forward
     - Body-axis X-force coefficient
   * - ``cy``
     - + starboard
     - Body-axis Y-force coefficient
   * - ``cz``
     - + down
     - Body-axis Z-force coefficient
   * - ``cl``
     - + right-wing-down
     - Rolling-moment coefficient
   * - ``cm``
     - + nose-up
     - Pitching-moment coefficient
   * - ``cn``
     - + nose-right
     - Yawing-moment coefficient

**Gridded tables.** The database contains multi-dimensional breakpoint
sets spanning angle of attack, Mach number, sideslip angle, and control
deflection, as defined in Morelli's adaptation of the Stevens & Lewis
nonlinear model.  Interpolation is multilinear in the table dimensions.
Past the first or last breakpoint each ``independentVarRef`` decides:
with ``extrapolate="neither"`` (the default, and what every F-16 table
uses) the input is held at the edge; ``"min"``, ``"max"`` and ``"both"``
let the edge segment's line continue below, above or on both sides; and
``min`` / ``max`` attributes hold the input further in any mode.  A
``variableDef``'s ``minValue`` / ``maxValue`` hold its value whether it is
computed or supplied as an input (``vt`` has ``minValue="0.1"``).  A
table is checked when the file is loaded — one ``bpRef`` per
``independentVarRef``, every breakpoint set defined, strictly increasing
and at least two long, and a ``dataTable`` of exactly the product of the
breakpoint counts — and anything else is rejected with a message naming
the table.

**Embedded check-case** (nominal, all rates and deflections zero):

.. list-table::
   :header-rows: 1
   :widths: 30 70

   * - Input
     - Value
   * - ``vt``
     - 300 ft/s
   * - ``alpha``
     - 5 deg
   * - All others
     - 0

.. list-table::
   :header-rows: 1
   :widths: 15 25 60

   * - Output
     - Expected value
     - Tolerance
   * - ``cx``
     - −0.004
     - ±1 × 10⁻⁶
   * - ``cy``
     - 0.000
     - ±1 × 10⁻⁶
   * - ``cz``
     - −0.416
     - ±1 × 10⁻⁶
   * - ``cl``
     - 0.000
     - ±1 × 10⁻⁶
   * - ``cm``
     - −0.005
     - ±1 × 10⁻⁶
   * - ``cn``
     - 0.000
     - ±1 × 10⁻⁶

**Revision history.** The file has undergone 14 revisions (A–P,
2003–2013).  The most recent, revision P (2013-10-21), corrected
variable-name references inside the embedded check-data blocks.
Earlier revisions updated the DAVE-ML namespace from 1.9 to 2.0 and
corrected minor transcription errors in the breakpoint vectors.

**C++ class:** ``DAVEMLAeroModel`` (see :ref:`daveml_aero`).

.. _dml_prop:

F16_prop.dml — Propulsion Model
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~

**Purpose.** Computes engine thrust forces and moments as a function of
power lever angle, altitude, and Mach number.  The engine is modelled as
a GE F100 turbofan with a two-regime thrust law: *idle-to-military* and
*military-to-maximum (afterburner)*.

**Inputs:**

.. list-table::
   :header-rows: 1
   :widths: 15 15 70

   * - VarID
     - Units
     - Description
   * - ``PWR``
     - %
     - Power lever angle (0 = idle, 50 = military/dry, 100 = max/afterburner)
   * - ``ALT``
     - ft
     - Altitude above mean sea level
   * - ``RMACH``
     - —
     - Flight Mach number

**Outputs:**

.. list-table::
   :header-rows: 1
   :widths: 15 15 70

   * - VarID
     - Units
     - Description
   * - ``FEX``
     - lbf
     - Body-axis X thrust (positive forward)
   * - ``FEY``
     - lbf
     - Body-axis Y thrust (positive starboard); zero for this model
   * - ``FEZ``
     - lbf
     - Body-axis Z thrust (positive down); zero for this model
   * - ``TEL``
     - ft·lbf
     - Rolling thrust moment (positive right-wing-down)
   * - ``TEM``
     - ft·lbf
     - Pitching thrust moment (positive nose-up)
   * - ``TEN``
     - ft·lbf
     - Yawing thrust moment (positive nose-right)

**Breakpoints.** The thrust tables are indexed by two independent
variables:

.. list-table::
   :header-rows: 1
   :widths: 30 70

   * - Variable
     - Breakpoints
   * - Mach
     - 0.0, 0.2, 0.4, 0.6, 0.8, 1.0
   * - Altitude (ft)
     - 0, 10 000, 20 000, 30 000, 40 000, 50 000

**Gridded tables** (6 × 6 each, row = Mach, column = altitude), as in the file.
Idle thrust is negative at high Mach and low altitude:

``T_IDLE_table`` — idle thrust (``PWR`` = 0 %):

.. code-block:: none

   Mach\Alt:        0      10k      20k      30k      40k      50k   [lbf]
   0.0:         1 060      670      880    1 140    1 500    1 860
   0.2:           635      425      690    1 010    1 330    1 700
   0.4:            60       25      345      755    1 130    1 525
   0.6:        -1 020     -710     -300      350      910    1 360
   0.8:        -2 700   -1 900   -1 300     -247      600    1 100
   1.0:        -3 600   -1 400     -595     -342     -200      700

``T_MIL_table`` — military (dry) thrust (``PWR`` = 50 %):

.. code-block:: none

   Mach\Alt:        0      10k      20k      30k      40k      50k   [lbf]
   0.0:        12 680    9 150    6 200    3 950    2 450    1 400
   0.2:        12 680    9 150    6 313    4 040    2 470    1 400
   0.4:        12 610    9 312    6 610    4 290    2 600    1 560
   0.6:        12 640    9 839    7 090    4 660    2 840    1 660
   0.8:        12 390   10 176    7 750    5 320    3 250    1 930
   1.0:        11 680    9 848    8 050    6 100    3 800    2 310

``T_MAX_table`` — maximum/afterburner thrust (``PWR`` = 100 %):

.. code-block:: none

   Mach\Alt:        0      10k      20k      30k      40k      50k   [lbf]
   0.0:        20 000   15 000   10 800    7 000    4 000    2 500
   0.2:        21 420   15 700   11 225    7 323    4 435    2 600
   0.4:        22 700   16 860   12 250    8 154    5 000    2 835
   0.6:        24 240   18 910   13 760    9 285    5 700  3 215.3
   0.8:        28 070   21 075   15 975   11 115    6 860    3 950
   1.0:        28 885   23 319   18 300   13 484    8 642    5 057

**Thrust interpolation law.** Given the bilinearly interpolated idle,
military, and maximum thrust values at the current Mach and altitude:

.. math::

   F_X =
   \begin{cases}
     T_\text{idle} +
       \dfrac{\mathrm{PWR}}{50}
       \bigl(T_\text{mil} - T_\text{idle}\bigr)
     & \text{if } \mathrm{PWR} \le 50, \\[10pt]
     T_\text{mil} +
       \dfrac{\mathrm{PWR} - 50}{50}
       \bigl(T_\text{max} - T_\text{mil}\bigr)
     & \text{if } \mathrm{PWR} > 50.
   \end{cases}

**Check-cases:**

.. list-table::
   :header-rows: 1
   :widths: 15 15 15 20 35

   * - PWR (%)
     - ALT (ft)
     - Mach
     - Expected ``FEX`` (lbf)
     - Notes
   * - 0
     - 0
     - 0.0
     - 1 060
     - Idle, sea level, static
   * - 50
     - 0
     - 0.0
     - 12 680
     - Military, sea level, static
   * - 100
     - 0
     - 0.0
     - 20 000
     - Max, sea level, static
   * - 100
     - 0
     - 1.0
     - 28 885
     - Max, sea level, Mach 1
   * - 100
     - 50 000
     - 1.0
     - 5 057
     - Max, high altitude, Mach 1

**C++ class:** ``DAVEMLPropModel`` (see :ref:`daveml_prop`).

.. _dml_inertia:

F16_inertia.dml — Inertial Properties
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~

**Purpose.** Defines the mass, rotational inertia tensor, and
center-of-gravity offset of the F-16 at a user-specified longitudinal
CG position.  All values correspond to the nominal clean configuration
from Stevens & Lewis [SL03]_.

**Input:**

.. list-table::
   :header-rows: 1
   :widths: 20 10 70

   * - VarID
     - Units
     - Description
   * - ``CG_PCT_MAC``
     - %
     - Longitudinal CG position as a percentage of the mean aerodynamic chord,
       measured aft of the leading edge. Default: 35.0 (moment reference center).

**Constant outputs:**

.. list-table::
   :header-rows: 1
   :widths: 15 20 20 45

   * - VarID
     - Value
     - Units
     - Description
   * - ``XMASS``
     - 637.1595
     - slug
     - Total aircraft mass (≈ 20 500 lbm ≈ 9 295 kg)
   * - ``XIXX``
     - 9 496.0
     - slug·ft²
     - Roll moment of inertia :math:`I_{xx}`
   * - ``XIYY``
     - 55 814.0
     - slug·ft²
     - Pitch moment of inertia :math:`I_{yy}`
   * - ``XIZZ``
     - 63 100.0
     - slug·ft²
     - Yaw moment of inertia :math:`I_{zz}`
   * - ``XIZX``
     - 982.0
     - slug·ft²
     - XZ cross-product of inertia :math:`I_{xz}`
   * - ``XIXY``
     - 0.0
     - slug·ft²
     - XY cross-product :math:`I_{xy}` (lateral symmetry)
   * - ``XIYZ``
     - 0.0
     - slug·ft²
     - YZ cross-product :math:`I_{yz}` (lateral symmetry)
   * - ``DYCG``
     - 0.0
     - ft
     - Lateral CG offset (lateral symmetry)
   * - ``DZCG``
     - 0.0
     - ft
     - Vertical CG offset

**Calculated output:**

The longitudinal CG offset from the moment reference center (positive aft):

.. math::

   \mathrm{DXCG}
   = 0.01 \times \bar{c} \times
     \bigl(35 - \mathrm{CG\_PCT\_MAC}\bigr)
   \quad [\text{ft}],

where :math:`\bar{c} = 11.32` ft.  At the reference CG (35 % MAC) the
offset is zero; a CG forward of 35 % MAC produces a positive (aft-of-CG)
offset.

Example: ``CG_PCT_MAC = 30`` → ``DXCG = 0.01 × 11.32 × 5 = 0.566 ft``.

**C++ function:** ``LoadInertiaFromDAVEML`` (see :ref:`load_inertia`).

.. _dml_control:

F16_control.dml — Flight Control Laws
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~

**Purpose.** Implements an F-16 flight control system comprising an
inner-loop **Stability Augmentation System (SAS)** based on a
pre-computed LQR gain matrix and an outer-loop **autopilot** with
altitude hold, heading hold, and airspeed command modes.

**Design trim condition:**

.. list-table::
   :header-rows: 0
   :widths: 40 60

   * - Altitude
     - 10 013 ft MSL
   * - True airspeed
     - 565.7 ft/s (≈ 287.8 kt EAS)
   * - Mach
     - 0.525
   * - Trim angle of attack :math:`\alpha_0`
     - 2.654 deg
   * - Trim pitch angle :math:`\theta_0`
     - 2.654 deg
   * - Throttle trim
     - 13.90 %
   * - Longitudinal stick trim
     - 12.96 %

**Inputs** (DAVE-ML ``varID`` identifiers as they appear in the file):

.. list-table::
   :header-rows: 1
   :widths: 20 15 65

   * - varID
     - Units
     - Description
   * - ``throttle``
     - frac [0–1]
     - Pilot throttle; zeroed when ``apOn`` = 1
   * - ``longStk``
     - frac [−1…+1]
     - Pilot longitudinal stick; zeroed when ``apOn`` = 1
   * - ``latStk``
     - frac [−1…+1]
     - Pilot lateral stick; zeroed when ``apOn`` = 1
   * - ``pedal``
     - frac [−1…+1]
     - Pilot rudder pedal; zeroed when ``apOn`` = 1
   * - ``sasOn``
     - bool (0/1)
     - Enable stability-augmentation system
   * - ``apOn``
     - bool (0/1)
     - Enable autopilot (forces ``sasOn`` on)
   * - ``altMsl``
     - ft
     - Current altitude MSL
   * - ``Vequiv``
     - nmi/h (kt)
     - Current equivalent airspeed
   * - ``alpha``
     - deg
     - Angle of attack
   * - ``beta``
     - deg
     - Sideslip angle
   * - ``phi``, ``theta``, ``psi``
     - deg
     - Euler roll, pitch, yaw
   * - ``pb``, ``qb``, ``rb``
     - rad/s
     - Body roll, pitch, yaw rates
   * - ``altCmd``
     - ft
     - Commanded altitude MSL
   * - ``keasCmd``
     - nmi/h (kt)
     - Commanded equivalent airspeed
   * - ``latOffset``
     - ft (+right)
     - Lateral offset from desired course
   * - ``baseChiCmd``
     - deg
     - Desired base-course ground-track angle
   * - ``throttleTrim``
     - frac
     - Trim throttle feed-forward (default 0.1390 from file)
   * - ``longStkTrim``
     - frac
     - Trim stick feed-forward (default 0.1296 from file)

**Outputs:**

.. list-table::
   :header-rows: 1
   :widths: 20 15 65

   * - varID
     - Units
     - Description
   * - ``el``
     - deg
     - Elevator deflection command (+ trailing-edge down)
   * - ``ail``
     - deg
     - Aileron deflection command (+ left-wing down)
   * - ``rdr``
     - deg
     - Rudder deflection command (+ trailing-edge left)
   * - ``PWR``
     - %
     - Power lever angle command (0–100)

**Control law structure.**

The SAS inner loop uses pre-computed LQR gain matrices.
The longitudinal loop stabilises the state vector
:math:`[V, \alpha, q, \theta]^\top` and drives two outputs
(elevator, throttle):

.. math::

   \begin{bmatrix} \delta e \\ \delta T \end{bmatrix}
   = -K_\mathrm{lon}
     \begin{bmatrix} \Delta V \\ \Delta\alpha \\ \Delta q \\ \Delta\theta \end{bmatrix},

and the lateral-directional loop stabilises
:math:`[\phi, \beta, p, r]^\top` and drives (aileron, rudder):

.. math::

   \begin{bmatrix} \delta a \\ \delta r \end{bmatrix}
   = -K_\mathrm{latdir}
     \begin{bmatrix} \Delta\phi \\ \Delta\beta \\ \Delta p \\ \Delta r \end{bmatrix}.

Outer-loop autopilot logic:

- **Altitude hold** — altitude error feeds a pitch-angle command that
  is added to the LQR trim pitch demand.
- **Heading hold** — lateral track error and course-angle error are
  combined into a roll-angle command.
- **Mode switching** — ``<piecewise>`` blocks disable the pilot stick
  when the autopilot is active (``AP_on > 0.5``); SAS gains are
  similarly defeated if both ``SAS_on`` and ``AP_on`` are false.

**Note.** This file defines the control *law* only; it does not integrate
actuator dynamics.  Actuator rate and position limits must be applied
externally if required.

**C++ class:** ``DAVEMLControlModel`` (see :ref:`daveml_control_model`).

.. _dml_gnc:

F16_gnc.dml — Guidance, Navigation and Control
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~

**Purpose.** Extends :ref:`dml_control` with a **circumnavigator
guidance** layer that commands the aircraft to fly a 3 nautical-mile
radius circle around a fixed geographic waypoint.

Two selectable navigation modes are provided:

.. list-table::
   :header-rows: 1
   :widths: 10 90

   * - Mode
     - Target waypoint
   * - 1
     - Geographic North Pole
   * - 2
     - Equator / International Date Line intersection (0° N, 180° E)

**Additional inputs** (beyond :ref:`dml_control`):

.. list-table::
   :header-rows: 1
   :widths: 20 15 65

   * - VarID
     - Units
     - Description
   * - ``latitude``
     - deg
     - Current geodetic latitude
   * - ``longitude``
     - deg
     - Current geodetic longitude
   * - ``navMode``
     - integer
     - Circumnavigator mode selector (1 or 2)

**Guidance geometry.** The file computes, in a local planar
approximation:

1. North and East offsets from the target waypoint (ft).
2. Slant range from waypoint: :math:`R = \sqrt{N^2 + E^2}`.
3. Desired track bearing: :math:`\psi_d = \mathrm{atan2}(E, N)`.
4. Lateral offset from the 3 nm circle: :math:`\Delta_\perp = R - 3\,\mathrm{nm}`.

These quantities drive the lateral-offset and base-course inputs of the
inner control law from :ref:`dml_control`.  All other inputs and outputs
are identical to that file.

The bearing computation uses the ``atan2`` DAVE-ML named function via
``<csymbol>`` encoding, which is supported by the extended MathML
evaluator in :ref:`daveml_aero`.

**C++ class:** ``DAVEMLControlModel`` (see :ref:`daveml_control_model`).


.. _daveml_tests:

Validation and Test Suite
--------------------------

The tests of ``Aetherion::DAVEML`` are in ``tests/DAVEML/`` and link that component
alone. Those of the F-16 models are in ``tests/Serialization/``. Both use Catch2.
The generic tests and ``test_DAVEMLAdapters.cpp`` fail without the data files;
the older F-16 smoke tests skip.

**tests/DAVEML/test_DAVEMLImport.cpp**

- Every bundled file is inside the profile, and every violation is rejected with
  its reason.
- All embedded check cases pass, and a perturbed file fails them.
- Ports are checked when they are bound.

**tests/DAVEML/test_DAVEMLPlan.cpp** and **test_DAVEMLModel.cpp**

- The order of declaration does not matter.
- An expression that is not selected is not evaluated.
- Threads and workspaces do not see each other's values or branches.
- Folded expressions have the value of the expression.
- ``variables()`` describes the file.

**tests/DAVEML/test_DAVEMLReader.cpp**

- All inertia variable IDs are present in the file.
- Constant values match Stevens & Lewis Table B.1 (double precision).
- ``getValueSI`` applies the correct conversion factors.
- ``DXCG`` evaluates to zero at the reference CG (35 % MAC).
- ``setInput("CG_PCT_MAC", 30.0)`` causes ``DXCG`` to re-evaluate to
  ``0.566 ft`` to within machine precision.

**test_DAVEMLAdapters.cpp**

- A file that does not fit a wrapper is refused when it is loaded.
- A kept workspace gives what a fresh one gives.
- ``LoadInertiaFromDAVEML`` populates ``InertialParameters`` correctly.

**test_DAVEMLAeroModel.cpp**

- Reference geometry fields match the file constants.
- Nominal check-case (``vt`` = 300 ft/s, ``alpha`` = 5 deg, all others
  zero) produces the expected six coefficients to within ±10⁻⁴.
- The same inputs via ``CppAD::AD<double>`` produce values consistent
  with ``CppAD::Value()`` extraction.
- ``cz`` is negative for positive ``alpha`` throughout the flight
  envelope (physical sanity).

**test_DAVEMLPropModel.cpp**

- Idle, military, and maximum check-case thrust values match the table
  to within ±0.5 lbf.
- Intermediate power settings interpolate monotonically between the
  regime endpoints.
- High-altitude, high-Mach point (PWR = 100 %, ALT = 50 000 ft,
  Mach = 1.0) returns 5 057 lbf.
- ``CppAD::AD<double>`` path returns values consistent with the double
  path.
- Thrust is non-decreasing in ``PWR`` at any fixed (ALT, Mach) point.


References
----------

.. [SL03] B. L. Stevens and F. L. Lewis,
   *Aircraft Control and Simulation*, 2nd ed.
   Wiley, 2003.

.. [Mo03] E. A. Morelli,
   "Global Nonlinear Parametric Modelling with Application to F-16
   Aerodynamics,"
   NASA TM-2003-212145, 2003.

.. [AIAA-S119] AIAA,
   *Dynamic Aerospace Vehicle Exchange Markup Language (DAVE-ML)
   Reference Manual*, AIAA Standard S-119, 2011.
