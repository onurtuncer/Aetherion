.. ------------------------------------------------------------------------------
.. Project: Aetherion
.. Copyright (c) 2025-2026, Onur Tuncer, PhD, Istanbul Technical University
..
.. SPDX-License-Identifier: MIT
.. License-Filename: LICENSE
.. ------------------------------------------------------------------------------
.. _howto_daveml:

How to evaluate a DAVE-ML model from C++
========================================

Aetherion reads DAVE-ML (``.dml``) files for the F-16's aerodynamics, engine,
inertia and control laws. The same readers work on any file that uses the
supported subset of the format; the supported elements are listed in
:doc:`../daveml`.

Link against the right component
--------------------------------

For any file, the engine is enough. It brings ``Math`` and nothing else:

.. code-block:: cmake

   find_package(Aetherion REQUIRED COMPONENTS DAVEML)
   target_link_libraries(my_tool PRIVATE Aetherion::DAVEML)

``DAVEMLAeroModel``, ``DAVEMLPropModel``, ``DAVEMLControlModel`` and
``LoadInertiaFromDAVEML`` belong to the F-16. For those, ask for ``Dynamics``, which
brings the engine along. To build the engine without Dynamics, see
:doc:`build_without_dynamics`.

The F-16 files are in the repository under ``data/F16_S119_source/``. Give the
program their path; they are not found by name.

Read constants: inertia and similar files
-----------------------------------------

For a file of constants and simple arithmetic, use ``DAVEMLReader``:

.. code-block:: cpp

   #include "Aetherion/Serialization/DAVEML/DAVEMLReader.h"

   DAVEMLReader r("data/F16_S119_source/F16_inertia.dml");

   double mass = r.getValueSI("XMASS");   // kg
   double Ixx  = r.getValueSI("XIXX");    // kg m^2

   if (r.hasVar("CG_PCT_MAC")) {
       r.setInput("CG_PCT_MAC", 30.0);    // change an input...
       double dx = r.getValue("DXCG");    // ...and read what depends on it, in file units (ft)
   }

``getValue`` returns the value in the file's own units and ``getValueSI``
converts to SI; the known units are in :ref:`daveml_reader`, and any other is an
error. A file with lookup tables or ``<piecewise>`` branching is outside this
reader; use the evaluator below.

Evaluate a table-driven model
-----------------------------

``DAVEMLAeroModel`` evaluates breakpoint tables, piecewise branches and the
full MathML arithmetic. For the F-16 aerodynamic database:

.. code-block:: cpp

   #include "Aetherion/Serialization/DAVEML/DAVEMLAeroModel.h"

   DAVEMLAeroModel model("data/F16_S119_source/F16_aero.dml");

   DAVEMLAeroModel::Inputs<double> in;
   in.vt_fps = 300.0;  in.alpha_deg = 5.0;  in.beta_deg = 0.0;
   in.p_rps = in.q_rps = in.r_rps = 0.0;
   in.el_deg = in.ail_deg = in.rdr_deg = 0.0;

   auto out = model.evaluate(in);          // out.cx, cy, cz, cl, cm, cn

The constructor throws ``DAVEMLImportError`` if the file contains anything
Aetherion does not support or cannot resolve, and lists all of it; the rules are
in :ref:`daveml_profile`. ``evaluate`` needs the F-16 file's variables. For a
file that names them differently, use ``evaluateRaw`` below.

If a file that used to load is now rejected
-------------------------------------------

Read the message first: each line names the element, the identifier and the
reason.

* *Unknown element, attribute or operator, or an unsupported table*: the value
  computed before was wrong or ignored that part. Change the file.
* *Needs this output, which the file does not declare*, or *the file needs this
  input*: the variable was read as zero. Add or rename it in the file. If zero
  is right and the file cannot be changed, load it with
  ``DAVEMLImportMode::Legacy`` and check what was replaced:

  .. code-block:: cpp

     DAVEMLPropModel prop("old_engine.dml", DAVEMLImportMode::Legacy);
     for (const auto& f : prop.binding().fallbacks)
         std::cerr << f.identifier << ": " << f.reason << '\n';

* *Exchanges this input in 'deg'*: the units were ignored. Convert the variable
  in the file.

Run the check cases in a file
-----------------------------

Many DAVE-ML files carry their own reference values. Compare the evaluator with
them:

.. code-block:: cpp

   #include "Aetherion/Serialization/DAVEML/DAVEMLCheckRunner.h"

   #include <iostream>

   const auto report = RunDAVEMLChecks("data/F16_S119_source/F16_aero.dml");
   std::cout << report.format() << '\n';
   if (!report.verified()) return 1;

The first line gives the counts; each failure follows with its shot, signal,
expected and actual value, and tolerance. Pass ``DAVEMLCheckScalar::CppADTape``
as the second argument to check the values a recorded tape returns. A file
without check cases is reported as not verified.

Get derivatives
---------------

The class is templated on the scalar type, so the same call with
``CppAD::AD<double>`` records a tape you can differentiate:

.. code-block:: cpp

   DAVEMLAeroModel::Inputs<CppAD::AD<double>> in_ad;
   // ... fill in_ad ...
   auto out_ad = model.evaluate(in_ad);

Derivatives are exact inside a table segment and one-sided at a breakpoint or a
piecewise boundary. A tape recorded in one region is not valid in another;
the comparison recorded on the tape reports the change through
``compare_change_number()``, and the Newton solvers in ``ODE/RKMK/Core/Newton.h``
re-record on it. If you keep a tape across operating points, do the same.

Evaluate a file with no typed wrapper
-------------------------------------

Load it with ``DAVEMLModel`` from ``DAVEMLModel.h``. To see what the file declares:

.. code-block:: cpp

   DAVEMLModel model("my_vehicle.dml");
   for (const auto& v : model.variables())
       if (v.role == DAVEMLVariableRole::Input)
           std::cout << v.varID << " [" << v.units << "]\n";

``evaluateRaw`` takes and returns a map from DAVE-ML variable identifier to
value, so it works for any file:

.. code-block:: cpp

   std::unordered_map<std::string, double> vars{
       {"vt", 300.0}, {"alpha", 5.0}, {"beta", 0.0}, {"p", 0.0}, {"q", 0.0},
       {"r", 0.0},    {"el", 0.0},    {"ail", 0.0},  {"rdr", 0.0}};
   auto all = model.evaluateRaw(vars);        // every variable of the file, by identifier
   double cz = all.at("cz");

The identifiers are those of the file's ``<variableDef>`` elements. The inputs
of ``F16_aero.dml`` are ``vt``, ``alpha``, ``beta``, ``p``, ``q``, ``r``, ``el``,
``ail`` and ``rdr``, in the units of the typed ``Inputs`` struct; an input you
leave out takes the file's initial value, and is an error if it has none. A supplied
input is clamped to the ``minValue`` and ``maxValue`` its definition declares.

For repeated evaluation, bind the variables you exchange once and keep the working
memory. This takes a third of the time and allocates nothing:

.. code-block:: cpp

   constexpr std::array inputs{DAVEMLPort{"PWR", "pct"}, DAVEMLPort{"ALT", "ft"},
                               DAVEMLPort{"RMACH", "nd"}};
   constexpr std::array outputs{DAVEMLPort{"FEX", "lbf"}};
   const DAVEMLModel engine("data/F16_S119_source/F16_prop.dml");
   const auto binding = engine.bind("my tool", inputs, outputs);

   DAVEMLWorkspace<double> workspace;     // one for each thread
   std::array<double, 1> y;
   for (const std::array<double, 3>& x : points)
       engine.evaluateBound<double>(binding, x, y, workspace);

A complete program is ``tests/InstallConsumer/DAVEMLOnly`` in the repository.

Add or change a data file
-------------------------

A new vehicle's data goes through the same readers: put the ``.dml`` under
``data/``, add it to the list of bundled files in
``tests/DAVEML/test_DAVEMLImport.cpp`` so that it is imported strictly,
and if it has check cases, run them there too. Those tests need the data files
and fail without them.
