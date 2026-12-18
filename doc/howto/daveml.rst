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

The DAVE-ML code is part of the ``Dynamics`` component, so it is absent from an
installation built without Dynamics (:doc:`build_without_dynamics`):

.. code-block:: cmake

   find_package(Aetherion REQUIRED COMPONENTS Dynamics)
   target_link_libraries(my_tool PRIVATE Aetherion::Dynamics)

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
converts slug, slug·ft², ft and percent. A file with lookup tables or
``<piecewise>`` branching is outside this reader; use the evaluator below.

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

Check your build against the data: the repository's own test uses this operating
point and expects the six coefficients to within 10\ :sup:`-4` of the check case
(``tests/Serialization/test_DAVEMLAeroModel.cpp``).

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

``evaluateRaw`` takes and returns a map from DAVE-ML variable identifier to
value, so it works for any file:

.. code-block:: cpp

   std::unordered_map<std::string, double> vars{{"vt", 300.0}, {"alpha", 5.0}};
   auto all = model.evaluateRaw(vars);        // every variable of the file, by identifier
   double cz = all.at("cz");

The identifiers are those of the file's ``<variableDef>`` elements. The inputs
of ``F16_aero.dml`` are ``vt``, ``alpha``, ``beta``, ``p``, ``q``, ``r``, ``el``,
``ail`` and ``rdr``, in the units of the typed ``Inputs`` struct; an input you
leave out takes the file's initial value, or zero if it has none. A supplied
input is clamped to the ``minValue`` and ``maxValue`` its definition declares.

Add or change a data file
-------------------------

A new vehicle's data goes through the same readers: put the ``.dml`` under
``data/``, check it with ``DAVEMLAeroModel`` against the check cases embedded in
the file, and add a test alongside the existing ones in ``tests/Serialization/``.
The tests skip when the data files are absent, so they stay usable in a tree
without ``data/F16_S119_source/``.
