.. SPDX-License-Identifier: MIT
.. _adr-0014:

ADR-0014: DAVE-ML conformance profile, validation and embedded verification
===========================================================================

:Status: Accepted, partly implemented (see :ref:`adr-0014-status`)
:Date: 2026-12-29
:Depends on: :ref:`adr-0002`, :ref:`adr-0005`, :ref:`adr-0006`

Context
-------

An imported table can produce plausible coefficients under the wrong
interpolation rule. The current gridded evaluator reads extrapolation and
limits but assumes multilinear interpolation. Cyclic dependencies can reach
evaluation in arbitrary order. Several lookup paths substitute zero for a
missing signal. A trajectory comparison alone cannot isolate these errors.

The F-16 files declare the 2.0 DTD. Use the
`DAVE-ML 2.0.2 reference <https://daveml.org/DTDs/2p0p2/DAVE-ML_ref.pdf>`_
to document the supported subset and record differences from the files'
declared revision. Track the model revision and the evaluator profile
version separately.

Decision
--------

Make strict import the default for the new API and the release suite.
Publish a versioned capability table in the DAVE-ML documentation. For
each element, attribute and MathML operator distinguish executable
semantics, preserved metadata and unsupported constructs. Identify support
for values, derivatives and verification separately. Replace the broad
conformance claim when this profile lands.

#. Validate the root and namespace, identifiers, numeric tokens and
   references before building a model. Use local, versioned resources for
   optional DTD checks. Never require a network fetch. Reject duplicates,
   non-finite values, trailing junk, reversed limits, unsorted breakpoints,
   overflow and mismatched table sizes.
#. Validate every expression, including inactive branches. Report unknown
   operators, invalid arity, conflicting producers and unresolved inputs.
   Reject same-step cycles with a path through the offending variables.
   A declared state supplied by the integrator can break a dependency.
#. Initially accept linear gridded tables, inline or referenced, with
   supported extrapolation and limits. Reject an unsupported explicit
   interpolation mode, ungridded table or dynamic construct before use.
   A missing interpolation attribute selects the documented default.
#. Resolve required adapter outputs at binding time. Require inputs at
   evaluation unless the model supplies an applicable default. Only
   explicitly optional adapter ports may have documented fallbacks.
   Keep native values in model units. An SI request must distinguish
   recognized SI, dimensionless, convertible and unknown units. Reject
   unknown or dimensionally incompatible conversions.
#. Allow an opt-in legacy adapter mode for named historical defaults.
   Report each fallback. It cannot silently replace unsupported physics
   or qualify a model for strict verification. Include file, element,
   identifier, offending value and reason in diagnostics.

Embedded checks
---------------

Run each ``checkData/staticShot`` with fresh inputs and state. Resolve
external signals by unambiguous declared name and compatible units,
and internal values by ``varID``. Convert to the expected units before
comparison. Fail on missing or ambiguous signals, invalid tolerances,
non-finite outputs or evaluation errors. For the bundled scalar outputs
apply :math:`|y-y_{\rm ref}|\leq\mathrm{tol}` using each supplied tolerance.
Report internal values without a tolerance separately as diagnostics.
A file with no checks is unverified. It cannot count as a passing suite.

.. list-table:: Baseline under data/F16_S119_source
   :header-rows: 1

   * - File
     - Shots
     - Checked outputs
     - Internal values
   * - ``F16_aero.dml``
     - 16
     - 144
     - 800
   * - ``F16_prop.dml``
     - 9
     - 54
     - 39

These counts describe coverage targets. They say nothing yet about
numerical agreement. Emit the model fingerprint, profile, shot, signal,
expected and actual values, units, tolerance and error for every failure.

Alternatives and consequences
-----------------------------

DTD validation alone cannot check numerical agreement. Hand-copied
fixtures drift from source tolerances. Keep independent physical tests
alongside embedded checks. Strict import may expose previously accepted
files. Fix or document each discrepancy before migrating production callers.

Acceptance evidence required
----------------------------

* Require all 25 shots and 198 output comparisons in CI for double and
  for the values returned by the supported AD path. Account for all 839
  internal values. Fail the fixture job if a required file is absent.
* Perturb one nominal force coefficient by :math:`10^{-5}`. The source
  tolerance of :math:`10^{-6}` must catch it even where a hand-written
  test accepts :math:`10^{-4}`. Verify the failing shot and signal.
* Add small negative fixtures for each rejection category, including a
  missing required output, a cycle, bogus units and a discrete table
  presented to a linear-only profile. Promote a mode to supported only
  with positive fixtures for its semantics.

.. _adr-0014-status:

Implementation status
---------------------

2026-12-30, import profile 1.0 (:ref:`daveml_profile`):

* Done: strict validation (points 1 to 3), required inputs at evaluation, the
  embedded check runner, the capability table, and the acceptance evidence
  above. All 25 shots and 198 outputs pass for double and for a replayed CppAD
  tape, and all 839 internal values are accounted for. The eight bundled files
  need no exemption.
* Open: point 4 beyond required inputs (adapter outputs bound at load, and SI
  requests that reject unknown units: ``DAVEMLReader::getValueSI`` still
  returns such a value unconverted), point 5 (the legacy mode that reports
  each fallback), and the migration of the production callers, which still
  construct their models unchecked.
