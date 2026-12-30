.. SPDX-License-Identifier: MIT
.. _adr-0006:

ADR-0006: Mathematical verification and validation
==================================================

:Status: Accepted, partly implemented (see :doc:`evidence`)
:Date: 2026-12-08
:Depends on: :ref:`adr-0002`, :ref:`adr-0003`, :ref:`adr-0004`, :ref:`adr-0005`

Context
-------

Passing unit tests is necessary but insufficient for a scientific
library. A wrong equation may be faithfully implemented, two numerical
methods can share the same defect, and agreement with one simulation
does not establish accuracy over other conditions. Existing RKMK
step-halving studies, NASA 6-DoF check cases, estimator golden vectors,
AD comparisons and covariance studies provide useful but different
types of evidence.

Decision
--------

Maintain separate claims and evidence for:

* mathematical/model verification: equations, signs, units, assumptions,
  reference frames and domains;
* code verification: the implementation agrees with its specified
  equations and algorithms;
* solution verification: discretization, iteration and roundoff errors
  in the computed solution are bounded or characterized;
* model validation: agreement with appropriate external observations
  and uncertainty, within a stated physical domain.

A published reference simulation is a code/solution comparison unless
it is itself supported by suitable empirical evidence. Do not describe
benchmark agreement as experimental validation or safety certification.

Each nontrivial algorithm has a traceable contract: governing equations,
assumptions, primary reference or derivation, implementation entry points,
supported scalars, failure/domain behavior, accuracy claim and tests.
For new or changed mathematical code, choose independent evidence
appropriate to the claim, normally including:

* analytic, manufactured or exact special-case solutions;
* algebraic identities, invariants and equivariance or other metamorphic
  properties where the model genuinely has those symmetries;
* nondegenerate and adversarial cases, including small parameters,
  singular limits, invalid input and noncommuting operations;
* independent derivative comparisons using AD, analytic derivatives
  or finite differences of the actual map, not just another copy of
  the same formula;
* step/refinement convergence with observed order over an identified
  asymptotic range, separate from roundoff saturation and event effects;
* regression against versioned reference datasets or golden vectors.

Conservation tests must match the model: do not assert conservation
in the presence of nonconservative forces, variable mass, external
work or other excluded assumptions. Check the intended balance law
instead. A convergence claim requires multiple refinement levels
and nontrivial coupled dynamics; one successful step or a commuting
rotation example is not sufficient. For implicit solves, record residual,
termination reason and convergence/failure behavior.

For estimation, distinguish deterministic algorithm equivalence,
physical state error and statistical calibration. Use true NEES
(e^T P^{-1} e) and NIS with stable solves and the covariance in the
same error coordinates. Marginal standardized errors are valuable
but are not full multivariate NEES. For independent Monte Carlo seeds
at a fixed time, test the appropriate chi-square interval under its
distributional assumptions; do not count correlated time samples as
independent. Report failed runs, initialization distribution, sample
counts, sensor assumptions and uncertainty. A dedicated estimator
ADR will define detailed observability and consistency gates.

External comparison and provenance
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~

Use the existing documented NASA check cases and their published
conditions. Pin dataset revision/checksum where available, initial
conditions, models, solver settings, units, frame mappings and time
grid. Record interpolation and metric definitions, reference spread
and uncertainties separately from acceptance thresholds. Do not
select only the closest reference trajectory or retune parameters
after viewing the test result without reporting the selection.

Golden vectors are regression evidence rather than independent truth.
Record how they were generated, generator version and source commit.
A change to expected results requires a documented mathematical or
model reason plus independent evidence; never regenerate solely to
make failing CI pass.

All scientific claims shall be reproducible from documented commands,
versioned source/data, toolchain/dependency versions, options and
random seeds. Store or link raw results and generation scripts.
Keep evidence records in repository documentation or durable versioned
artifacts, with CI run links as supplementary evidence. Distinguish
a stale or unavailable result from a passed test.

Alternatives and consequences
-----------------------------

Unit tests and code coverage alone are cheap but do not verify
mathematical claims. Requiring every full simulation on every commit
would be costly and slow. Use tiered verification: fast deterministic
checks on PRs, extended convergence and seeded studies on scheduled
or release workflows, and separate externally validated model evidence.
Changes to core mathematics require the relevant extended evidence
before acceptance, regardless of the normal workflow cadence.

Acceptance and enforcement
--------------------------

* Establish a claim-to-evidence inventory for shared mathematics,
  dynamics, integration and estimation. Identify missing, failed,
  stale and accepted evidence explicitly.
* Require tests of nontrivial group operations, AD consistency,
  analytical/manufactured solutions and step refinement with
  documented expected orders; use ADR-0005 error budgets.
* Reproduce the applicable NASA reference comparisons, with the
  documented physical scope and reference uncertainty; separate
  regression and experimental validation claims.
* Run deterministic PR checks on GCC/Linux and MSVC/Windows, plus
  extended verification as appropriate to the changed algorithm.
  A failed applicable gate is a blocker unless a scoped, expiring
  and justified waiver is recorded by the maintainer.
* Include negative controls (for example, a deliberately wrong
  trivialization or Jacobian) proving that critical tests can
  detect the relevant mathematical defect.
* Preserve issue #139 as unresolved until paired numerical evidence
  supports a root cause and regression test. Do not treat a local
  coordinate diagnostic as full estimator validation.
* Link evidence to each accepted mathematical change and release,
  recording commit, commands, environment, data and results.

Evidence: :doc:`../examples/index`, :doc:`../rkmk`,
:doc:`../sensor_fusion` and :doc:`../codegen` contain baseline
verification material. A complete traceability inventory and enforced
release evidence matrix are pending. No new validation campaign is
claimed by this ADR.
