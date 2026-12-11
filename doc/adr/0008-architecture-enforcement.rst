.. SPDX-License-Identifier: MIT
.. _adr-0008:

ADR-0008: Enforcement of the component dependency graph
=======================================================

:Status: Proposed (implemented in PRs #144 and #146-#149, for acceptance upon maintainer approval)
:Date: 2026-12-11
:Depends on: :ref:`adr-0001`, :ref:`adr-0007`

Context
-------

A component graph that is only described decays. :ref:`adr-0001` requires
automated checks that reject forbidden edges, including cycles and dependencies
on the aggregate, with negative tests proving they work. At the audited
baseline several forbidden edges already existed, so a check that fails on
every violation could not be introduced without first fixing all of them.

Decision
--------

Include boundaries
  ``tools/architecture/check_dependencies.py`` (standard library only)
  classifies every file under ``Aetherion/``, ``src/`` and ``tests/`` into a
  component by the path rules in ``components.json``, strips comments, resolves
  ``Aetherion/...`` includes and compares each edge with the declared allowed
  graph. It fails on a new forbidden edge, an unclassified file, an unresolved
  ``Aetherion/`` include, or a cycle in the declared graph.

Ratcheting baseline
  Edges that violate the graph today are recorded in
  ``baseline_violations.json``. The baseline can only shrink: an edge that is
  not listed fails, and a listed edge that no longer exists also fails, so the
  file must be updated when a violation is fixed. Adding to it needs a decision
  recorded in an ADR, not a drive-by edit.

Link closure
  The CMake helper ``aetherion_assert_no_link_path`` fails configure if a
  forbidden target is in the transitive link closure of a component. Core
  components must not reach the aggregate, the FMU component or the fmu4cpp
  targets, and Math, Environment and Estimation must not reach Dynamics.

Self-tests
  ``test_check_dependencies.py`` runs the checker over negative fixtures
  (Math including Dynamics, Dynamics including the aggregate) and checks the
  baseline mechanics. A deliberate link from Math to the FMU component is
  rejected at configure time.

Estimator-only CI
  A workflow configures with ``AETHERION_BUILD_DYNAMICS=OFF`` on a checkout
  without submodules, rejects Dynamics-side build targets, builds, runs the
  tests, installs, relocates the prefix and builds an estimator-only consumer.

Alternatives and consequences
-----------------------------

* Fix every violation before adding the check: rejected; it would block the
  guard behind the largest refactor.
* A check that only warns: rejected, because warnings are not read.
* Rely on code review: rejected, because the reference failure (an estimator
  test linking the whole library) is invisible in review.

The checker is a regex scan, not a compiler: an include hidden behind a macro
is missed, and a path rule must be added for each new directory. The baseline
makes known debt visible in one file.

Acceptance and enforcement
--------------------------

* The check and its self-tests run on every pull request touching headers,
  sources, tests or the tools.
* The current baseline is seven edges; see :ref:`adr-0009` for their removal.
* Pending: sanitizer and MSVC variants of the estimator-only job.
