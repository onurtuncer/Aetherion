.. SPDX-License-Identifier: MIT
.. _adr-0007:

ADR-0007: Component targets, build options and package interface
================================================================

:Status: Proposed (implemented in PRs #145-#150, for acceptance upon maintainer approval)
:Date: 2026-12-11
:Depends on: :ref:`adr-0001`, :ref:`adr-0003`

Context
-------

:ref:`adr-0001` chooses a modular repository with a component graph but leaves
the mechanics open: how a component is declared in CMake, what a consumer
writes to request one, how a component is switched off, and what happens to
existing users of the single ``Aetherion::Aetherion`` target and the old
include paths. Implementation of that ADR needed these answers, and each is a
decision that later changes must respect.

Decision
--------

Component targets
  Each component is one CMake target ``Aetherion<Name>`` with the alias
  ``Aetherion::<Name>`` and the export name ``<Name>``, created through the
  helper in ``cmake/AetherionComponents.cmake``. A component with sources is a
  static library (shared when ``AETHERION_BUILD_SHARED`` is set); a header-only
  component is an ``INTERFACE`` library. The components are Math, Environment,
  Dynamics, Estimation, Replay and FMU, with the dependency direction
  Math <- Environment <- {Dynamics, Estimation} <- Replay. FMU is independent of
  Dynamics and Estimation. Namespaces do not follow the targets; they are
  unchanged.

Aggregate kept
  ``Aetherion::Aetherion`` remains, as an ``INTERFACE`` target that links the
  components (Dynamics only when it is built). Existing consumers keep
  working. New code links the narrowest component it needs; no component links
  the aggregate.

Compatibility headers
  A header that moves to a component keeps a forwarding header at its old path.
  A moved type whose namespace changes keeps an alias in the old namespace
  (for example ``Aetherion::Estimation::SE23`` aliases
  ``Aetherion::ODE::RKMK::Lie::SE23``). The SE_2(3) group lives in
  ``Aetherion::ODE::RKMK::Lie`` next to SO(3) and SE(3), because
  :ref:`adr-0003` makes Math the single owner of the group primitives.

Switching Dynamics off
  ``AETHERION_BUILD_DYNAMICS`` (default ON) controls the Dynamics component. When OFF it
  also turns off ``AETHERION_BUILD_SIMULATION``, ``AETHERION_BUILD_FMUS`` and
  ``AETHERION_BUILD_EXAMPLES`` with a status message, skips the tests that need
  Dynamics, and does not download or configure ecos. The result is an
  estimator-only tree.

Package interface
  ``find_package(Aetherion COMPONENTS ...)`` accepts Math, Environment,
  Estimation, Replay, Dynamics and FMU. ``Aetherion_<C>_FOUND`` reflects the
  imported target, ``OPTIONAL_COMPONENTS`` skips a component the installation
  lacks, and an unknown component name fails with a message that lists the
  known ones. ``FindAetherion.cmake`` forwards components to the Config package
  and, for installs without one, builds imported targets from the installed
  libraries.

Alternatives and consequences
-----------------------------

* One monolithic target with options: rejected, because a consumer could not
  state which part it needs and optional dependencies stayed global.
* Namespaces per component: rejected for now, because it would change every
  caller for no isolation the targets do not already give.
* Dropping the aggregate: rejected, because existing consumers and FMU
  projects link it. It can be deprecated once the components are established.

Every new component adds an export and a ``find_package`` entry, and the
aggregate and forwarding headers add transitional maintenance. In return, an
estimator-only consumer needs neither Dynamics, Serialization, FMU support nor
the simulation layer.

Acceptance and enforcement
--------------------------

* An estimator-only tree configures, builds and passes its tests with
  ``AETHERION_BUILD_DYNAMICS=OFF`` on a checkout without submodules
  (:ref:`adr-0008`).
* A relocated installation of both the full and the Dynamics-off
  configuration builds external consumers; ``COMPONENTS Dynamics`` is rejected
  by the Dynamics-off installation and skipped when optional.
* Forwarding headers and aliases have a test that includes the old path and
  checks type identity.
* Pending: MSVC and shared-library evidence, as listed in :doc:`evidence`.
