.. SPDX-License-Identifier: MIT
.. License-Filename: LICENSE

.. _adr-0001:

ADR-0001: Modular architecture and estimator ownership
======================================================

:Status: Accepted, implemented except Hemerion's integration gate (see :doc:`evidence`)
:Date: 2026-12-08
:Baseline: Aetherion main, eb787c237c9a843131cdfef074f4dac96b9af1dc
:Scope: Aetherion and its integration contract with Hemerion

Context
-------

Aetherion contains the shared Lie-group and spatial algebra, flight dynamics,
environment and coordinate models, an invariant reference EKF, replay tools,
and an optional host-side C code generator. Hemerion contains the sensor
drivers and models, a fixed-size embedded estimator, and the co-simulation
and real-time execution infrastructure. The estimator and dynamics already
share mathematical and environmental primitives.

At the baseline, the estimation tests and code-generation executables link
against the single Aetherion library target. Estimator headers also include
SO(3) primitives under the ODE/RKMK hierarchy. The installed package
unconditionally includes the FMU helper. A separate estimator repository
would therefore not by itself create a clean dependency boundary: it would
either depend on the existing dynamics package, duplicate common primitives,
or require a third foundational repository with its own versioning.

The original ownership and licensing decisions in
`TODO-sensor-fusion.md <https://github.com/onurtuncer/Aetherion/blob/main/TODO-sensor-fusion.md>`_
and the corresponding
`Hemerion roadmap <https://github.com/onurtuncer/Hemerion/blob/main/TODO-sensor-fusion.md>`_
remain binding. Numerical consistency work (issue
`#139 <https://github.com/onurtuncer/Aetherion/issues/139>`_) is independent
of this structural decision.

Decision
--------

Keep the reference estimator in Aetherion. Make dynamics and estimation
sibling library components within a single repository and release train.
Separate compile/link dependencies from repository ownership. Do not create
a separate estimator or mathematics repository at present.

The target architecture is a directed acyclic graph. An arrow below means
"depends on", not the direction of generated artifact delivery.

.. graphviz::

   digraph architecture {
       rankdir=BT;
       node [shape=box];
       subgraph cluster_aetherion {
           label="Aetherion (MIT)";
           math [label="Math"];
           env [label="Environment"];
           daveml [label="DAVEML"];
           dyn [label="Dynamics"];
           est [label="Estimation"];
           fmu [label="FMU infrastructure"];
           plants [label="Plant FMUs"];
           codegen [label="Host code generator"];
           replay [label="Replay and validation"];
           aggregate [label="Legacy aggregate target"];
           env -> math;
           dyn -> math;
           dyn -> env;
           daveml -> math;
           dyn -> daveml;
           est -> math;
           est -> env;
           plants -> dyn;
           plants -> fmu;
           codegen -> est;
           replay -> est;
           aggregate -> dyn;
           aggregate -> est;
       }
       subgraph cluster_hemerion {
           label="Hemerion (GPL-3.0-only)";
           host [label="Host co-simulation"];
           embedded [label="Embedded estimator"];
           generated [label="Generated C / configuration"];
           embedded -> generated;
       }
       host -> plants [label=" runtime / host"];
       generated -> codegen [style=dashed, label=" provenance only"];
   }

Dashed arrows denote artifact provenance rather than build-time linking.
Replay consumes versioned data files, never Hemerion source or libraries.
The graph omits third-party dependencies and optional integration targets.

Component contracts
~~~~~~~~~~~~~~~~~~~

.. list-table::
   :header-rows: 1
   :widths: 28 40 32

   * - Proposed CMake target
     - Responsibility
     - Allowed internal dependencies
   * - ``Aetherion::Math``
     - SO(3), SE(3), SE_2(3), spatial algebra, scalar abstractions, generic
       Lie-group differential operators and numerical primitives.
     - None.
   * - ``Aetherion::Environment``
     - Coordinate and reference-frame transformations, gravity, atmosphere.
     - Math.
   * - ``Aetherion::DAVEML``
     - DAVE-ML import, evaluation and check cases, for any vehicle. Added by
       :ref:`adr-0015`.
     - Math.
   * - ``Aetherion::Dynamics``
     - Rigid-body dynamics, vehicle models, aerodynamics, integrators and
       dynamics-specific serialization.
     - Math, Environment, DAVEML.
   * - ``Aetherion::Estimation``
     - State blocks, invariant error conventions, process and measurement
       models, covariance transport and filtering.
     - Math, Environment.
   * - ``Aetherion::FMU``
     - Optional FMI packaging infrastructure and wrapper dependencies.
       Concrete plant/estimator adapters are consumers of this infrastructure.
     - No dependency on a specific plant or estimator.
   * - ``Aetherion::Aetherion``
     - Existing compatibility target for existing consumers.
     - Component targets needed to preserve the existing public contract.

The target names are the public architectural contract; the implementation
may use INTERFACE, STATIC or SHARED targets as appropriate. In particular,
a header-only component need not produce an artificial binary. The aggregate
must not become a dependency of any constituent component. The optional
FMU adapters may link Dynamics or Estimation as needed, but neither core
component may link FMU infrastructure.

Math must not include Environment, Dynamics, Estimation, FMU or application
headers. Move shared Lie primitives currently housed under ODE/RKMK into
the foundational layer, retaining forwarding headers for existing public
include paths. The same rule applies to SE_2(3) primitives currently housed
under Estimation. Extract only demonstrably shared primitives; do not turn
Math into an unstructured collection of utilities.

Environment owns reusable geodesy, gravity and atmospheric calculations.
Navigation-specific frame policy and measurement semantics remain in
Estimation. Vehicle-specific truth, sensor simulation, replay and
application orchestration do not belong in the generic mathematical core.

Build and package contract
~~~~~~~~~~~~~~~~~~~~~~~~~~

After migration, a consumer shall be able to configure and build only the
estimator and its transitive foundations, without building flight dynamics,
plant FMUs, co-simulation, examples, or the optional code-generation tool.

.. code-block:: cmake

   find_package(Aetherion CONFIG REQUIRED COMPONENTS Estimation)
   target_link_libraries(my_navigation_system PRIVATE Aetherion::Estimation)

This is the intended future API, not a claim about the current package.
Implement component selection, dependency discovery and relocatable exports
together; merely adding aliases to the monolithic target is insufficient.
Retain the existing no-components package discovery, public headers,
``Aetherion::Aetherion`` and legacy build-tree target compatibility through
the migration. Do not duplicate compiled object definitions when composing
the aggregate. Preserve static/shared build behavior and test downstream
linkage.

Eigen and CppAD may remain host-side dependencies wherever required by
public headers or implementation. Declare each dependency at the narrowest
correct scope. CppADCodeGen is strictly an optional host-tool dependency;
FMI, ecos and MATLAB/Simulink are not requirements for estimator-only
configuration, build, installation or consumption.

Ownership across repositories
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~

Aetherion is the authoritative source of the mathematical models,
configuration descriptors, convention and frame definitions, Jacobians,
covariance-reset mathematics, double-precision reference filter, generator
and golden vectors. Hemerion owns sensor simulation and drivers,
time stamping, scheduling, delayed-measurement buffering and replay,
embedded memory policy, fixed-size flight estimator and target qualification.

Aetherion shall not depend on Hemerion at configure, build, link, test or
runtime. Cross-repository verification data can be imported as pinned logs
or immutable artifacts through documented schemas; their production must
not be required to build or test Aetherion. Host integration in Hemerion may
consume Aetherion FMUs or SDK targets. The embedded target consumes generated
C and its configuration metadata, not Aetherion's host library, Eigen,
CppAD or CppADCodeGen.

There must be a single authoritative definition of each model, Jacobian,
coordinate convention and configuration. Generated copies and intentionally
independent verification implementations are not competing sources of truth.
Do not hand-edit generated C. Record generator commit, tool version,
configuration hash and artifact provenance; refuse incompatible artifacts.
If reset policy or another numerical contract changes, explicitly version
the contract and regenerate and requalify the consumer artifacts.

Preserve the existing licensing policy: Aetherion remains MIT; generated
estimator C is confined to build trees and delivery to Hemerion under its
existing GPL-3.0-only policy, never committed, installed or shipped by
Aetherion. The generator source and golden data remain in Aetherion.
This ADR does not reinterpret the generator's output license.

Reference versus embedded covariance implementation
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~

The current independent Eigen reference and fixed-size Hemerion covariance
recursions are deliberate verification diversity. Their formulas,
conventions and expected results are governed by the same mathematical
contract and golden vectors. Do not prematurely merge these implementations
or introduce a mandatory Eigen dependency on target.

Once long-duration equivalence and numerical consistency have been
established, a separate ADR may consider sharing the algorithm via a
lightweight scalar/matrix policy or generated kernels. Such a proposal must
demonstrate no heap allocation on target, equivalent precision and
conditioning, acceptable runtime and stack use, no licensing regression,
and retained independent verification. The present ADR does not select
a new embedded linear algebra backend.

Alternatives considered
-----------------------

* Retain one monolithic library: lowest immediate effort, but poor isolation
  of optional dependencies and no independently consumable estimator.
* Move the estimator to its own repository now: clearer repository name
  but forces a dependency on Aetherion or extraction/duplication of shared
  code; adds coordinated releases and risk of circular dependencies.
* Extract Math and Estimation into separate repositories now: maximizes
  theoretical reuse, but adds three-way version coordination before there
  is demonstrated independent demand.
* Chosen: a modular Aetherion repository with explicit CMake components,
  single-source mathematics and one-way Hemerion integration.

Consequences
------------

The estimator becomes independently consumable without losing shared code
or adding repositories. Aetherion retains one release, documentation and
CI system. Component boundaries increase the number of CMake exports and
require deliberate include and dependency checking. The compatibility
aggregate and forwarding headers add transitional maintenance. Independent
embedded covariance code remains a consciously accepted duplication for
verification, not an invitation to duplicate model definitions.

Revisit repository extraction only when independent consumers, release
cadences or governance demonstrably require it and the component DAG is
already enforced. Repository extraction must not be a prerequisite for
modularity.

Implementation sequence
-----------------------

1. Inventory include and link dependencies, existing public headers,
   build options and consumer tests. Record the baseline target graph
   and numerical evidence.
2. Extract foundational Math and Environment targets with compatibility
   forwarding headers. Preserve algorithms and floating-point behavior.
3. Introduce Dynamics and Estimation as sibling targets, with the legacy
   aggregate and component-aware installation/export. Remove dependency
   on the aggregate from estimator-only tests.
4. Separate optional FMI infrastructure and concrete FMU adapters. Move
   the estimator generator from tests to a dedicated host-tool directory,
   retaining its CLI and the existing artifact publication safeguards.
5. Add isolated build/install consumers and automated dependency guards.
   Preserve existing integration and reference evidence.
6. Coordinate any Hemerion-facing changes separately; do not combine
   architecture-only commits with changes to estimator tuning, covariance
   mathematics, or integrator algorithms. Issue #139 may proceed in parallel
   with explicit baselines and separate review.

Acceptance evidence
-------------------

The decision is implemented only when all of the following have reproducible
evidence, not merely matching target names:

* Configure/build/test an estimator-only tree on GCC/Linux and MSVC/Windows,
  with FMU, dynamics, examples, simulation and codegen disabled, and without
  downloading or configuring their optional dependencies.
* Install to a temporary prefix, relocate the prefix, and build an external
  CMake consumer requesting only Estimation. Repeat for Dynamics. Verify
  neither component depends on the other, directly or transitively.
* Automated include-boundary and CMake dependency checks reject forbidden
  edges, including dependencies on the aggregate and any cycle. Include
  negative tests proving the checks detect a deliberately forbidden edge.
* Existing consumers using the aggregate, public include paths, static/shared
  builds and FMU generation still work. Existing examples and integration
  tests remain green.
* Reference dynamics, estimator tests, Jacobians and golden vectors agree
  with the pinned baseline under existing numerical tolerances. Architecture
  changes do not silently alter numerical results or the configuration hash.
* Generated C and golden-vector provenance remain reproducible; no generated
  C is installed or published from Aetherion. Hemerion's pinned replay and
  target build remain valid without new host-library dependencies.
* Document the component graph, public CMake usage and ownership boundaries
  in Sphinx. Record links to CI runs, consumer tests and any approved
  deviations in the implementation PRs.

Related documents
-----------------

* :doc:`../sensor_fusion`
* :doc:`../codegen`
* :doc:`../software_impl`
* :doc:`../fmus`

