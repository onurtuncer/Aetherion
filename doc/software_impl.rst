.. SPDX-License-Identifier: MIT

How the code is organised
=========================

Aetherion is a C++23 library with a few programs around it. This page is a map: which part does
what, and why the borders are where they are. The decision behind it is :ref:`adr-0001`.

The components
--------------

.. graphviz::
   :caption: An arrow means "uses"

   digraph Components {
     graph [rankdir=BT fontname="sans-serif" fontsize=11]
     node  [shape=box style="filled,rounded" fontname="sans-serif" fontsize=10 fillcolor="#ECFDF5" color="#059669"]
     Environment -> Math
     DAVEML -> Math
     Dynamics -> Environment
     Dynamics -> DAVEML
     Estimation -> Environment
     Replay -> Estimation
     Simulation -> Dynamics
     FMU -> Dynamics
   }

.. list-table::
   :header-rows: 1
   :widths: 24 30 46

   * - Target
     - Headers
     - What it does
   * - ``Aetherion::Math``
     - ``Math``, ``Spatial``
     - Lie groups, spatial vectors and matrices
   * - ``Aetherion::Environment``
     - ``Environment``, ``Coordinate``
     - Atmosphere, gravity, magnetic field, Sun and Moon, frames and geodesy
   * - ``Aetherion::DAVEML``
     - ``Serialization/DAVEML``
     - Reads and evaluates DAVE-ML models
   * - ``Aetherion::Dynamics``
     - ``RigidBody``, ``FlightDynamics``, ``Aerodynamics``, ``ODE``, ``Serialization``
     - Equations of motion, force policies, integrators, trim, initial conditions
   * - ``Aetherion::Estimation``
     - ``Estimation``
     - The reference navigation filter
   * - ``Aetherion::Replay``
     - ``Estimation/Replay``
     - Runs that filter on recorded flights
   * - ``Aetherion::Simulation``
     - ``Simulation``
     - Command line, logging and output for the example programs
   * - ``Aetherion::FMU``
     - ``src/FMU``
     - The plants and the autopilot as FMUs

``Aetherion::Aetherion`` is all of the library components together. Link it if you do not care.

Why the filter does not know the dynamics
-----------------------------------------

The estimator is the specification of software that flies. It must build without the simulator, so
that nothing in it can depend on how a flight was simulated. Scripts in ``tools/architecture``
check every include and every link, and CI fails on a forbidden one.

One scalar type everywhere
--------------------------

Models are templates on their scalar type. With ``double`` they run; with ``CppAD::AD<double>``
they record a tape that gives exact derivatives, which the implicit integrator, the trim solver and
the linearisation use (:ref:`adr-0004`). That is why most of the library is in headers.

Policies for the forces
-----------------------

``VectorField<Gravity, Aero, Propulsion, Mass>`` puts an aircraft, a rocket or a satellite together
from independent parts, chosen at compile time. A new force is a new policy and no change to the
equations of motion. The list of policies is in :doc:`api` and :doc:`gravity_models`.

Around the library
------------------

.. list-table::
   :header-rows: 1
   :widths: 28 72

   * - Directory
     - Contents
   * - ``src/Examples``
     - The NASA check cases, the orbit of the tutorial and the filter replay
   * - ``src/FMU``
     - Sources of the FMUs (:doc:`fmus`)
   * - ``tests``
     - Unit and validation tests, with the scripts that made their reference values in ``data``
       directories
   * - ``data``
     - NASA reference runs, DAVE-ML models, ephemerides, golden vectors
   * - ``tools``
     - Code generator, PX4 bridge, ephemeris tool and the checks that CI runs
   * - ``benchmarks``
     - Timing programs (:doc:`benchmarks`)
   * - ``scripts``
     - Plots and tables of the validation
