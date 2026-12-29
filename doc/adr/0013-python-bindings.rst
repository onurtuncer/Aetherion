.. SPDX-License-Identifier: MIT
.. _adr-0013:

ADR-0013: Python bindings and scientific computing interoperability
===================================================================

:Status: Proposed
:Date: 2026-12-29
:Depends on: :ref:`adr-0001`, :ref:`adr-0002`, :ref:`adr-0011`, :ref:`adr-0012`

Context
-------

A researcher should be able to trim an aircraft, run a trajectory and
check an elevator sensitivity in one notebook. Reimplementing the
integrator in Python would introduce another set of conventions and a
second numerical implementation to qualify. The existing C++ package,
estimator-only build and FMU consumers must remain usable independently.

Decision
--------

Provide an optional Python package named ``aetherion``, subject to
distribution name availability. Use nanobind for a narrow compiled
extension and scikit-build-core for packaging. Build it only when
``AETHERION_BUILD_PYTHON`` is enabled, off by default. Keep Python,
nanobind and NumPy out of public C++ headers and downstream CMake
requirements. Link to the same component targets as native consumers.

Expose model factories, trim, state construction and local coordinates,
then step and batched simulation. Add linearization only after the native
contract passes its verification suite. The first reference workflow is
the F-16 at trim. This sketch illustrates the proposed API.

.. code-block:: python

   import aetherion as ae
   import numpy as np

   model = ae.examples.f16()
   trim = model.trim(altitude_m=3000.0, airspeed_mps=150.0)
   step = model.step(trim.state, trim.controls, dt_s=0.01,
                     linearize=True, parameters=())
   lin = step.require_linearization()
   du = np.zeros(lin.B.shape[1])
   du[lin.controls.index("elevator_rad")] = 1e-4
   predicted_delta = lin.B @ du

Here ``predicted_delta`` is a tangent vector based at ``step.state``.
The tutorial must compare it with a second simulation using the perturbed
control and the native local difference. Supply a smooth operating point
and explain the failure at a nondifferentiable table knot.

Data and execution contract
---------------------------

* Use named, unit-bearing inputs and declare frames, time origin,
  quaternion order and direction. Expose native retract and local
  difference operations. Publish the ordered tangent, control and
  parameter layouts with each linearization.
* For :math:`N` intervals return :math:`N+1` times and states, including
  the initial state. Controls have shape ``(N, m)``. Dense sensitivities
  have shapes ``(N, d, d)``, ``(N, d, m)`` and ``(N, d, r)`` for tangent,
  control and selected parameter dimensions :math:`d,m,r`. An empty
  selection has zero columns. Keep stored state width separate from
  tangent dimension.
* Start with owned NumPy float64 results. Validate input shape, dtype,
  finiteness and layout. Reject incompatible arrays with a specific
  error or offer an explicit conversion. Never return a view into
  reusable solver scratch space. Do not promise zero-copy operation.
* Run trajectory loops in C++. Release the GIL only while operating on
  native data with safe ownership. Isolate mutable workspaces per call
  and reject unsupported concurrent use of a shared solver. No Python
  callback in the inner loop of the first implementation.
* Map invalid inputs and failed primal solves to distinct exceptions
  with step index, time and available diagnostics. Preserve a valid
  primal result when only differentiation fails. Accessing unavailable
  derivatives raises a typed exception with the native failure reason.
* Offer forward and transpose actions for SciPy linear operators without
  requiring dense matrices. Keep SciPy, plotting and notebooks optional.
  Defer JAX transformations until tracing, batching and differentiation
  semantics have separate tests.

Alternatives and consequences
-----------------------------

A ctypes interface would first require a stable C ABI. Pybind11 is a
viable fallback if packaging tests expose a blocking nanobind limitation.
One binding backend keeps ownership and exception rules consistent.
Native wheels add release work and require a review of bundled libraries,
model data and redistribution terms before publication.

Acceptance evidence required
----------------------------

#. With bindings disabled, build and consume the installed C++ package
   and run estimator-only CI without binding dependencies.
#. Build wheels for the declared CPython and platform matrix. Target
   Linux, Windows and macOS. Install each in a clean environment outside
   the source tree and load packaged data without a compiler or checkout.
#. Compare trim, trajectory, tangent differences and derivative actions
   with pinned C++ fixtures under the same tolerances. Exercise wrong
   shapes, noncontiguous inputs, expired owners, solver failure and
   derivative-only failure.
#. Run the example as a notebook in CI. Include a SciPy least-squares
   example with a native Jacobian, a forward/reverse pairing check and
   a timing comparison of batched and repeated single-step calls.
