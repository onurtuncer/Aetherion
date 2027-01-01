.. SPDX-License-Identifier: MIT

Introduction and overview
=========================

Aetherion simulates the flight of aircraft, rockets and satellites in six degrees of freedom. It is
checked against the published reference runs of NASA, and it contains the reference filter for the
flight computer project `Hemerion <https://github.com/onurtuncer/Hemerion>`_.

Where to start
--------------

.. list-table::
   :header-rows: 1
   :widths: 50 50

   * - You want to
     - Go to
   * - see it run
     - :doc:`tutorials/first_simulation`, :doc:`tutorials/first_orbit`
   * - use it in your own program
     - :doc:`howto/use_installed_package`
   * - use a model in another tool
     - :doc:`howto/run_fmu`
   * - know how far to trust it
     - :doc:`examples/index`
   * - find your way in the code
     - :doc:`software_impl`

The formulation in short
------------------------

The equations of motion are written in **spatial vector algebra** (SVA). The reasons are in
:doc:`sva_basics`, the full formulation in :doc:`kinematics_forces_dynamics`, and the symbols in
:doc:`nomenclature`.

All equations are written in a global **inertial** frame :math:`W`.
Therefore, Earth’s rotation influences only the atmospheric velocity,
not the equations of motion themselves. This preserves the standard
Featherstone free-body form.

The body frame is denoted :math:`B`, with its origin at the
center-of-mass (CoM) of the flying body for convenience.

The state vector is

.. math::

   x(t)
   = \left( \mathbf{p}_W(t),\; q_{WB}(t),\;
     \boldsymbol{\omega}_B(t),\;
     \mathbf{v}_B(t),\; m(t) \right),

where

- :math:`\mathbf{p}_W(t)` is the position of the CoM in the inertial frame,
- :math:`q_{WB}(t)` is the orientation quaternion of the body frame with
  respect to the inertial frame,
- :math:`\boldsymbol{\omega}_B(t)` and :math:`\mathbf{v}_B(t)` are angular
  and linear velocity vectors expressed in the body frame,
- :math:`m(t)` is the vehicle mass.
