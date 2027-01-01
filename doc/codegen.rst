.. ------------------------------------------------------------------------------
.. Project: Aetherion
.. Copyright (c) 2025-2026, Onur Tuncer, PhD, Istanbul Technical University
..
.. SPDX-License-Identifier: MIT
.. License-Filename: LICENSE
.. ------------------------------------------------------------------------------

.. _codegen:

Generated filter code and golden vectors: reference
===================================================

.. contents::
   :local:
   :depth: 2

The double-precision reference filter (``InvariantEKF`` in
``Aetherion/Estimation/EKF.h``) is the specification of the estimator. A
flight computer cannot run it: it is templated C++ on dynamic Eigen matrices
and CppAD. Step 8 of the sensor-fusion plan provides the two artefacts that
carry the specification to embedded code:

* a **generator** (``generate_ekf_c``) that writes the filter's model
  functions for one vehicle configuration as plain C, together with a header
  that carries the error-state dimension, the block offsets and the
  configuration hash;
* **golden vectors**: a recorded run of the reference filter, inputs and
  outputs, with the tolerances an implementation is held to and the same
  hash.

The theory behind the functions (the group :math:`SE_2(3)\times\mathbb{R}^7`,
the LCI frame, the error conventions, the process and measurement models) is
in :doc:`sensor_fusion`. To generate the code, see :doc:`howto/generate_filter_code`.

.. important::

   **Generated C is never published from this repository.** CppADCodeGen is
   dual-licensed EPL-1.0 or GPL-3.0 and makes no statement about the code it
   generates. Generated C and headers therefore exist only in build trees:
   they are not committed here, not installed and not part of a release, and
   the generator executable is not shipped either. They are delivered to
   Hemerion, which checks them in under its own licence and banner. What this
   repository keeps, under MIT, is the generator source and the golden vectors
   (data). The CTest check ``estimation_generated_code_not_published`` enforces
   this (see :ref:`codegen-not-published`).


What is generated
-----------------

For a configuration :math:`\mathcal{C}` with error dimension :math:`n` and
noise dimension :math:`m`, and one error convention (left- or
right-invariant), ``generate_ekf_c`` writes six functions, and a seventh for a
filter with the covariance reset, each with the same signature,

.. code-block:: c

   void <stem>_<name>(const double* x, double* y);

reading a flat input vector ``x`` and writing a flat output vector ``y``.
Each function is the reference filter's own model code taped with
``CppAD::AD<CppAD::cg::CG<double>>``, not a second derivation:

.. list-table::
   :header-rows: 1
   :widths: 16 38 46

   * - Function
     - Inputs (in order)
     - Outputs (in order)
   * - ``propagate``
     - state, gyro (3), accel (3), dt, frame
     - state after one IMU step (:math:`f`; ``StrapdownProcessModel::propagate``)
   * - ``transition``
     - state, gyro, accel, dt, frame, ``qc_diag`` (:math:`m`)
     - :math:`\Phi` (:math:`n\times n`), :math:`Q_d` (:math:`n\times n`) of
       ``step<C>``: the Jacobian side of :math:`f`
   * - ``gnss_position``
     - state, :math:`y` (3, LCI), measurement covariance (3 x 3, LCI)
     - innovation :math:`z` (3), :math:`H` (:math:`3\times n`), :math:`R` (3 x 3)
   * - ``gnss_velocity``
     - as ``gnss_position``
     - as ``gnss_position``
   * - ``barometer``
     - state, :math:`y` (pressure altitude, m), :math:`\sigma` (m), frame
     - :math:`z` (1), :math:`H` (:math:`1\times n`), :math:`R` (1)
   * - ``retract``
     - state, :math:`\delta` (:math:`n`)
     - state corrected by :math:`\delta` (``retract<C>``)
   * - ``covariance_reset``
     - :math:`\delta` (:math:`n`)
     - :math:`J` (:math:`n\times n`) of the covariance reset
       (``covarianceResetJacobian<C>``, :ref:`sensor-fusion-covariance-reset`);
       only with ``--reset full``

A measurement function is generated only if the configuration carries the
measurement. :math:`H` and :math:`R` are in the convention's innovation
coordinates, exactly as ``MeasurementModels<S>`` returns them, so the
covariance algebra around them is the ordinary EKF update; the generated code
does not contain it, because the numerical form of the covariance (Joseph,
UD or square root) is a step-7b decision that belongs to the embedded filter.

Packing, the same in every function:

* **state** (22): :math:`R` (body to LCI, 9, row-major), :math:`v`, :math:`p`
  (LCI), gyro bias, accelerometer bias, barometer bias. A state always holds
  every library block; which of them are estimated is the configuration's
  business.
* **frame** (12): ECI position of the LCI origin, then :math:`R_{WL}`
  (LCI to ECI, row-major). The Earth rotation angle is not an input: GNSS
  measurements enter already mapped to LCI, as at the ``InvariantEKF``
  interface.
* **matrices** are row-major everywhere.

The generated header names every offset, so the consumer never writes an
index by hand:

.. list-table::
   :header-rows: 1
   :widths: 45 55

   * - Macro
     - Meaning
   * - ``<STEM>_CONFIG_HASH``, ``_CONFIG_HASH_STRING``, ``_CONFIG_NAME``
     - FNV-1a 64 of the configuration descriptor (``Configuration::hash``)
   * - ``<STEM>_ERROR_CONVENTION``, ``_ERROR_CONVENTION_RIGHT_INVARIANT``
     - the convention the functions linearise in
   * - ``<STEM>_COVARIANCE_RESET``
     - defined, as 1, only for a filter with the covariance reset
   * - ``<STEM>_ERROR_DIM``, ``_NOISE_DIM``
     - :math:`n`, :math:`m`
   * - ``<STEM>_BLOCK_<NAME>_OFFSET``, ``_DIM``
     - each carried block's position in the error vector, in canonical order
   * - ``<STEM>_ERROR_ATTITUDE``, ``_VELOCITY``, ``_POSITION``
     - :math:`\phi`, :math:`\nu`, :math:`\rho` inside the error vector
   * - ``<STEM>_NOISE_..._OFFSET``
     - layout of the noise vector (``qc_diag``)
   * - ``<STEM>_STATE_...``, ``_FRAME_...``
     - packing of the state and the frame
   * - ``<STEM>_<FUNCTION>_N_IN``, ``_N_OUT``, ``_N_TMP``
     - sizes of ``x`` and ``y``; doubles of automatic storage used
   * - ``<STEM>_<FUNCTION>_IN_<SEGMENT>``, ``_OUT_<SEGMENT>``
     - offset of each named input and output segment

The header also repeats the configuration descriptor (the hash input) as a
comment, so a reader can see what the hash names.

Every generated file begins with the banner the caller supplies, followed by
the provenance lines: a marker line, the generator's commit, CppADCodeGen's
version, and the configuration, convention and hash.


.. _codegen-options:

Options of ``generate_ekf_c``
-----------------------------

.. code-block:: console

   generate_ekf_c --out <dir> --banner <banner.txt> \
                  --generator-commit <aetherion sha> --cppadcg-version 2.5.0 \
                  [--config nav-baro-gnss16|nav-baro-gnss-mag19] [--convention ri|li] \
                  [--reset none|full] [--gnss-update single-pass|relinearised] \
                  [--stem aeth_ekf]

* ``--banner`` is required. The generator never writes a licence of its own.
* ``--generator-commit`` and ``--cppadcg-version`` are recorded in the files;
  pass the Aetherion commit the tool was built from and the CppADCodeGen
  version of the build.
* ``--config`` names the configuration; ``nav-baro-gnss16``
  (``kNavBaroGnss16``, the default) or ``nav-baro-gnss-mag19``
  (``kNavBaroGnssMag19``, with a magnetometer: the packed state has 25 entries
  instead of 22, the magnetometer bias last).
* ``--convention`` defaults to ``kErrorConvention`` in ``Configuration.h``,
  the one the pinned hash names (left-invariant, :ref:`adr-0009`).
* ``--reset`` defaults to ``kCovarianceReset`` (``full``). It adds the
  ``covariance_reset`` function and the ``COVARIANCE_RESET`` macro, and the
  descriptor line ``reset=full``, so the hash changes. With ``none`` the
  files are what they were before the option existed; that also needs
  ``--gnss-update single-pass``.
* ``--gnss-update`` defaults to ``kGnssUpdate`` (``relinearised``,
  :ref:`adr-0010`). It adds no function: it states that the reference filter
  applies each GNSS update twice, composed of the measurement function,
  ``retract`` and ``covariance_reset``. The header gets the macro
  ``<STEM>_GNSS_UPDATE_RELINEARISED`` and the descriptor the line
  ``gnss_update=relinearised``. It needs ``--reset full``.
* ``--stem`` prefixes the file names, the functions and the macros.

Format of the golden vectors
----------------------------

Text, one item per line, comma-separated, ``#`` starts a comment. Numbers have
17 significant digits, which round-trips a double. The header gives the
format version, the configuration, the convention, the line ``reset,full`` if
the filter resets its covariance, the ``hash``, the
dimensions, one ``tolerance`` line per checked quantity, the ``frame``, the
``qc_diag`` and the ``initial`` state and covariance. Then, in call order,
each record is an input line (``predict``, ``gnss_position``,
``gnss_velocity`` or ``barometer``), for an update an ``innovation`` line
(NIS, then :math:`z`), and a ``state`` line: the state and the upper triangle
of :math:`P`, row by row, after the call. The reader, the writer and the
comparison are in ``tests/Estimation/golden/GoldenVectors.h``.


.. _codegen-tolerances:

Comparison rule and tolerances
------------------------------

Replay the file's inputs through the implementation, starting from its
``initial`` line, and compare after every call. For each quantity :math:`q`
with tolerance ``tolerance,<set>,q,abs,rel``, the largest absolute deviation
:math:`d` over the quantity's entries must satisfy

.. math::

   d \le \mathrm{abs} + \mathrm{rel}\cdot r,

with :math:`r` the largest reference entry of that state block, of :math:`z`
or of the NIS; for the covariance the test is entry by entry with
:math:`r = \sqrt{P_{ii}P_{jj}}` of the reference. A deviation that is not a
number fails. The set ``float64`` applies to a double-precision
implementation. There is no ``float32`` set yet: it waits for the step-7b
choice of covariance form.

.. list-table:: Tolerances of the ``float64`` set
   :header-rows: 1
   :widths: 30 20 20

   * - Quantity
     - abs
     - rel
   * - attitude (:math:`R` entries)
     - 1e-10
     - 0
   * - velocity (m/s)
     - 1e-9
     - 1e-10
   * - position (m)
     - 1e-8
     - 1e-10
   * - gyro bias (rad/s)
     - 1e-11
     - 1e-8
   * - accel bias (m/s²)
     - 1e-10
     - 1e-8
   * - baro bias (m)
     - 1e-9
     - 1e-8
   * - covariance
     - 0
     - 1e-8
   * - innovation
     - 1e-8
     - 1e-8
   * - NIS
     - 1e-8
     - 1e-8

The basis for these numbers is in the :doc:`case study <codegen_case_study>`: an independent
double-precision filter built on the generated C stays at least ten times
inside every one of them, and a 1e-6 relative error in every time step fails
every one of them, by factors of 9.6 to 4232.


.. _codegen-not-published:

Keeping generated code out of this repository
---------------------------------------------

In the build, ``generate_ekf_c`` runs into
``<build>/tests/Estimation/generated_ekf/`` and the C is compiled into the
test binary ``test_estimation_codegen``. Nothing installs it. The CTest test
``estimation_generated_code_not_published``
(``cmake/CheckGeneratedEstimatorCodeNotPublished.cmake``) fails if

* any file in the git index carries the marker line every generated file
  begins with, or
* any install script or install manifest of the build tree names the
  generated directories, files or generator executables.


Source files
------------

.. list-table::
   :header-rows: 1
   :widths: 50 50

   * - File
     - Role
   * - ``tools/estimator_codegen/EkfMaps.h``
     - the generated functions as maps on a scalar ``S``: layouts and the
       double reference
   * - ``tools/estimator_codegen/generate_ekf_c.cpp``
     - the generator tool
   * - ``tests/Estimation/codegen/test_EkfCodeGen.cpp``
     - generated C against the reference, CppAD and the golden vectors
   * - ``tests/Estimation/golden/GoldenVectors.h``
     - golden-vector format, reference run, comparison
   * - ``tests/Estimation/golden/generate_golden_vectors.cpp``
     - writes the golden vectors
   * - ``tests/Estimation/test_GoldenVectors.cpp``
     - the committed files against the reference filter
   * - ``data/Estimation/GoldenVectors/``
     - the golden vectors
   * - ``cmake/CheckGeneratedEstimatorCodeNotPublished.cmake``
     - the not-published check
   * - ``tools/estimator_codegen/CodeGenModels.h``,
       ``generate_estimation_cg.cpp``, and ``tests/Estimation/codegen/test_CodeGen.cpp``
     - the earlier CppADCodeGen compatibility check (process error map and
       dense Jacobians), kept as is
