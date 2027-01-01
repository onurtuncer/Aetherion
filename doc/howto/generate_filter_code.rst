.. SPDX-License-Identifier: MIT

.. _howto_generate_filter_code:

How to generate the flight filter's C code and its golden vectors
=================================================================

This turns the reference filter into plain C for a flight computer, and records a run that the
embedded filter can be checked against. What the files contain is in :doc:`../codegen`; a worked
case is in :doc:`../codegen_case_study`.

1. Build with CppADCodeGen
--------------------------

CppADCodeGen is an optional, host-side dependency (vcpkg manifest feature
``codegen``), selected by ``AETHERION_WITH_CPPADCG``. The ``release`` and
``gcc-release`` presets turn it on:

.. code-block:: console

   cmake --preset=release
   cmake --build --preset=release --target generate_ekf_c generate_golden_vectors

Without vcpkg, put CppADCodeGen 2.5.0 on ``CMAKE_PREFIX_PATH`` and configure
with ``-DAETHERION_WITH_CPPADCG=ON``. It needs ``AETHERION_WITH_AD=ON`` too; the
generated C does not (:doc:`build_without_ad`). CppADCodeGen is linked by the generator
and its tests only, never by the ``Aetherion`` library, the examples or the
FMUs. On MSVC the generator includes a source-generation subset of
CppADCodeGen (``tools/estimator_codegen/CppADCodeGenCore.h``) because
``<cppad/cg.hpp>`` 2.5.0 does not compile there.

``generate_golden_vectors`` needs no CppADCodeGen and is built in every test
build.

The generators are host tools and live in ``tools/estimator_codegen`` (ADR-0001,
step 4); the tests that run them stay in ``tests/Estimation/codegen``. The
target names and command lines are unchanged. The generators link
``Aetherion::Estimation`` (through the ``aetherion_estimator_maps`` interface
target) and CppADCodeGen; configuration fails if they reach ``Aetherion::Dynamics``,
the aggregate or the FMI infrastructure.

2. Generate the C for a configuration
-------------------------------------

Write the banner your project wants at the top of the files (plain text, one
line per line; it becomes a C comment), then run the generator from the build
tree:

.. code-block:: console

   generate_ekf_c --out <dir> --banner <banner.txt> \
                  --generator-commit <aetherion sha> --cppadcg-version 2.5.0

This gives the default filter. For another configuration, error convention or prefix, see
:ref:`codegen-options`.

It writes ``<dir>/<stem>.c`` and ``<dir>/<stem>.h`` and prints, per function,
the tape size, the number of temporaries and the bytes of C.

3. Compile and call the functions
---------------------------------

The C file needs only ``<math.h>`` and the header; it is C99 and uses no heap.
A prediction and a GNSS position update look like this; ``P`` and the
covariance algebra are the caller's:

.. code-block:: c

   #include <string.h>

   #include "aeth_ekf.h"

   double x[AETH_EKF_STATE_DIM];              /* nominal state */
   double frame[AETH_EKF_FRAME_DIM];          /* LCI origin and rotation */
   double qc_diag[AETH_EKF_NOISE_DIM];        /* continuous noise PSD diagonal */

   void predict(const double gyro[3], const double accel[3], double dt)
   {
       double in[AETH_EKF_TRANSITION_N_IN];
       double x1[AETH_EKF_PROPAGATE_N_OUT];
       double out[AETH_EKF_TRANSITION_N_OUT];
       /* The transition inputs begin with the propagate inputs. */
       memcpy(in + AETH_EKF_TRANSITION_IN_STATE, x, sizeof x);
       memcpy(in + AETH_EKF_TRANSITION_IN_GYRO, gyro, 3 * sizeof(double));
       memcpy(in + AETH_EKF_TRANSITION_IN_ACCEL, accel, 3 * sizeof(double));
       in[AETH_EKF_TRANSITION_IN_DT] = dt;
       memcpy(in + AETH_EKF_TRANSITION_IN_FRAME, frame, sizeof frame);
       memcpy(in + AETH_EKF_TRANSITION_IN_QC_DIAG, qc_diag, sizeof qc_diag);

       aeth_ekf_propagate(in, x1);
       aeth_ekf_transition(in, out);
       /* Phi = out + AETH_EKF_TRANSITION_OUT_PHI, Qd = out + ..._OUT_QD:
          P <- Phi P Phi^T + Qd, in the embedded filter's covariance form. */
       memcpy(x, x1, sizeof x);
   }

   void update_gnss_position(const double y_lci[3], const double cov_lci[9])
   {
       double in[AETH_EKF_GNSS_POSITION_N_IN], out[AETH_EKF_GNSS_POSITION_N_OUT];
       memcpy(in + AETH_EKF_GNSS_POSITION_IN_STATE, x, sizeof x);
       memcpy(in + AETH_EKF_GNSS_POSITION_IN_Y, y_lci, 3 * sizeof(double));
       memcpy(in + AETH_EKF_GNSS_POSITION_IN_MEAS_COV, cov_lci, 9 * sizeof(double));
       aeth_ekf_gnss_position(in, out);
       /* z, H, R at out + ..._OUT_Z, _OUT_H, _OUT_R. Compute K and delta = K z,
          then x <- aeth_ekf_retract([x, delta]) and update P. */
   #ifdef AETH_EKF_COVARIANCE_RESET
       /* Last, with the same delta: aeth_ekf_covariance_reset(delta, J), then
          F <- J F for a covariance factor or P <- J P J^T. J is the identity
          outside the 9 x 9 navigation block. After every applied update; not
          after a rejected one. */
   #endif
   }

The generated functions evaluate both sides of every small-angle switch and
select one with an ``if``; both sides are finite everywhere they are
evaluated (see the ``CondExp`` lesson in :doc:`../sensor_fusion`), so no input
the reference filter accepts produces a NaN in a dead branch.

Before using the code, compare its hash with the one in the golden vectors
and refuse to run on a mismatch: ``AETH_EKF_CONFIG_HASH`` must equal the
``hash`` line of the file.

4. Produce the golden vectors
-----------------------------

.. code-block:: console

   generate_golden_vectors --out data/Estimation/GoldenVectors \
                           [--config nav-baro-gnss16|nav-baro-gnss-mag19] [--convention ri|li] \
                           [--reset none|full] [--gnss-update single-pass|relinearised] \
                           [--duration 1.0]

writes ``<config>_<convention>.txt``, or ``<config>_<convention>_reset.txt`` for
the filter with the covariance reset, or
``<config>_<convention>_reset_relinearised.txt`` for the default filter, which
also linearises GNSS updates twice, for example
``data/Estimation/GoldenVectors/nav-baro-gnss16_right-invariant.txt``. The
sequence drives the reference filter through every call it has:

* the banking, pitching synthetic truth of the estimator tests
  (``tests/Estimation/SyntheticTruth.h``) from :math:`t = 20` s, in an LCI
  frame at 41.1 N, 29.0 E;
* a large initial error (2, -1.5 and 4 degrees of attitude, about 1 m/s and
  8 m), so the first updates make large corrections;
* an IMU at 100 Hz with constant bias and white noise at the replay's default
  densities;
* GNSS position and velocity at 10 Hz with a full 3 x 3 covariance, whose
  validity times fall inside an IMU interval, so the predict is split there
  as the replay harness does;
* a barometer at 25 Hz with a 5 m bias.

The inputs are drawn by the tool (a fixed seed and a platform-independent
Gaussian); the outputs are whatever ``InvariantEKF<double, C>`` computes from
them. The files are committed. Regenerate them only when the reference filter
changes deliberately, and say so: Hemerion's replay test reads them.

5. Check your implementation
----------------------------

Replay the inputs of the file through your filter, starting from its ``initial`` line, and
compare after every call. The comparison rule and the tolerances are in
:ref:`codegen-tolerances`.

Record a long run
-----------------

``--duration`` takes seconds. The committed files are 1 s (155 records). A
longer run exercises what a second cannot: weakly observable states, whose
variance moves over tens of seconds, and rounding that accumulates. For
example

.. code-block:: console

   generate_golden_vectors --out /tmp/g60 --convention ri --duration 60

writes 9300 records (about 33 MB). Do not commit it; pass it to the replay
under test instead (Hemerion's ``test_hemerion_gnc_replay`` takes the file as
``argv[1]``). Compare a long run in :math:`\sigma`-normalised terms (the
deviation of each state divided by the reference's own standard deviation
for it, the covariance entry by entry relative to
:math:`\sqrt{P_{ii}P_{jj}}`), not against the absolute tolerances of the 1 s
file, which were set for a different thing: they check that two
implementations compute the same arithmetic, not that they stay close for a
minute.

A long golden is only as good as the reference that wrote it. Before
v0.19.1 the 60 s file recorded a square-root covariance whose accelerometer-bias
variance was off by up to 1.6 times, because the covariance factorisation
dropped small variances (:ref:`sensor-fusion-sqrt-covariance`). If a long
replay shows a disagreement that persists across precisions of the
implementation under test (float32, double and long double all agree with
each other and not with the reference), suspect the reference and check it as
in the next section.

Check the reference against a wide recursion
--------------------------------------------

The covariance recursion is linear in :math:`P` given
:math:`\Phi_k, Q_{d,k}, H_k, R_k`. Those matrices are what the filter itself
produced, so a second recursion on the same matrices in a wider type is an
independent check of the *covariance arithmetic* (factorisation, QR,
update), isolated from the model and from the state. It does not check the
matrices themselves.

Procedure, as used on 2026-12-03:

1. In a scratch copy of ``EKF.h`` (never committed), keep a ``__float128``
   copy ``Pq`` of the covariance. At ``initialise`` set it from :math:`P_0`.
2. After each predict set :math:`P_q \leftarrow \Phi P_q \Phi^{\mathsf T}
   + Q_d`, with :math:`\Phi` and :math:`Q_d` converted from the filter's
   double values.
3. At each update run the Joseph update on :math:`P_q` in quad, using the
   filter's :math:`H` and :math:`R`; the gain comes from :math:`P_q` itself
   (invert :math:`S` by Gauss-Jordan; :math:`S` is at most 3 x 3).
4. Periodically print the quad diagonal next to the filter's. Agreement to
   about :math:`10^{-6}` relative after 60 s is the target; the
   weakly observable entries (accelerometer-bias :math:`z`, index 14, and
   index 13 in the right-invariant run) are where an error shows first.
5. To localise a defect, restart the quad copy from the filter's own
   :math:`P` at the start of every step and record the worst relative error
   of the diagonal after the predict and after the update separately.
   Errors that do not accumulate point to the step; errors that do point to
   the recursion.

Joseph is the right shadow because, evaluated in quad, it has no rounding
to speak of and it makes no assumption about the factor of :math:`P`: whatever
form the filter uses, the answer must agree with it.

The result when this was done: the update was accurate to :math:`10^{-14}`
and the predict was not, down to the factorisation of :math:`Q_d`
(:ref:`sensor-fusion-sqrt-covariance`). ``__float128`` is a GCC/Clang
extension; on MSVC use ``boost::multiprecision::cpp_bin_float_quad``. The
whole instrument is about sixty lines.
