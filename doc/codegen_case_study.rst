.. SPDX-License-Identifier: MIT

Case study: generated code for ``kNavBaroGnss16``
=================================================

Why the generated C can be trusted, and where the tolerances of :doc:`codegen` come from.

The first configuration, end to end: 16 error states (navigation core 9, gyro
bias 3, accelerometer bias 3, barometer bias 1), updated by GNSS position,
GNSS velocity and barometer, in both error conventions.

**Run.** Branch ``feat/ekf-codegen-golden-vectors`` from ``main`` at
``7db2b06``; Windows 11, MSVC 19.50 (x64), preset ``release`` (Ninja,
``/O2``), CppADCodeGen 2.5.0 from vcpkg. Generated in the build by the rule in
``tests/Estimation/CMakeLists.txt``, which is the same as

.. code-block:: console

   generate_ekf_c --out generated_ekf --stem aeth_ekf_ri --config nav-baro-gnss16 \
                  --convention ri --reset none --gnss-update single-pass \
                  --banner tests/Estimation/codegen/test_banner.txt \
                  --generator-commit build-tree-test --cppadcg-version 2.5.0

and the same with ``li``; the golden vectors by
``generate_golden_vectors --out data/Estimation/GoldenVectors --convention ri --reset none --gnss-update single-pass``
and ``li``, default duration 1 s.

**Configuration.** Without reset: hash ``0x9eb76d407a6991d9`` (right-invariant,
square-root covariance, the default until 2026-12-28) and
``0x157fbdc806038a01`` (left-invariant, square-root, closed-form
transition; ``0x24fa884d9f16c890`` until 2026-12-27, :ref:`adr-0009`). Until 2026-12-03 the
descriptor had no covariance line and the hashes were ``0x1e59a990edd19e83``
and ``0x9055067ccc7acb60``. Header: ``ERROR_DIM 16``, ``NOISE_DIM 13``, block offsets
nav core 0, gyro bias 9, accel bias 12, baro bias 15. With the covariance
reset the hashes are ``0x2ceb135ff9388e1a`` (right-invariant) and
``0x60a772da6d2f6872`` (left-invariant), and ``0xe5a7dd8bcdee373e`` for the
left-invariant filter with a magnetometer. With relinearised GNSS updates as
well they are ``0xb470a7f805563465`` (right-invariant),
``0x6492fbd0440d464d`` (left-invariant, the default, pinned in
``test_Configuration.cpp``) and ``0x1e66518a95f456f1`` (with a magnetometer).

**Generated sizes.** Generation takes 0.06–0.21 s per convention.

.. list-table::
   :header-rows: 1
   :widths: 22 10 10 18 18 22

   * - Function
     - in
     - out
     - tape variables RI / LI
     - temporaries RI / LI
     - bytes of C RI / LI
   * - ``propagate``
     - 41
     - 22
     - 437 / 437
     - 18 / 18
     - 5010 / 5010
   * - ``transition``
     - 54
     - 512
     - 2538 / 2124
     - 95 / 60
     - 31045 / 19343
   * - ``gnss_position``
     - 34
     - 60
     - 89 / 191
     - 0 / 3
     - 1059 / 1972
   * - ``gnss_velocity``
     - 34
     - 60
     - 89 / 191
     - 0 / 3
     - 1056 / 1971
   * - ``barometer``
     - 36
     - 18
     - 160 / 163
     - 6 / 6
     - 1623 / 1632
   * - ``retract``
     - 38
     - 22
     - 341 / 341
     - 21 / 14
     - 3825 / 3858

Files: ``aeth_ekf_ri.c`` 44 246 bytes, ``aeth_ekf_ri.h`` 5 681;
``aeth_ekf_li.c`` 34 413, ``aeth_ekf_li.h`` 5 706. Running the generator
twice gives byte-identical files. The RI ``transition`` is the largest
because the right-invariant bias coupling :math:`-\mathrm{Ad}_{\hat X}` and
the :math:`[p]_\times` terms are state-dependent; the LI GNSS functions are
larger because :math:`z = \hat R^\top(y - \hat p)` and
:math:`R = \hat R^\top \Sigma \hat R` rotate.

As a portability check, both C files compile with
``arm-none-eabi-gcc`` 14.2.1 (``-std=c99 -Wall -Wextra -Wpedantic
-Wdouble-promotion -Wconversion -O2 -mcpu=cortex-m7 -mfpu=fpv5-d16
-mfloat-abi=hard``) without a warning, to 20 384 (RI) and 17 312 (LI) bytes
of text. (The LI figure predates the closed-form transition of 2026-12-27.)

**Generated values against the double reference**
(``test_EkfCodeGen.cpp``). Every function at two points that between them
take both sides of every small-angle switch (point A: :math:`|\omega\,dt|
\approx 10^{-3}`, :math:`\delta = 0`; point B: :math:`|\omega\,dt| \approx
2\times10^{-6}`, a 0.25 rad :math:`\delta`), each in the frame the code was
taped in and in a second frame (33.9 S, 151.2 E), so no frame value is frozen
into the code. Worst relative difference per output segment:

.. list-table::
   :header-rows: 1
   :widths: 30 35 35

   * - Function
     - RI
     - LI
   * - ``propagate``
     - 4.1e-21
     - 4.1e-21
   * - ``transition``
     - 1.1e-16
     - 5.6e-24
   * - ``gnss_position``
     - 0
     - 4.9e-17
   * - ``gnss_velocity``
     - 0
     - 4.9e-17
   * - ``barometer``
     - 2.4e-16
     - 1.6e-16
   * - ``retract``
     - 0
     - 0

The bound is 1e-12. The innovation is measured relative to the size of the
inputs, because it is a difference of terms that size: the barometer's
:math:`h(x)` passes through the ECI position (about 6.4e6 m), and the
generated and reference barometer innovations differ by 9.3e-10 m, one unit
in the last place of 6.4e6 m, which is 4.5e-11 of a 20.8 m innovation.
Scaling the largest entry of a generated :math:`\Phi` by
:math:`1 + 10^{-10}` fails the check.

**Generated Jacobians against CppAD.** At point A, :math:`H` from the
generated measurement functions against ``CppAD::AD<double>`` derivatives
:math:`\partial z/\partial\delta` of the nonlinear maps (relative norm of the
difference): RI GNSS position and velocity 0, barometer 3.2e-17; LI GNSS
1.3e-16, barometer 8.8e-17. :math:`\Phi` from ``transition`` against the
AD derivative of the nonlinear error map over one step: 2.8e-7 (RI) and
below 1e-10 (LI). The RI difference is the discretisation of the trapezoidal
:math:`\Phi`, not round-off: it is the same order the reference model has
against the same derivative (``test_ProcessModel.cpp`` establishes it as a
convergence order, :math:`O(dt^3)`). The LI :math:`\Phi` is the closed-form
derivative of the step since 2026-12-27 (9.1e-7 before), so only the J2 part
of the gravity gradient is left.

**Golden vectors.** 155 records per convention over 1 s: 110 predicts (20 of
them partial, around the 10 GNSS epochs), 10 GNSS position, 10 GNSS velocity
and 25 barometer updates; 557 kB (RI) and 578 kB (LI). Rerunning the
generator reproduces both files byte for byte, and the reference filter
reproduces them exactly (``test_GoldenVectors.cpp``).

The filter with the covariance reset has three files of the same sequence
(2026-12-28): ``nav-baro-gnss16`` in both conventions and
``nav-baro-gnss-mag19`` left-invariant. A filter without the reset fails them.
The generated ``covariance_reset`` has 16 inputs, 256 outputs, most of them
constant zeros and ones, and 11 769 (RI) or 12 042 (LI) bytes of C; on a
Cortex-M7 (``-O2``) it is about 1 400 instructions.

An independent filter made only of the generated C, with its own covariance
algebra (the Joseph form with an explicit inverse of the innovation
covariance, where the reference carries a square-root factor), replays them
within tolerance. Largest deviation as a fraction of the allowed one, over
all 155 records:

.. list-table::
   :header-rows: 1
   :widths: 30 35 35

   * - Quantity
     - RI
     - LI
   * - attitude
     - 0.060
     - 0.0014
   * - velocity
     - 4.3e-4
     - 2.7e-4
   * - position
     - 2.1e-4
     - 8.7e-5
   * - gyro bias
     - 5.3e-4
     - 3.4e-5
   * - accel bias
     - 3.0e-3
     - 1.1e-3
   * - baro bias
     - 8.1e-3
     - 6.2e-3
   * - covariance
     - 1.0e-3
     - 6.9e-6
   * - innovation
     - 0.092
     - 0.10
   * - NIS
     - 0.057
     - 0.074

The worst is 0.10: at least a factor of ten of margin for a correct
double-precision implementation. The independence matters: this replay is what
caught the rank defect of ``psdFactor`` (:doc:`sensor_fusion`, "``psdFactor``:
equilibration and a rank-revealing factorisation"). Against the right-invariant
golden vectors of that intermediate state it missed by up to 386 times the
tolerance on every CI platform, because the reference's square-root
covariance, not the replay, was wrong. The comparison is shown to fail when it
should:

* every predict's :math:`dt` scaled by :math:`1 + 10^{-6}`: every quantity
  fails, from 9.6 (RI barometer bias) to 4232 (LI attitude) times its
  tolerance; RI attitude 4156, NIS 3316, innovation 1579, position 243,
  covariance 169;
* the left-invariant filter on the right-invariant file: every quantity
  between 2.7e6 and 6.4e8 times its tolerance;
* one gyro reading off by 1e-6 rad/s in the first predict (reference
  filter): attitude 88, NIS 8.0, accelerometer bias 5.1 times their
  tolerances;
* a NaN in one covariance entry.

**Contract.** The test refuses a golden file whose ``hash`` differs from the
``CONFIG_HASH`` of the generated code it is run against, which is the check
Hemerion's replay test makes (its step 9).
