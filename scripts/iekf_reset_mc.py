#!/usr/bin/env python3
# ------------------------------------------------------------------------------
# Project: Aetherion
# Copyright(c) 2025-2026, Onur Tuncer, PhD, Istanbul Technical University
#
# SPDX-License-Identifier: MIT
# License-Filename: LICENSE
# ------------------------------------------------------------------------------
"""Covariance reset after updates in both error conventions (evidence for ADR-0009).

Runs the square-root filter of iekf_sqrt_f32.py on the scenarios of iekf_convention_mc.py
(same truth, sensors, initial errors and paired seeds) with and without the full-order
reset F <- J F, where J is J_l(delta) of SE2(3) for the right-invariant error and
J_l(-delta) for the left-invariant one. The factor is float32 or float64; the state is
always float64.

The transition matrix comes in three versions. "second" is I + F dt + (F dt)^2 / 2, "exact" is exp(F dt).
"step" is what the C++ filter does: for the left-invariant error the closed-form derivative of the
filter's own step, for the right-invariant one "second". They matter here because the truth of iekf_convention_mc.py turns the vehicle
through a finite angle in single 20 ms steps (0.81 rad at the first turn, up to 2.3 rad at the engine
events of the ascent). The left-invariant F contains -[w]x and its second-order Phi is wrong by
(|w| dt)^3 / 6 there; the right-invariant F does not contain w. See ADR-0009.

Usage:
  python scripts/iekf_reset_mc.py 20 nominal large_heading huge_heading outage far_weak_yaw ascent
  python scripts/iekf_reset_mc.py 20 --float64 ascent
  python scripts/iekf_reset_mc.py 20 --phi=step ascent
  python scripts/iekf_reset_mc.py 4 --equivalence far_weak_yaw

--equivalence (float64, exact Phi, reset) separates what is left between the conventions far from the
origin. "own" is the right-invariant filter as above. "init" starts its factor from the exact square root
instead of an eigendecomposition of P0, which loses the small variances. "init+disc" also gives it the
left-invariant discretisation, conjugated with Ad. It must then reproduce the left-invariant filter.
"""
import multiprocessing as mp
import os
import sys
import time
from dataclasses import replace

os.environ.setdefault("OPENBLAS_NUM_THREADS", "1")
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import numpy as np  # noqa: E402

import iekf_sqrt_f32 as sq  # noqa: E402

mc = sq.mc
NX = mc.NX


def reset_jacobian(conv, delta):
    """J with e_new = J e_old to first order in the residual error, exact in delta."""
    s = 1.0 if conv == "RI" else -1.0
    phi, nu, rho = s * delta[0:3], s * delta[3:6], s * delta[6:9]
    ad = np.zeros((9, 9))
    for b in range(3):
        ad[3 * b:3 * b + 3, 3 * b:3 * b + 3] = mc.skew(phi)
    ad[3:6, 0:3] = mc.skew(nu)
    ad[6:9, 0:3] = mc.skew(rho)
    J, term = np.eye(9), np.eye(9)
    for k in range(1, 40):
        term = term @ ad / (k + 1)
        J = J + term
    out = np.eye(NX)
    out[:9, :9] = J
    return out


def right_jacobian(phi):
    J, term, W = np.eye(3), np.eye(3), -mc.skew(phi)
    for k in range(1, 30):
        term = term @ W / (k + 1)
        J = J + term
    return J


class ExactPhi(sq.SqrtEKF):
    """SqrtEKF with Phi = exp(F dt), F trapezoidal, in place of its second-order truncation."""

    def propagate(self, gyro, accel, dt):
        c = self.cdt
        w, a = gyro - self.bg, accel - self.ba
        F0, G0 = mc.error_jacobians(self.conv, self.R, self.v, self.p, w, a)
        a_w = self.R @ a + mc.gravity(self.p)
        self.p = self.p + self.v * dt + 0.5 * a_w * dt * dt
        self.v = self.v + a_w * dt
        self.R = self.R @ mc.so3_exp(w * dt)
        F1, G1 = mc.error_jacobians(self.conv, self.R, self.v, self.p, w, a)
        Fd, Gc = 0.5 * (F0 + F1) * dt, 0.5 * (G0 + G1)
        Phi, term = np.eye(NX), np.eye(NX)
        for k in range(1, 25 if np.sqrt(w @ w) * dt > 0.02 else 5):
            term = term @ Fd / k
            Phi = Phi + term
        A = np.hstack([Phi.astype(c) @ self.S, (Gc * np.sqrt(np.diag(self.Qc) * dt)[None, :]).astype(c)])
        self.S = np.linalg.qr(A.T, mode="r")[:NX, :NX].T.astype(c)


class StepPhi(sq.SqrtEKF):
    """LI Phi as the closed-form derivative of this prototype's own step (StrapdownProcessModel::leftInvariantTransition
    in the C++). This step rotates the specific force by the start-of-step attitude, so c = a here and b_g does not
    reach the velocity within the step. RI keeps the second-order Phi, as in the C++."""

    def propagate(self, gyro, accel, dt):
        if self.conv == "RI":
            super().propagate(gyro, accel, dt)
            return
        c = self.cdt
        w, a = gyro - self.bg, accel - self.ba
        F, G = mc.error_jacobians(self.conv, self.R, self.v, self.p, w, a)
        E = mc.so3_exp(-w * dt)
        M = np.eye(NX)                                        # the step without its rotation
        M[0:3, mc.BG] = -mc.so3_exp(w * dt) @ right_jacobian(w * dt) * dt
        for row, h in ((slice(3, 6), dt), (slice(6, 9), 0.5 * dt * dt)):
            M[row, 0:3] = -h * mc.skew(a)
            M[row, 6:9] += h * F[3:6, 6:9]
            M[row, mc.BA] = -h * np.eye(3)
        M[6:9, 3:6] = dt * np.eye(3)
        T = np.eye(NX)
        for b in range(3):
            T[3 * b:3 * b + 3, 3 * b:3 * b + 3] = E
        Phi = T @ M
        a_w = self.R @ a + mc.gravity(self.p)
        self.p = self.p + self.v * dt + 0.5 * a_w * dt * dt
        self.v = self.v + a_w * dt
        self.R = self.R @ mc.so3_exp(w * dt)
        A = np.hstack([Phi.astype(c) @ self.S, (G * np.sqrt(np.diag(self.Qc) * dt)[None, :]).astype(c)])
        self.S = np.linalg.qr(A.T, mode="r")[:NX, :NX].T.astype(c)


class ResetMixin:
    """Adds the covariance reset. The correction is recovered from the state change."""

    def _update(self, z, H, Rn):
        R, v, p = self.R, self.v, self.p
        super()._update(z, H, Rn)
        if self.conv == "RI":
            E = self.R @ R.T
            d = mc.se23_log(E, self.v - E @ v, self.p - E @ p)
        else:
            d = mc.se23_log(R.T @ self.R, R.T @ (self.v - v), R.T @ (self.p - p))
        self.S = (reset_jacobian(self.conv, d) @ self.S.astype(np.float64)).astype(self.cdt)


class SecondReset(ResetMixin, sq.SqrtEKF):
    pass


class ExactReset(ResetMixin, ExactPhi):
    pass


class StepReset(ResetMixin, StepPhi):
    pass


def adjoint(R, v, p):
    A = np.eye(NX)
    for b in range(3):
        A[3 * b:3 * b + 3, 3 * b:3 * b + 3] = R
    A[3:6, 0:3] = mc.skew(v) @ R
    A[6:9, 0:3] = mc.skew(p) @ R
    return A


class ExactInit(ExactReset):
    """RI factor from the exact square root J diag(sigma) of P0 = J P_phys J^T."""

    def __init__(self, conv, sc, R0, v0, p0, P_phys):
        super().__init__(conv, sc, R0, v0, p0, P_phys)
        if conv == "RI":
            self.S = (adjoint(np.eye(3), v0, p0) @ np.diag(np.sqrt(np.diag(P_phys)))).astype(self.cdt)


class SameDiscretisation(ExactInit):
    """RI filter whose time update is the LI one, conjugated with Ad."""

    def propagate(self, gyro, accel, dt):
        if self.conv != "RI":
            super().propagate(gyro, accel, dt)
            return
        self.S = np.linalg.solve(adjoint(self.R, self.v, self.p), self.S)
        self.conv = "LI"
        super().propagate(gyro, accel, dt)
        self.conv = "RI"
        self.S = adjoint(self.R, self.v, self.p) @ self.S


def equivalence(runs, scenarios):
    print(f"{'scenario':<15}{'seed':<6}{'RI variant':<12}{'max |yaw RI - LI|°':>20}{'NEES LI':>10}{'NEES RI':>10}")
    for s in scenarios:
        for seed in range(1, runs + 1):
            for name, F in (("own", ExactReset), ("init", ExactInit), ("init+disc", SameDiscretisation)):
                mc.InvariantEKF = F
                r = mc.run_pair((replace(s, cov_dtype="float64"), seed))
                k = min(len(r["LI"]["t"]), len(r["RI"]["t"]))
                d = np.radians(r["RI"]["yaw"][:k] - r["LI"]["yaw"][:k])
                d = np.degrees(np.abs(np.arctan2(np.sin(d), np.cos(d))).max())
                nees = [np.nanmean(r[c]["nees"][len(r[c]["t"]) // 2:]) for c in ("LI", "RI")]
                print(f"{s.name:<15}{seed:<6}{name:<12}{d:>20.2e}{nees[0]:>10.1f}{nees[1]:>10.1f}", flush=True)


FILTERS = {("second", "none"): sq.SqrtEKF, ("second", "full"): SecondReset,
           ("exact", "none"): ExactPhi, ("exact", "full"): ExactReset,
           ("step", "none"): StepPhi, ("step", "full"): StepReset}


def worker(arg):
    variant, sc, seed = arg
    mc.InvariantEKF = FILTERS[variant]
    r = mc.run_pair((sc, seed))
    row = {}
    for conv in ("LI", "RI"):
        x = r[conv]
        h = len(x["t"]) // 2
        bad = bool(np.any(x["bad"]))
        row[conv] = (bad, np.nan, np.nan, np.nan) if bad else (
            False, float(np.sqrt(np.mean(x["yaw"][h:] ** 2))), float(np.sqrt(np.mean(x["tilt"][h:] ** 2))),
            float(np.mean(x["nees"][h:])))
    return sc.name, variant, seed, row


def main():
    args = sys.argv[1:]
    dtype = "float64" if "--float64" in args else "float32"
    check = "--equivalence" in args
    only = next((a[6:] for a in args if a.startswith("--phi=")), None)
    args = [a for a in args if not a.startswith("--")]
    runs, names = int(args[0]), args[1:]
    scs = []
    for n in names:
        base = n if n in mc.SCENARIOS else n + "_f64"
        scs.append(replace(mc.SCENARIOS[base], name=n, cov_dtype=dtype))
    if check:
        equivalence(runs, scs)
        return
    filters = [f for f in FILTERS if not only or f[0] == only]
    jobs = [(r, s, k) for s in scs for r in filters for k in range(1, runs + 1)]
    t0 = time.time()
    with mp.Pool(os.cpu_count() or 2) as pool:
        res = pool.map(worker, jobs, chunksize=1)
    print(f"# {runs} seeds, {dtype} square-root factor, {time.time() - t0:.0f} s; second half of each run")
    print(f"{'scenario':<15}{'Phi':<8}{'reset':<7}{'conv':<5}{'fail':<7}{'yaw RMS°':>9}{'tilt RMS°':>10}"
          f"{'NEES mean':>12}{'NEES median':>12}")
    for s in scs:
        for variant in filters:
            for conv in ("LI", "RI"):
                rows = np.array([row[conv] for (n, r, _, row) in res if n == s.name and r == variant], dtype=float)
                ok = rows[rows[:, 0] == 0]
                print(f"{s.name:<15}{variant[0]:<8}{variant[1]:<7}{conv:<5}{int(rows[:, 0].sum())}/{len(rows):<5}{ok[:, 1].mean():>9.3f}"
                      f"{ok[:, 2].mean():>10.3f}{ok[:, 3].mean():>12.2f}{np.median(ok[:, 3]):>12.2f}")


if __name__ == "__main__":
    main()
