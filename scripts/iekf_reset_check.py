#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
"""Independent SE2(3) covariance chart-reset check (not a trajectory test).

Run with NumPy and SciPy installed:
    python scripts/iekf_reset_check.py

SciPy is an optional dependency for this standalone diagnostic, not the library.
"""

import numpy as np
from scipy.linalg import expm, logm


def skew(v):
    x, y, z = v
    return np.array([[0., -z, y], [z, 0., -x], [-y, x, 0.]])


def hat(x):
    X = np.zeros((5, 5))
    X[:3, :3] = skew(x[:3])
    X[:3, 3] = x[3:6]
    X[:3, 4] = x[6:9]
    return X


def vee(X):
    return np.r_[X[2, 1], X[0, 2], X[1, 0], X[:3, 3], X[:3, 4]]


def ad(x):
    A = np.zeros((9, 9))
    for i in (0, 3, 6):
        A[i:i+3, i:i+3] = skew(x[:3])
    A[3:6, :3] = skew(x[3:6])
    A[6:9, :3] = skew(x[6:9])
    return A


def adjoint(X):
    return np.column_stack([vee(X @ hat(e) @ np.linalg.inv(X)) for e in np.eye(9)])


def reset_jacobian(delta, right_invariant):
    # RI: Log(Exp(delta+e) Exp(-delta)); LI: reverse the factors.
    # Integral_0^1 exp(s * (+/-ad_delta)) ds, including the translational blocks.
    A = ad(delta) * (1. if right_invariant else -1.)
    B = np.zeros((18, 18))
    B[:9, :9] = A
    B[:9, 9:] = np.eye(9)
    return expm(B)[:9, 9:]


def finite_difference(delta, right_invariant):
    inv = expm(-hat(delta))

    def residual(e):
        E = expm(hat(delta + e))
        return vee(np.real_if_close(logm(E @ inv if right_invariant else inv @ E)))

    h = 1e-5
    return np.column_stack([(residual(h * e) - residual(-h * e)) / (2 * h) for e in np.eye(9)])


def relative(a, b):
    return np.linalg.norm(a - b) / np.linalg.norm(b)


def main():
    # A nonidentity nominal pose and a correction in every navigation block.
    # Bias coordinates are additive: extend the reset by identity for them.
    X = expm(hat(np.array([.2, -.3, .1, 2., -1., .5, 5., 3., -2.])))
    d_l = np.array([.1, -.07, .15, .2, -.4, .3, 2., -3., 1.])
    A0 = adjoint(X)
    d_r = A0 @ d_l
    X_new = X @ expm(hat(d_l))
    A1 = adjoint(X_new)
    np.testing.assert_allclose(X_new, expm(hat(d_r)) @ X, atol=1e-12)
    P_l = np.diag(np.array([.02, .03, .04, .1, .2, .3, .5, 1., 2.]) ** 2)
    P_r = A0 @ P_l @ A0.T
    J_l = reset_jacobian(d_l, False)
    J_r = reset_jacobian(d_r, True)
    for label, d, J, ri in [('LI', d_l, J_l, False), ('RI', d_r, J_r, True)]:
        fd = finite_difference(d, ri)
        err = np.max(np.abs(J - fd))
        print(f'{label} max reset Jacobian FD error: {err:.3e}')
        np.testing.assert_allclose(J, fd, rtol=0, atol=2e-8)
        np.testing.assert_allclose(reset_jacobian(np.zeros(9), ri), np.eye(9), atol=1e-14)
    no_reset = relative(P_r, A1 @ P_l @ A1.T)
    with_reset = relative(J_r @ P_r @ J_r.T, A1 @ J_l @ P_l @ J_l.T @ A1.T)
    print(f'RI/LI covariance mismatch without reset: {no_reset:.6e}')
    print(f'RI/LI covariance mismatch with reset:    {with_reset:.6e}')
    assert no_reset > 1e-2
    assert with_reset < 1e-12
    # Establishes a local chart mismatch, not its effect on long-run consistency.


if __name__ == '__main__':
    main()
