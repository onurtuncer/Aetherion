#!/usr/bin/env python3
# ------------------------------------------------------------------------------
# Project: Aetherion
# Copyright(c) 2025-2027, Onur Tuncer, PhD, Istanbul Technical University
#
# SPDX-License-Identifier: MIT
# License-Filename: LICENSE
# ------------------------------------------------------------------------------
"""
Reference values for test_EarthOrientation.cpp and test_SpaceGravityPolicies.cpp.

The matrices are ERFA's, the library of the IAU standards behind astropy. The orbit
is eight hours of the ISS with GEM-T1 to degree 8, the Sun and the Moon, integrated
by SciPy. Every evaluation takes a new matrix from ERFA, where the C++ policy turns
one matrix at a constant rate, so the difference of the two shows that shortcut.

    pip install numpy scipy pyerfa jplephem de405
    python3 tests/Environment/data/earth_orientation_reference.py
"""

import pathlib
import re

import de405
import erfa
import numpy as np
from jplephem import Ephemeris
from scipy.integrate import solve_ivp

ARCSEC = np.pi / 648000.0
ROOT = pathlib.Path(__file__).resolve().parents[3]
SOURCE = (ROOT / "src/Environment/SphericalHarmonicGravity.cpp").read_text(encoding="utf-8")
TABLE = SOURCE[SOURCE.index("::GemT1("):]
ROWS = re.findall(r"\{ (\d), (\d), (-?[\d.]+(?:e-?\d+)?), (-?[\d.]+(?:e-?\d+)?) \}", TABLE)
EPH = Ephemeris(de405)


def ecef_from_j2000(jd, seconds, leap, dut1, x, y):
    """`seconds` of UTC after the Julian date `jd`; IAU 1976, 1980 and 1994."""
    tt, ut1 = (seconds + leap + 32.184) / 86400.0, (seconds + dut1) / 86400.0
    # Not erfa.gst94: to need one time only, it takes the nutation at UT1, which is 6e-5 arc seconds.
    spin = erfa.rz(erfa.gmst82(jd, ut1) + erfa.eqeq94(jd, tt), np.eye(3))
    return erfa.pom00(x * ARCSEC, y * ARCSEC, 0.0) @ spin @ erfa.pnm80(jd, tt)


def current(jd, seconds, leap, dut1, x, y):
    """The same by IAU 2006/2000A, from GCRS."""
    tt, ut1 = (seconds + leap + 32.184) / 86400.0, (seconds + dut1) / 86400.0
    return erfa.c2t06a(jd, tt, jd, ut1, x * ARCSEC, y * ARCSEC)


def angle(a, b):
    """Arc seconds between two orientations."""
    return np.linalg.norm(a - b) / np.sqrt(2.0) / ARCSEC


def field(r, mu=3.98600436e14, a=6378137.0):
    """GEM-T1: gradient of the textbook series, by the complex step."""
    g = np.empty(3)
    for axis in range(3):
        p = np.array(r, complex)
        p[axis] += 1e-20j
        n = np.sqrt((p * p).sum())
        u, rho = p[2] / n, (p[0] + 1j * 0) ** 2 + p[1] ** 2
        g[axis] = (mu / n * (1.0 + series(p, n, u, np.sqrt(rho), a))).imag / 1e-20
    return g


def series(p, n, u, rho, a):
    # cos and sin of m lambda by recurrence: the complex step has no room for exp(i lambda).
    c1, s1 = p[0] / rho, p[1] / rho
    cs = [(1.0, 0.0)]
    for _ in range(8):
        c, s = cs[-1]
        cs.append((c * c1 - s * s1, s * c1 + c * s1))
    w = rho / n
    P = np.zeros((9, 9), complex)
    P[0, 0] = 1.0
    for m in range(9):
        if m:
            P[m, m] = (2 * m - 1) * w * P[m - 1, m - 1]
        for k in range(m + 1, 9):
            P[k, m] = ((2 * k - 1) * u * P[k - 1, m] - ((k + m - 1) * P[k - 2, m] if k > m + 1 else 0.0)) / (k - m)
    return sum((a / n) ** k * NORM[k, m] * P[k, m] * (c * cs[m][0] + s * cs[m][1]) for k, m, c, s in COEFFICIENTS)


COEFFICIENTS = [(int(n), int(m), float(c), float(s)) for n, m, c, s in ROWS]
FACTORIAL = np.cumprod([1.0, *range(1, 17)])
NORM = {(n, m): np.sqrt((1 if m == 0 else 2) * (2 * n + 1) * FACTORIAL[n - m] / FACTORIAL[n + m])
        for n, m, *_ in COEFFICIENTS}
JD, EARTH = 2454424.5, (33, -0.469, 0.1, 0.2)  # NASA's epoch and UT1; the pole is made up


def rate(t, y, orientation):
    r = y[:3]
    m = orientation(t)
    days = (t + 33.0 + 32.184) / 86400.0
    moon = 1e3 * EPH.position("moon", JD, days).ravel()
    earth = 1e3 * EPH.position("earthmoon", JD, days).ravel() - moon / (1.0 + EPH.EMRAT)
    a = m.T @ field(m @ r)
    for s, mu in ((moon, 4.90266e12), (1e3 * EPH.position("sun", JD, days).ravel() - earth, 1.3271244e20)):
        r_, s_ = np.asarray(r, np.longdouble), np.asarray(s, np.longdouble)
        d = s_ - r_
        a = a + np.asarray(mu * (d / np.sqrt(d @ d) ** 3 - s_ / np.sqrt(s_ @ s_) ** 3), float)
    return np.concatenate([y[3:], a])


def fly(orientation):
    start = [-4292653.41, 955168.47, 5139356.57, 109.649663, -7527.726490, 1484.521489]
    return solve_ivp(rate, (0.0, 28800.0), start, method="DOP853", rtol=1e-12, atol=1e-6, max_step=60.0,
                     args=(orientation,)).y[:, -1]


if __name__ == "__main__":
    assert len(ROWS) == 42
    for case in ((JD, 0.0, *EARTH), (2461101.5, 21600.25, 37, 0.1, 0.15, 0.35), (2444239.5, 86399.5, 19, 0.5, -0.1, 0.2)):
        print(case, np.array2string(ecef_from_j2000(*case), precision=17, separator=", "))
        print("  from IAU 2006/2000A [arcsec]:", angle(ecef_from_j2000(*case), current(*case)))

    pole = erfa.pom00(EARTH[2] * ARCSEC, EARTH[3] * ARCSEC, 0.0)
    first = pole.T @ ecef_from_j2000(JD, 0.0, *EARTH)
    for hours in (8, 24, 168):
        t = 3600.0 * hours
        uniform = pole @ erfa.rz(7.292115146706979e-5 * t, np.eye(3)) @ first
        print(f"uniform rotation after {hours} h [arcsec]:", angle(uniform, ecef_from_j2000(JD, t, *EARTH)))

    end = fly(lambda t: ecef_from_j2000(JD, t, *EARTH))
    print("position [m]:", ", ".join(f"{v:.6f}" for v in end[:3]))
    for name, other in (("uniform rotation", lambda t: pole @ erfa.rz(7.292115146706979e-5 * t, np.eye(3)) @ first),
                        ("IAU 2006/2000A", lambda t: current(JD, t, *EARTH)),
                        ("no polar motion", lambda t: ecef_from_j2000(JD, t, 33, -0.469, 0.0, 0.0)),
                        ("no UT1 - UTC", lambda t: ecef_from_j2000(JD, t, 33, 0.0, 0.1, 0.2)),
                        ("no precession", lambda t: pole @ erfa.rz(erfa.gst94(JD, (t - 0.469) / 86400), np.eye(3)))):
        print(f"{name} moves the end by [m]:", np.linalg.norm((fly(other) - end)[:3]))
