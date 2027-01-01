#!/usr/bin/env python3
# ------------------------------------------------------------------------------
# Project: Aetherion
# Copyright(c) 2025-2027, Onur Tuncer, PhD, Istanbul Technical University
#
# SPDX-License-Identifier: MIT
# License-Filename: LICENSE
# ------------------------------------------------------------------------------
"""
Reference orbit for test_SpaceGravityPolicies.cpp: the set-up of NASA's orbital
check case 4, eight hours of the ISS with the Sun and the Moon.

Independent of the C++ code and of the arc in data/ephemeris: DE405 is read by
jplephem, the third-body term is the plain difference in extended precision, and
SciPy integrates the point mass.

    pip install numpy scipy jplephem de405
    python3 tests/Environment/data/third_body_reference.py
"""

import de405
import numpy as np
from jplephem import Ephemeris
from scipy.integrate import solve_ivp

EARTH, SUN, MOON = 3.98600436e14, 1.3271244e20, 4.90266e12  # NASA/TM-2015-218675 Vol. II, Table 73
R0 = [-4292653.41, 955168.47, 5139356.57]
V0 = [109.649663, -7527.726490, 1484.521489]
JD, OFFSET = 2454424.5, 33.0 + 32.184  # 2007-11-20 0 h UTC, and TDB - UTC [s]
EPH = Ephemeris(de405)


def third_body(r, s, mu):
    r, s = np.asarray(r, np.longdouble), np.asarray(s, np.longdouble)
    d = s - r
    return np.asarray(mu * (d / np.sqrt(d @ d) ** 3 - s / np.sqrt(s @ s) ** 3), float)


def rate(t, y, with_bodies):
    r = y[:3]
    a = -EARTH * r / np.linalg.norm(r) ** 3
    if with_bodies:
        days = (t + OFFSET) / 86400.0
        moon = 1e3 * EPH.position("moon", JD, days).ravel()
        earth = 1e3 * EPH.position("earthmoon", JD, days).ravel() - moon / (1.0 + EPH.EMRAT)
        a = a + third_body(r, moon, MOON) + third_body(r, 1e3 * EPH.position("sun", JD, days).ravel() - earth, SUN)
    return np.concatenate([y[3:], a])


end = {}
for bodies in (False, True):
    end[bodies] = solve_ivp(rate, (0.0, 28800.0), R0 + V0, method="DOP853", rtol=1e-13, atol=1e-7, max_step=30.0,
                            args=(bodies,)).y[:, -1]
print("position [m]:", ", ".join(f"{v:.6f}" for v in end[True][:3]))
print("velocity [m/s]:", ", ".join(f"{v:.9f}" for v in end[True][3:]))
print("moved by the Sun and the Moon [m]:", np.linalg.norm(end[True][:3] - end[False][:3]))
