#!/usr/bin/env python3
# ------------------------------------------------------------------------------
# Project: Aetherion
# Copyright(c) 2025-2027, Onur Tuncer, PhD, Istanbul Technical University
#
# SPDX-License-Identifier: MIT
# License-Filename: LICENSE
# ------------------------------------------------------------------------------
"""
Reference orbit for test_SpaceDragPolicies.cpp: eight hours of the ISS around a
point-mass Earth with the drag of the thermosphere, integrated by SciPy.

It uses thermosphere_reference.py for the density, ERFA for the Earth and an
iteration for the geodetic latitude: none of the C++ code.

    pip install numpy scipy pyerfa jplephem de405
    python3 tests/Environment/data/drag_reference.py
"""

import datetime

import earth_orientation_reference as earth
import numpy as np
import thermosphere_reference as air
from scipy.integrate import solve_ivp

MU, OMEGA, CDA_PER_KG = 3.98600436e14, 7.292115146706979e-5, 7.0 / 1000.0
UTC = datetime.datetime(2007, 11, 20)
START = [-4292653.41, 955168.47, 5139356.57, 109.649663, -7527.726490, 1484.521489]


def geodetic(r):
    a, e2 = 6378137.0, (2 - 1 / 298.257223563) / 298.257223563
    p = np.hypot(r[0], r[1])
    lat = np.arctan2(r[2], p * (1 - e2))
    for _ in range(20):
        n = a / np.sqrt(1 - e2 * np.sin(lat) ** 2)
        lat = np.arctan2(r[2] + e2 * n * np.sin(lat), p)
    return p * np.cos(lat) + r[2] * np.sin(lat) - a * np.sqrt(1 - e2 * np.sin(lat) ** 2), lat, np.arctan2(r[1], r[0])


def rate(t, y, scale):
    r, v = y[:3], y[3:]
    a = -MU * r / np.linalg.norm(r) ** 3
    if scale:
        m = earth.ecef_from_j2000(earth.JD, t, 33, -0.469, 0.0, 0.0)
        h, lat, lon = geodetic(m @ r)
        rho = air.density(UTC + datetime.timedelta(seconds=t), h / 1e3, lat, lon, 128.8, 128.8, 15.7)[0]
        w = v - np.cross(OMEGA * m[2], r)
        a = a - 0.5 * scale * rho * CDA_PER_KG * np.linalg.norm(w) * w
    return np.concatenate([v, a])


def fly(scale):
    return solve_ivp(rate, (0.0, 28800.0), START, method="DOP853", rtol=1e-11, atol=1e-5, max_step=60.0, args=(scale,)).y[:, -1]


if __name__ == "__main__":
    with_drag, without = fly(1.0), fly(0.0)
    print("position [m]:", ", ".join(f"{x:.4f}" for x in with_drag[:3]))
    print("moved by the drag [m]:", np.linalg.norm((with_drag - without)[:3]))
    print("moved by 1 % of the density [m]:", np.linalg.norm((fly(1.01) - with_drag)[:3]))
    for name, y in (("with", with_drag), ("without", without)):
        print(name, "semi-major axis [m]:", 1 / (2 / np.linalg.norm(y[:3]) - y[3:] @ y[3:] / MU))
