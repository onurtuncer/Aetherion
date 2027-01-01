#!/usr/bin/env python3
# ------------------------------------------------------------------------------
# Project: Aetherion
# Copyright(c) 2025-2027, Onur Tuncer, PhD, Istanbul Technical University
#
# SPDX-License-Identifier: MIT
# License-Filename: LICENSE
# ------------------------------------------------------------------------------
"""
Reference values for test_SolarRadiation.cpp and test_SolarRadiationPolicies.cpp.

The shadow is found by rays: the Sun's disk is cut into points, and a point is hidden
if the line from the satellite to it meets the sphere of the Earth. That is the true
geometry, where the C++ has two flat disks. SciPy integrates the orbit in steps of 2 s
at most: the edge of the shadow passes in 10 s, and 20 s are 9 mm wrong at the end.

    pip install numpy scipy jplephem de405
    python3 tests/Environment/data/solar_radiation_reference.py
"""

import de405
import numpy as np
from jplephem import Ephemeris
from scipy.integrate import quad, solve_ivp

MU, RE, RS, AU, P0 = 3.98600436e14, 6378137.0, 6.957e8, 149597870700.0, 1361.0 / 299792458.0
JD, OFFSET = 2454424.5, 33.0 + 32.184
MAX_STEP = 2.0
CR_A_PER_KG = 1.3 * 0.02
START = np.array([7178137.0, 0.0, 0.0, 0.0, 7450.0 * np.cos(0.4), 7450.0 * np.sin(0.4)])
EPH = Ephemeris(de405)


def sun(t):
    days = (t + OFFSET) / 86400.0
    moon = EPH.position("moon", JD, days).ravel()
    return 1e3 * (EPH.position("sun", JD, days).ravel() - EPH.position("earthmoon", JD, days).ravel() + moon / (1 + EPH.EMRAT))


def sunlit(r, s):
    d = s - r
    dist = np.linalg.norm(d)
    k = d / dist
    down = -r - np.dot(-r, k) * k  # from the Sun's centre towards the Earth's, as seen from the satellite
    down /= np.linalg.norm(down)
    side = np.cross(k, down)
    a = np.arcsin(RS / dist)

    def hidden(u, v):
        q = np.sin(a) ** 2 * (u * u + v * v)
        ray = np.sqrt(1 - q) * k + np.sin(a) * (u * down + v * side)
        along = -np.dot(r, ray)
        return along > 0 and np.dot(r, r) - along**2 < RE**2

    def height(v):  # the part of the chord at v that is hidden
        top = (1 - v * v) ** 0.5
        if hidden(-top, v):
            return 2 * top
        if not hidden(top, v):
            return 0.0
        lo, hi = -top, top
        for _ in range(50):
            mid = (lo + hi) / 2
            lo, hi = (lo, mid) if hidden(mid, v) else (mid, hi)
        return top - hi

    edge = [hidden(np.cos(x), np.sin(x)) for x in np.linspace(0, 2 * np.pi, 90)]
    if all(edge):
        return 0.0
    if not any(edge):
        return 1.0
    return 1 - quad(height, -1, 1, limit=200, epsabs=1e-5)[0] / np.pi


def rate(t, y, light):
    r = y[:3]
    a = -MU * r / np.linalg.norm(r) ** 3
    if light:
        s = sun(t)
        d = r - s
        a = a + sunlit(r, s) * CR_A_PER_KG * P0 * AU**2 * d / np.linalg.norm(d) ** 3
    return np.concatenate([y[3:], a])


def fly(light):
    return solve_ivp(rate, (0.0, 28800.0), START, method="DOP853", rtol=1e-11, atol=1e-6, max_step=MAX_STEP, args=(light,)).y[:, -1]


if __name__ == "__main__":
    s = np.array([-8.0e10, -1.14e11, -4.9e10])
    k = -s / np.linalg.norm(s)
    n = np.cross(k, [0.0, 0.0, 1.0])
    n /= np.linalg.norm(n)
    for radius in (6.778e6, 7.178e6, 4.2164e7, 3.8e8):
        b = np.arcsin(RE / radius)  # half-angle of the shadow at this radius, roughly
        for off in (-0.008, -0.003, -0.001, 0.0, 0.002, 0.008):
            r = radius * (np.cos(b + off) * k + np.sin(b + off) * n)
            print(f"{{ {{ {r[0]:.6f}, {r[1]:.6f}, {r[2]:.6f} }}, {abs(sunlit(r, s)):.9f} }},")
    lit, dark = fly(True), fly(False)
    print("position [m]:", ", ".join(f"{x:.6f}" for x in lit[:3]))
    print("moved by the light [m]:", np.linalg.norm((lit - dark)[:3]))
    shadow = np.mean([sunlit(y, sun(t)) for t, y in
                      ((t, solve_ivp(rate, (0, t + 1e-9), START, args=(False,), rtol=1e-9, atol=1e-3).y[:3, -1]) for t in np.linspace(0, 6050, 60))])
    print("sunlit part of a revolution:", shadow)
