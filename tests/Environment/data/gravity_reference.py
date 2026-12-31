#!/usr/bin/env python3
# ------------------------------------------------------------------------------
# Project: Aetherion
# Copyright(c) 2025-2026, Onur Tuncer, PhD, Istanbul Technical University
#
# SPDX-License-Identifier: MIT
# License-Filename: LICENSE
# ------------------------------------------------------------------------------
"""
Reference values for test_SphericalHarmonicGravity.cpp.

Independent of the C++ code: the textbook series of the potential with 40
digits, associated Legendre functions by their explicit sum, and the
acceleration by central differences of the potential. The coefficients are read
from src/Environment/SphericalHarmonicGravity.cpp.

    pip install mpmath
    python3 tests/Environment/data/gravity_reference.py
"""

import pathlib
import re

from mpmath import atan2, cos, factorial, mp, mpf, nstr, sin, sqrt

mp.dps = 40
GM, A = mpf("3.98600436e14"), mpf(6378137)
SOURCE = pathlib.Path(__file__).parents[3] / "src/Environment/SphericalHarmonicGravity.cpp"
NUMBER = r"(-?[\d.]+(?:e-?\d+)?)"
ROWS = re.findall(r"\{ (\d), (\d), " + NUMBER + ", " + NUMBER + r" \}", SOURCE.read_text(encoding="utf-8"))
COEFFICIENTS = [(int(n), int(m), mpf(c), mpf(s)) for n, m, c, s in ROWS]
assert len(COEFFICIENTS) == 42, "GEM-T1 to degree 8 has 42 terms from (2,0)"


def legendre(n, m, u):
    """P(n,m)(u) without the Condon-Shortley phase."""
    total = sum((-1) ** k * factorial(2 * n - 2 * k) / (factorial(k) * factorial(n - k) * factorial(n - m - 2 * k))
                * u ** (n - m - 2 * k) for k in range((n - m) // 2 + 1))
    return (1 - u * u) ** (mpf(m) / 2) / mpf(2) ** n * total


def potential(p, degree):
    x, y, z = p
    r = sqrt(x * x + y * y + z * z)
    longitude = atan2(y, x)
    total = mpf(1)
    for n, m, c, s in COEFFICIENTS:
        if n <= degree:
            norm = sqrt((1 if m == 0 else 2) * (2 * n + 1) * factorial(n - m) / factorial(n + m))
            total += (A / r) ** n * norm * legendre(n, m, z / r) * (c * cos(m * longitude) + s * sin(m * longitude))
    return GM / r * total


def acceleration(p, degree, h=mpf(10) ** -10):
    def along(axis, steps):
        q = list(p)
        q[axis] += steps * h
        return potential(q, degree)

    return [(8 * (along(i, 1) - along(i, -1)) - (along(i, 2) - along(i, -2))) / (12 * h) for i in range(3)]


POINTS = [("-4292653.41", "955168.47", "5139356.57"), ("6778137", "0", "0"),
          ("1000", "-2000", "6700000"), ("3000000", "-5000000", "-3500000")]
for N in (4, 8):
    for text in POINTS:
        point = [mpf(q) for q in text]
        print(f"{{ {N}, {{ {', '.join(text)} }}, {{ {', '.join(nstr(q, 18) for q in acceleration(point, N))} }}, "
              f"{nstr(potential(point, N), 18)} }},")
