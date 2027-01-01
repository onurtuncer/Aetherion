#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
"""Reference values for test_SolarPanelPolicies.cpp: force on a plate from the motion of the molecules.

Integrates the momentum that molecules with a Maxwellian distribution bring to each side of a
plate and take away again, without the closed formula of the C++. Needs scipy.
"""
import math

from scipy.integrate import quad

RHO, P, T = 4.0e-12, 1.2e-6, 1000.0
RT = P / RHO


def side(away, along, specular, wall):
    """Pressure against the side and friction along it; `away` is the speed of the air away from it."""
    f = lambda c: math.exp(-((c - away) ** 2) / (2 * RT)) / math.sqrt(2 * math.pi * RT)
    low = min(away, 0.0) - 12 * math.sqrt(RT)
    points = [away] if away < 0 else None
    flux = RHO * quad(lambda c: -c * f(c), low, 0.0, points=points, epsabs=0, epsrel=1e-12, limit=400)[0]
    push = RHO * quad(lambda c: c * c * f(c), low, 0.0, points=points, epsabs=0, epsrel=1e-12, limit=400)[0]
    leave = flux * math.sqrt(2 * math.pi * RT * wall / T) / 2
    return (1 + specular) * push + (1 - specular) * leave, (1 - specular) * flux * along


for speed, degrees, specular, wall in [(7600, 90, 0, 300), (7600, 30, 0, 300), (7600, 30, 0.4, 350), (7600, 1, 0.1, 300),
                                       (7600, 0, 0, 300), (300, 50, 0.2, 300)]:
    a = math.radians(degrees)
    across, along = speed * math.sin(a), speed * math.cos(a)  # of the plate
    front, back = side(-across, -along, specular, wall), side(across, -along, specular, wall)
    print(f"        {{ {speed}.0, {degrees}.0, {specular}, {wall}.0, {back[0] - front[0]:.12e}, {front[1] + back[1]:.12e} }},")
