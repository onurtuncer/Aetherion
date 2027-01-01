#!/usr/bin/env python3
# ------------------------------------------------------------------------------
# Project: Aetherion
# Copyright(c) 2025-2027, Onur Tuncer, PhD, Istanbul Technical University
#
# SPDX-License-Identifier: MIT
# License-Filename: LICENSE
# ------------------------------------------------------------------------------
"""
Reference values for test_Thermosphere.cpp.

The equations of NASA/TM-2002-211786 written down one by one, with branches, angles
and adaptive quadrature, where the C++ has none of the three.

    pip install numpy scipy
    python3 tests/Environment/data/thermosphere_reference.py
"""

import datetime

import numpy as np
from scipy.integrate import quad

NA, R = 6.02257e23, 8.31432
MOLAR = {"N2": 28.0134, "O2": 31.9988, "O": 15.9994, "Ar": 39.948, "He": 4.0026}
C7 = [28.15204, -0.085586, 1.284e-4, -1.0056e-5, -1.021e-5, 1.0544e-6, 9.9826e-8]
DEG = np.pi / 180.0


def sun(utc):
    n = (utc - datetime.datetime(2000, 1, 1, 12)).total_seconds() / 86400.0
    eps = (23.439 - 4e-7 * n) * DEG
    L, g = (280.460 + 0.9856474 * n) * DEG, (357.528 + 0.9856003 * n) * DEG
    lam = L + (1.915 * np.sin(g) + 0.020 * np.sin(2 * g)) * DEG
    alpha = np.arctan2(np.cos(eps) * np.sin(lam), np.cos(lam))
    return np.arcsin(np.sin(eps) * np.sin(lam)), L - alpha


def exospheric(utc, lat, lon, f, fbar, ap):
    decl, equation = sun(utc)
    midnight = utc.replace(hour=0, minute=0, second=0, microsecond=0)
    H = (utc - midnight).total_seconds() / 86400.0 * 2 * np.pi - np.pi + lon + equation
    tau = H - 0.6457718 + 0.1047198 * np.sin(H + 0.7504916)
    tau = (tau + np.pi) % (2 * np.pi) - np.pi
    eta, theta = abs(lat - decl) / 2, abs(lat + decl) / 2
    a, b = np.sin(theta) ** 2.5, np.cos(eta) ** 2.5
    Tl = (383 + 3.32 * fbar + 1.8 * (f - fbar)) * (1 + 0.31 * a) * (
        1 + 0.31 * np.cos(tau / 2) ** 3 * (b - a) / (1 + 0.31 * a))
    d = (utc - datetime.datetime(utc.year, 1, 1)).total_seconds() / 86400.0 / 365.2422
    ts = d + 0.1145 * (((1 + np.sin(2 * np.pi * d + 342.3 * DEG)) / 2) ** 2.16 - 0.5)
    dTs = 2.41 + fbar * (0.349 + 0.206 * np.sin(2 * np.pi * ts + 226.5 * DEG)) * np.sin(4 * np.pi * ts + 247.6 * DEG)
    return Tl + ap + 100 * (1 - np.exp(-0.08 * ap)) + dTs, decl, d


def temperature(z, T):
    Tx = 444.3807 + 0.02385 * T - 392.8292 * np.exp(-0.0021357 * T)
    u = z - 125.0
    if u < 0:
        return Tx + (Tx - 183) * (1.9 * u / 35 - 1.7 * (u / 35) ** 3 - 0.8 * (u / 35) ** 4)
    A = 2 / np.pi * (T - Tx)
    return Tx + A * np.arctan(1.9 * (Tx - 183) / 35 / A * u * (1 + 4.5e-6 * u**2.5))


def mass(z):
    return sum(c * (z - 100.0) ** k for k, c in enumerate(C7))


def integral(a, b, T, m=lambda z: 1.0):
    def f(z):
        return m(z) * 9.80665 / (1 + z / 6356.766) ** 2 / (R * temperature(z, T))
    return quad(f, a, b, epsabs=1e-13, epsrel=1e-12, limit=500, points=[125.0] if a < 125 < b else None)[0]


def density(utc, z, lat, lon, f, fbar, ap):
    T, decl, d = exospheric(utc, lat, lon, f, fbar, ap)
    low = min(z, 105.0)
    M, Tl = mass(low), temperature(low, T)
    rho = 3.46e-6 * M / 28.878 * 183.0 / Tl * np.exp(-integral(90.0, low, T, mass))
    helium = None
    if z > 105:
        n = rho * NA * 1e3
        N = {"N2": 0.78110 * n / 28.96, "Ar": 0.009343 * n / 28.96, "He": 1.289e-5 * n / 28.96,
             "O": 2 * n / M * (1 - M / 28.96), "O2": n / M * (M / 28.96 * 1.20955 - 1)}
        I, Tz = integral(105.0, z, T), temperature(z, T)
        for k in N:
            N[k] *= (Tl / Tz) ** (1 - (0.38 if k == "He" else 0.0)) * np.exp(-MOLAR[k] * I)
        rho = sum(N[k] * MOLAR[k] for k in N) / NA * 1e-3
        helium = N["He"] * MOLAR["He"] / NA * 1e-3
    if z < 170:
        rho *= 10 ** (0.014 * (z - 90) * np.exp(-0.0013 * (z - 90) ** 2) * np.sign(lat) *
                      np.sin(2 * np.pi * d + 200 * np.pi / 365.2422) * np.sin(lat) ** 2)
    if z > 440:
        more = helium * (10 ** (0.65 * abs(decl) / (23.439 * DEG) *
                                (np.sin(np.pi / 4 - lat / 2 * np.sign(decl)) ** 3 - np.sin(np.pi / 4) ** 3)) - 1)
        C = np.cos(1.5 * (z - 440) * DEG) ** 2 if z < 500 else 0.0
        rho = rho**C * (rho + more) ** (1 - C)
    if z > 500:
        x = np.log10(T)
        rho += 10 ** (79.13 - 39.40 * x + 5.5 * x * x) * temperature(500.0, T) / temperature(z, T) * np.exp(
            -1.00797 * integral(500.0, z, T)) * 1.00797e-3 / NA
    return rho, temperature(z, T), T


def ecef(z, lat, lon):
    a, e2 = 6378137.0, (2 - 1 / 298.257223563) / 298.257223563
    n = a / np.sqrt(1 - e2 * np.sin(lat) ** 2)
    h = 1e3 * z
    return ((n + h) * np.cos(lat) * np.cos(lon), (n + h) * np.cos(lat) * np.sin(lon), (n * (1 - e2) + h) * np.sin(lat))


if __name__ == "__main__":
    nov, jul = datetime.datetime(2007, 11, 20, 3), datetime.datetime(2026, 7, 1, 18, 30)
    for when, activity in ((nov, (128.8, 128.8, 15.7)), (jul, (190.0, 170.0, 40.0))):
        for z, lat, lon in ((95, 40, 10), (112, -50, 120), (140, 60, -75), (200, 0.5, 30), (400, 51.6, -140),
                            (400, -51.6, 60), (470, 35, 170), (800, -70, 0), (2000, 20, -100)):
            rho, T, Tinf = density(when, float(z), lat * DEG, lon * DEG, *activity)
            x = ecef(z, lat * DEG, lon * DEG)
            print(f"{{ {{ {x[0]:.6f}, {x[1]:.6f}, {x[2]:.6f} }}, {rho:.14e}, {T:.10f}, {Tinf:.10f} }}, // {z} km")
