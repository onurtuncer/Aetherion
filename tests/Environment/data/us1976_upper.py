#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
"""The US Standard Atmosphere 1976 from 86 km to 120 km, from its equations.

Integrates the equations of NOAA-S/T 76-1562 (NASA-TM-X-74335), part 1.3, for N2, O, O2, Ar
and He with steps of 10 m, and prints

* the table of Aetherion/Environment/GroundToSpaceAtmosphere.h, and
* the difference to the tables of the standard.

Needs numpy.
"""
import numpy as np

R, R_EARTH, G0, M0, AVOGADRO = 8314.32, 6356.766, 9.80665, 28.9644, 6.022169e26
STEP = 0.01  # km
NODES = [86.0, 91.0, 96.5, 99.5, 100.0, 100.5, 105.5, 108.0, 109.5, 110.0, 113.0, 116.0, 120.0]
MOLAR = {"N2": 28.0134, "O": 15.9994, "O2": 31.9988, "Ar": 39.948, "He": 4.0026}
AT_86 = {"N2": 1.129794e20, "O": 8.6e16, "O2": 3.030898e19, "Ar": 1.3514e18, "He": 7.5817e14}
# a, b, alpha, Q, U, W, q, u, w: tables 6 and 7 of the standard
GAS = {
    "O": (6.986e20, 0.75, 0.0, -5.809644e-4, 56.90311, 2.706240e-5, -3.416248e-3, 97.0, 5.008765e-4),
    "O2": (4.863e20, 0.75, 0.0, 1.366212e-4, 86.0, 8.333333e-5, 0.0, 97.0, 0.0),
    "Ar": (4.487e20, 0.87, 0.0, 9.434079e-5, 86.0, 8.333333e-5, 0.0, 97.0, 0.0),
    "He": (1.7e21, 0.691, -0.4, -2.457369e-4, 86.0, 6.666667e-4, 0.0, 97.0, 0.0),
}
TABLES = {86: (6.958e-6, 3.7338e-1), 90: (3.416e-6, 1.8359e-1), 100: (5.604e-7, 3.2011e-2),
          110: (9.708e-8, 7.1042e-3), 120: (2.222e-8, 2.5382e-3)}


def temperature(z):
    A, a, centre = -76.3232, -19.9429, 263.1905
    root = np.sqrt(1.0 - ((np.clip(z, 91.0, 110.0) - 91.0) / a) ** 2)
    T = np.where(z < 91.0, 186.8673, np.where(z < 110.0, centre + A * root, 240.0 + 12.0 * (z - 110.0)))
    slope = np.where(z < 91.0, 0.0, np.where(z < 110.0, -A / a * (z - 91.0) / a / root, 12.0))
    return T, slope


def standard():
    z = np.arange(86.0, 120.0 + STEP / 2, STEP)
    T, slope = temperature(z)
    weight = G0 * (R_EARTH / (R_EARTH + z)) ** 2 * 1e3 / (R * T)  # g / (R T) [mol-kg/kg/km]
    total = lambda f: np.concatenate([[0.0], np.cumsum((f[1:] + f[:-1]) / 2 * STEP)])
    mixed = np.where(z <= 100.0, M0, MOLAR["N2"])
    n = {"N2": AT_86["N2"] * T[0] / T * np.exp(-total(mixed * weight))}
    eddy = np.where(z < 95.0, 1.2e2, 0.0)
    s = (z >= 95.0) & (z < 115.0)
    eddy[s] = 1.2e2 * np.exp(1.0 - 400.0 / (400.0 - (z[s] - 95.0) ** 2))
    for gas, (a, b, alpha, Q, U, W, q, u, w) in GAS.items():
        others = ["N2"] if gas in ("O", "O2") else ["N2", "O", "O2"]
        N = sum(n[k] for k in others)
        M = np.where(z <= 100.0, M0, sum(n[k] * MOLAR[k] for k in others) / N)
        D = a * (T / 273.15) ** b / N
        f = D / (D + eddy) * (weight * (MOLAR[gas] + M * eddy / D) + alpha * slope / T)
        low = np.minimum(z, 97.0)
        flux = Q * (z - U) ** 2 * np.exp(-W * (z - U) ** 3) + q * (u - low) ** 2 * np.exp(-w * (u - low) ** 3)
        n[gas] = AT_86[gas] * T[0] / T * np.exp(-total(f + flux))
    rho = sum(n[k] * MOLAR[k] for k in n) / AVOGADRO
    return z, rho, sum(n.values()) * 1.380622e-23 * T


if __name__ == "__main__":
    z, rho, p = standard()
    at = lambda km: round((km - 86.0) / STEP)
    for km, (r, q) in TABLES.items():
        print(f"{km:4d} km  density {rho[at(km)] / r - 1:+.1e}  pressure {p[at(km)] / q - 1:+.1e}")
    lp, lr = np.log(p / p[0]), np.log(rho / rho[0])
    dp, dr = np.gradient(lp, z), np.gradient(lr, z)
    worst = 0.0
    for a, b in zip(NODES, NODES[1:]):
        i, j, h = at(a), at(b), b - a
        x = (z[i : j + 1] - a) / h
        for y, d in ((lp, dp), (lr, dr)):
            fit = (1 + 2 * x) * (1 - x) ** 2 * y[i] + x * (1 - x) ** 2 * h * d[i]
            fit += x * x * (3 - 2 * x) * y[j] + x * x * (x - 1) * h * d[j]
            worst = max(worst, abs(fit - y[i : j + 1]).max())
    print(f"largest error between the nodes: {worst:.1e}")
    for km in NODES:
        k = at(km)
        print(f"            Node{{ {km}, {lp[k]:.9f}, {dp[k]:.9f}, {lr[k]:.9f}, {dr[k]:.9f} }},")
    for km in (88.0, 93.0, 98.0, 103.0, 107.0, 112.0, 118.0):
        print(f"        {{ {km}e3, {rho[at(km)]:.6e}, {p[at(km)]:.6e}, {temperature(np.array(km))[0]:.4f} }},")
