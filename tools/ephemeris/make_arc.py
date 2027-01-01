#!/usr/bin/env python3
# ------------------------------------------------------------------------------
# Project: Aetherion
# Copyright(c) 2025-2027, Onur Tuncer, PhD, Istanbul Technical University
#
# SPDX-License-Identifier: MIT
# License-Filename: LICENSE
# ------------------------------------------------------------------------------
"""
Writes the geocentric positions of the Sun and the Moon over a window of time as
one Chebyshev polynomial per axis, for Aetherion::Environment::EphemerisArc.

The source is a JPL ephemeris from PyPI (de405, de421, ...), in its own axes
(ICRF, for orbits the same as J2000). The degree is the lowest that reproduces
the source to the tolerance at ten times as many points as it was fitted to.

    pip install numpy jplephem de405
    python3 tools/ephemeris/make_arc.py --ephemeris de405 --start 2007-11-19 --days 4 \\
        --out data/ephemeris/de405_2007-11-19.txt
"""

import argparse
import datetime
import importlib
import pathlib

import numpy as np
from jplephem import Ephemeris

J2000 = 2451545.0


def geocentric(eph, body, jd, days):
    """Position [m] from the Earth's centre, `days` after the Julian date `jd` in TDB.

    The two parts stay apart: one double resolves a Julian date to 40 us only,
    in which the Earth moves 1 m.
    """
    moon = eph.position("moon", jd, days)
    if body == "MOON":
        return 1e3 * moon
    earth = eph.position("earthmoon", jd, days) - moon / (1.0 + eph.EMRAT)
    return 1e3 * (eph.position("sun", jd, days) - earth)


def fit(eph, body, start, days, tolerance):
    def sample(n):
        tau = np.cos(np.pi * (np.arange(n) + 0.5) / n)
        return tau, geocentric(eph, body, start, 0.5 * days * (1.0 + tau))

    for degree in range(4, 200):
        tau, r = sample(degree + 1)
        c = np.polynomial.chebyshev.chebfit(tau, r.T, degree)
        check, r = sample(10 * (degree + 1))
        error = np.abs(np.polynomial.chebyshev.chebval(check, c) - r).max()
        if error < tolerance:
            return c, error
    raise SystemExit(f"{body}: no polynomial below degree 200 reaches {tolerance} m; take a shorter window")


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--ephemeris", default="de405")
    p.add_argument("--start", required=True, help="first day, 0 h TDB, YYYY-MM-DD")
    p.add_argument("--days", type=float, default=4.0)
    p.add_argument("--tolerance", type=float, default=0.1, help="largest error against the source [m]")
    p.add_argument("--out", type=pathlib.Path, required=True)
    args = p.parse_args()

    eph = Ephemeris(importlib.import_module(args.ephemeris))
    day = datetime.date.fromisoformat(args.start)
    start = day.toordinal() + 1721424.5
    if not eph.jalpha <= start <= start + args.days <= eph.jomega:
        raise SystemExit(f"{args.ephemeris} does not cover this window")

    t0 = (start - J2000) * 86400.0
    lines = ["# SPDX-License-Identifier: MIT",
             "# Geocentric positions in Chebyshev polynomials, axes of the source (ICRF).",
             f"# {args.ephemeris.upper()} of JPL, from {args.start} 0 h TDB for {args.days:g} days.",
             "# Written by tools/ephemeris/make_arc.py. After each 'arc' line: x y z [m] of T0, T1, ...",
             f"source {args.ephemeris.upper()}"]
    for body in ("SUN", "MOON"):
        c, error = fit(eph, body, start, args.days, args.tolerance)
        print(f"{body}: degree {len(c) - 1}, largest error {error:.1e} m")
        lines.append(f"arc {body} {t0!r} {t0 + 86400.0 * args.days!r} {len(c) - 1}")
        lines += [" ".join(f"{v:.17g}" for v in row) for row in c]
    args.out.write_text("\n".join(lines) + "\n", encoding="utf-8", newline="\n")


if __name__ == "__main__":
    main()
