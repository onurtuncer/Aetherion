#!/usr/bin/env python3
# ------------------------------------------------------------------------------
# Project: Aetherion
# Copyright(c) 2025-2027, Onur Tuncer, PhD, Istanbul Technical University
#
# SPDX-License-Identifier: MIT
# License-Filename: LICENSE
# ------------------------------------------------------------------------------
"""
Writes states.csv and atmosphere.csv from nesc_orbital.json. README.md says where
that file is from.

    python3 data/Orbital_checkcases/extract.py nesc_orbital.json
"""

import hashlib
import json
import pathlib
import sys

SHA256 = "82e0ffb966d68ae03f24df07b7b6f280a92f9cafe26e6577868a6b99f5951aa0"

raw = pathlib.Path(sys.argv[1]).read_bytes()
if hashlib.sha256(raw).hexdigest() != SHA256:
    raise SystemExit("this is not the file that the data in this directory were made from")
cases = json.loads(raw)["cases"]
here = pathlib.Path(__file__).parent

with open(here / "states.csv", "w", encoding="utf-8", newline="\n") as out:
    out.write("case,sim,time_s,x_m,y_m,z_m,vx_m_s,vy_m_s,vz_m_s,p_rad_s,q_rad_s,r_rad_s,roll_rad,pitch_rad,yaw_rad\n")
    for case in sorted(cases):
        for sim, rows in cases[case]["tools"].items():
            for row in rows:
                values = [row["t"], *row["r"], *row["v"], *row["omega"], *row["euler"]]
                out.write(",".join([case, sim, *(repr(v) for v in values)]) + "\n")

with open(here / "atmosphere.csv", "w", encoding="utf-8", newline="\n") as out:
    out.write("case,time_s,density_kg_m3,temperature_K\n")
    for case in sorted(cases):
        met = cases[case].get("metB")
        for k, (rho, temperature) in enumerate(zip(met["rho"], met["T"], strict=True) if met else ()):
            out.write(f"{case},{k * met['every']},{rho!r},{temperature!r}\n")
