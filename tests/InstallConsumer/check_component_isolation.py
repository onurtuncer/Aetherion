#!/usr/bin/env python3
# Project: Aetherion Copyright (c) 2025-2026, Onur Tuncer, PhD, Istanbul Technical University
# SPDX-License-Identifier: MIT License-Filename: LICENSE
"""Check that find_package(Aetherion COMPONENTS ...) defines only what was requested (ADR-0001).

usage: check_component_isolation.py <install prefix> [--no-dynamics]

Runs tests/InstallConsumer/ComponentIsolation once per request, each in a fresh configure, against an installed (and
preferably relocated) prefix. --no-dynamics is for an AETHERION_BUILD_DYNAMICS=OFF installation: Dynamics must then be
rejected when required and skipped when optional.
"""
import pathlib
import subprocess
import sys
import tempfile

HERE = pathlib.Path(__file__).resolve().parent / "ComponentIsolation"

# request -> components that must exist afterwards. Dependencies: Environment <- Math; Estimation, Dynamics <-
# Environment; Replay <- Estimation. FMU depends on no other component. The aggregate only when nothing is named.
MATRIX = [
    ("Math", ["Math"]),
    ("Environment", ["Math", "Environment"]),
    ("Estimation", ["Math", "Environment", "Estimation"]),
    ("Replay", ["Math", "Environment", "Estimation", "Replay"]),
    ("FMU", ["FMU"]),
    ("Estimation;FMU", ["Math", "Environment", "Estimation", "FMU"]),
]
DYNAMICS = [
    ("Dynamics", ["Math", "Environment", "Dynamics"]),
    ("Dynamics;FMU", ["Math", "Environment", "Dynamics", "FMU"]),
]
EVERYTHING = ["Math", "Environment", "Estimation", "Replay", "FMU", "Aetherion"]


def configure(prefix, request, expect):
    with tempfile.TemporaryDirectory() as build:
        cmd = ["cmake", "-S", str(HERE), "-B", build, f"-DCMAKE_PREFIX_PATH={prefix}", f"-DREQUEST={request}",
               "-DEXPECT=" + ";".join(expect)]
        return subprocess.run(cmd, capture_output=True, text=True)


def main():
    if len(sys.argv) < 2:
        sys.exit(__doc__)
    prefix = sys.argv[1]
    no_dynamics = "--no-dynamics" in sys.argv[2:]
    failures = []

    cases = list(MATRIX) + ([] if no_dynamics else DYNAMICS)
    cases.append(("", EVERYTHING if no_dynamics else EVERYTHING + ["Dynamics"]))
    for request, expect in cases:
        result = configure(prefix, request, expect)
        print(f"{'ok  ' if result.returncode == 0 else 'FAIL'} COMPONENTS '{request}' -> {expect}")
        if result.returncode != 0:
            failures.append(request)
            print(result.stderr.strip())

    if no_dynamics:
        # Required: must fail. Optional: must succeed and define no Dynamics (the matrix run checks the targets).
        result = configure(prefix, "Dynamics", ["Math", "Environment", "Dynamics"])
        rejected = result.returncode != 0
        print(f"{'ok  ' if rejected else 'FAIL'} required Dynamics is rejected without the Dynamics component")
        if not rejected:
            failures.append("required Dynamics accepted")

    if failures:
        sys.exit(f"{len(failures)} component isolation check(s) failed: {failures}")
    print("component isolation: all checks passed")


if __name__ == "__main__":
    main()
