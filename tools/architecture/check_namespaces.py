#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
# License-Filename: LICENSE
"""ADR-0001 / ADR-0003: Math names no namespace of a component it may not depend on.

check_dependencies.py rejects forbidden include edges, but a header can name another component's namespace
without including it (it compiles only when the consumer happens to include the other header first, or through
a using-declaration supplied elsewhere). The scalar helpers lived in Aetherion::ODE::RKMK::Core for that reason
until they moved to Aetherion::Math. This check fails if code (not comments) in a canonical Math source spells a
namespace owned by Environment, Dynamics, Estimation, Replay, FMU or Application.

The legacy forwarding headers under Aetherion/ODE/RKMK/ are classified as Math by components.json but exist to
name the old ODE spellings, so they are not scanned here.

Usage: check_namespaces.py [--root DIR]      (exit 1 on any violation)
"""
import argparse
import re
import subprocess
import sys
from pathlib import Path

MATH_PREFIXES = ("Aetherion/Math/", "src/Math/", "Aetherion/Spatial/")
SUFFIXES = (".h", ".hpp", ".inl", ".cpp", ".cc", ".cxx")
FORBIDDEN = ("ODE", "RigidBody", "FlightDynamics", "Simulation", "Serialization", "Examples", "Application",
             "Estimation", "Coordinate", "Environment", "FMU")
# A forbidden namespace written as a qualifier: "ODE::x", "::ODE::x", "Aetherion::ODE::x", or "namespace ODE".
NAME_RE = re.compile(r"(?<![\w:])(?:::)?(?:Aetherion::)?(" + "|".join(FORBIDDEN) + r")::"
                     r"|\bnamespace\s+(?:Aetherion::)?(" + "|".join(FORBIDDEN) + r")\b")
COMMENT_RE = re.compile(r"/\*.*?\*/|//[^\n]*|\"(?:\\.|[^\"\\])*\"", re.S)


def strip_comments_and_strings(text: str) -> str:
    return COMMENT_RE.sub(lambda m: re.sub(r"[^\n]", " ", m.group(0)), text)


def scan(root: Path, files):
    bad = []
    for rel in files:
        if not rel.startswith(MATH_PREFIXES) or not rel.endswith(SUFFIXES):
            continue
        try:
            text = (root / rel).read_text(encoding="utf-8", errors="replace")
        except OSError:
            continue
        for n, line in enumerate(strip_comments_and_strings(text).splitlines(), 1):
            for m in NAME_RE.finditer(line):
                bad.append((rel, n, m.group(1) or m.group(2)))
    return bad


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--root", default=".")
    root = Path(ap.parse_args().root).resolve()
    files = subprocess.check_output(["git", "-C", str(root), "ls-files"], text=True).split("\n")
    bad = scan(root, [f for f in files if f])
    for rel, n, ns in bad:
        print(f"FORBIDDEN {rel}:{n}: Math names namespace {ns} (ADR-0001: Math depends on no other component)")
    print(f"namespace check: {len(bad)} forbidden reference(s)")
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main())
