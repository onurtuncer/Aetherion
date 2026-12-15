#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
# License-Filename: LICENSE
"""ADR-0002: physical constants have one definition.

Fails if a source file outside the allowed locations contains a literal copy of a
constant that has a single authoritative definition. Today: the WGS-84 Earth
rotation rate. Tests may keep an independent literal as the oracle that pins the
library value, so tests/ is allowed.

Usage: check_constants.py [--root DIR]      (exit 1 on any violation)
"""
import argparse
import re
import subprocess
import sys
from pathlib import Path

# name -> (regex of the literal, files allowed to contain it, authoritative definition)
CONSTANTS = {
    "Earth rotation rate": (
        re.compile(r"7\.292115(?:0+)?e-?0?5\b", re.IGNORECASE),
        ("Aetherion/Environment/WGS84.h",),
        "Environment::WGS84::kRotationRate_rad_s",
    ),
}
ALLOWED_PREFIXES = ("tests/", "doc/", "vendor/", "tools/architecture/")
SUFFIXES = (".h", ".hpp", ".cpp", ".cc", ".cxx", ".c")
COMMENT = re.compile(r"^\s*(//|\*|/\*)")


def scan(root: Path, files):
    bad = []
    for rel in files:
        if not rel.endswith(SUFFIXES) or rel.startswith(ALLOWED_PREFIXES):
            continue
        try:
            text = (root / rel).read_text(encoding="utf-8", errors="replace")
        except OSError:
            continue
        for n, line in enumerate(text.splitlines(), 1):
            if COMMENT.match(line):  # prose that quotes the value is fine
                continue
            for name, (rx, allowed, home) in CONSTANTS.items():
                if rel not in allowed and rx.search(line):
                    bad.append((rel, n, name, home))
    return bad


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--root", default=".")
    root = Path(ap.parse_args().root).resolve()
    files = subprocess.check_output(["git", "-C", str(root), "ls-files"], text=True).split("\n")
    bad = scan(root, [f for f in files if f])
    for rel, n, name, home in bad:
        print(f"DUPLICATE {rel}:{n}: literal {name}; use {home}")
    print(f"constants check: {len(bad)} duplicate literal(s)")
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main())
