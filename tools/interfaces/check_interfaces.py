#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
# License-Filename: LICENSE
"""The versioned interfaces in interfaces/ are frozen, well formed and documented.

Fails if a contract file differs from its recorded SHA-256, has no recorded
SHA-256, names a port twice, or disagrees with the ports its documentation page
lists. See interfaces/README.md.

Usage: check_interfaces.py [--root DIR]      (exit 1 on any violation)
"""
import argparse
import hashlib
import itertools
import json
import re
import sys
from pathlib import Path


def expand(text):
    """a_{x,y}_b -> a_x_b, a_y_b"""
    parts = re.split(r"\{([^}]*)\}", text)
    choices = [p.split(",") if i % 2 else [p] for i, p in enumerate(parts)]
    return {"".join(c) for c in itertools.product(*choices)}


def documented_ports(page):
    """Ports named in the first column of the page's first table."""
    table = page.split("Rules\n-----")[0]
    ports = set()
    for row in re.findall(r"^   \* - (.*)$", table, re.MULTILINE):
        for literal in re.findall(r"``([^`]+)``", row):
            ports |= expand(literal)
    return ports


def check(root):
    errors = []
    folder = root / "interfaces"
    sums = {}
    for line in (folder / "SHA256SUMS").read_text(encoding="utf-8").splitlines():
        digest, name = line.split()
        sums[name] = digest
    files = {p.name for p in folder.glob("*.json")}
    errors += [f"{n}: recorded in SHA256SUMS but missing" for n in sorted(sums.keys() - files)]
    for name in sorted(files):
        raw = (folder / name).read_bytes()
        if sums.get(name) != hashlib.sha256(raw).hexdigest():
            errors.append(f"{name}: does not match SHA256SUMS; a published version must not change")
        spec = json.loads(raw)
        if name != f"{spec['interface']}_v{spec['version']}.json":
            errors.append(f"{name}: file name does not match its interface and version")
        ports = [p["name"] for p in spec["ports"]]
        if len(ports) != len(set(ports)):
            errors.append(f"{name}: duplicate port")
        documented = documented_ports((root / spec["documentation"]).read_text(encoding="utf-8"))
        for port in sorted(documented ^ set(ports)):
            errors.append(f"{name}: {port} is not in both the contract and {spec['documentation']}")
    return errors


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--root", default=".")
    errors = check(Path(ap.parse_args().root).resolve())
    for e in errors:
        print(f"INTERFACE {e}")
    print(f"interface check: {len(errors)} problem(s)")
    return 1 if errors else 0


if __name__ == "__main__":
    sys.exit(main())
