#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
# License-Filename: LICENSE
"""Negative controls for check_constants.py."""
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

HERE = Path(__file__).resolve().parent
CHECK = HERE / "check_constants.py"


def run(files):
    with tempfile.TemporaryDirectory() as d:
        root = Path(d)
        subprocess.run(["git", "init", "-q", str(root)], check=True)
        for rel, text in files.items():
            p = root / rel
            p.parent.mkdir(parents=True, exist_ok=True)
            p.write_text(text)
        subprocess.run(["git", "-C", str(root), "add", "-A"], check=True)
        r = subprocess.run([sys.executable, str(CHECK), "--root", str(root)], capture_output=True, text=True)
        return r.returncode, r.stdout


class CheckConstants(unittest.TestCase):
    def test_clean_tree_passes(self):
        rc, _ = run({"Aetherion/Environment/WGS84.h": "constexpr double k = 7.2921150e-5;\n",
                     "src/a.cpp": "double w = Aetherion::Environment::WGS84::kRotationRate_rad_s;\n"})
        self.assertEqual(rc, 0)

    def test_duplicate_in_example_fails(self):
        rc, out = run({"src/Examples/x.cpp": "constexpr double kOmegaE = 7.2921150e-5;\n"})
        self.assertEqual(rc, 1)
        self.assertIn("src/Examples/x.cpp:1", out)

    def test_other_spellings_fail(self):
        for lit in ("7.292115e-5", "7.2921150E-5", "7.2921150e-05"):
            rc, _ = run({"Aetherion/a.h": f"double w = {lit};\n"})
            self.assertEqual(rc, 1, lit)

    def test_tests_and_comments_are_allowed(self):
        rc, _ = run({"tests/t.cpp": "constexpr double k = 7.2921150e-5;\n",
                     "Aetherion/a.h": "// omega_E = 7.2921150e-5 rad/s\ndouble x = 1.0;\n"})
        self.assertEqual(rc, 0)


if __name__ == "__main__":
    unittest.main()
