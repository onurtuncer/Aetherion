#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
# License-Filename: LICENSE
"""Negative controls for check_namespaces.py."""
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

HERE = Path(__file__).resolve().parent
CHECK = HERE / "check_namespaces.py"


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


class CheckNamespaces(unittest.TestCase):
    def test_clean_math_passes(self):
        rc, _ = run({"Aetherion/Math/Lie/SO3.h": "namespace Aetherion::Math::Lie::SO3 {\n"
                                                 "S A = ::Aetherion::Math::sqrt_s(x);\n}\n",
                     "Aetherion/Spatial/Skew.h": "namespace Aetherion::Spatial { Math::Lie::SE3<S> g; }\n"})
        self.assertEqual(rc, 0)

    def test_old_scalar_spelling_fails(self):
        # The defect this check was written for: Math spelling the ODE-owned helper namespace.
        rc, out = run({"Aetherion/Math/Lie/SO3.h": "S A;\nODE::RKMK::Core::so3_ABC(t2, A, B, C);\n"})
        self.assertEqual(rc, 1)
        self.assertIn("Aetherion/Math/Lie/SO3.h:2", out)

    def test_qualified_and_declared_spellings_fail(self):
        for code in ("x = ::Aetherion::Estimation::foo();", "x = Aetherion::FlightDynamics::f();",
                     "using Environment::WGS84::kSemiMajorAxis_m;", "namespace Aetherion::ODE::RKMK::Core {}",
                     "namespace Coordinate { }"):
            rc, _ = run({"src/Math/a.cpp": code + "\n"})
            self.assertEqual(rc, 1, code)

    def test_comments_strings_forwarders_and_other_components_are_allowed(self):
        rc, _ = run({"Aetherion/Math/a.h": "// formerly ODE::RKMK::Core::sqrt_s\n/* Estimation::X */\n"
                                           "const char* s = \"ODE::x\";\nint y;\n",
                     "Aetherion/ODE/RKMK/Core/Scalar.h": "namespace Aetherion::ODE::RKMK::Core { using X; }\n",
                     "Aetherion/Estimation/a.h": "auto r = ODE::RKMK::Core::sqrt_s(x);\n",
                     "Aetherion/Math/b.h": "using MyODE::thing; int MathEstimation::x;\n"})
        self.assertEqual(rc, 0)


if __name__ == "__main__":
    unittest.main()
