#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
"""Negative controls for the ADR-0001 CMake link-direction guards.

Configures tools/architecture/link_fixtures once per case. The permitted graph must configure; every deliberately
forbidden edge (direct or transitive) must make the configure step fail with the guard's message. A guard that stops
firing therefore fails this test.

    python3 tools/architecture/test_link_guards.py
"""
import shutil
import subprocess
import tempfile
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
FIXTURE = ROOT / "tools" / "architecture" / "link_fixtures"

# case -> (guarded target, forbidden targets of which the message must name one). Linking the aggregate also reaches
# Dynamics, so the first guard to fire may name either.
FORBIDDEN = {
    "math_to_environment": ("Aetherion::Math", "Aetherion::Environment"),
    "estimation_to_dynamics": ("Aetherion::Estimation", "Aetherion::Dynamics"),
    "estimation_to_dynamics_transitive": ("Aetherion::Estimation", "Aetherion::Dynamics"),
    "replay_to_aggregate": ("Aetherion::Replay", ("Aetherion::Aetherion", "Aetherion::Dynamics")),
    "estimation_to_fmu": ("Aetherion::Estimation", "Aetherion::FMU"),
    "dynamics_to_fmu": ("Aetherion::Dynamics", "Aetherion::FMU"),
    "fmu_to_dynamics": ("Aetherion::FMU", "Aetherion::Dynamics"),
    "fmu_to_estimation_transitive": ("Aetherion::FMU", "Aetherion::Estimation"),
    "daveml_to_environment": ("Aetherion::DAVEML", "Aetherion::Environment"),
    "daveml_to_fmu": ("Aetherion::DAVEML", "Aetherion::FMU"),
    "estimation_to_daveml": ("Aetherion::Estimation", "Aetherion::DAVEML"),
    "bridge_to_dynamics": ("aetherion_px4_bridge_core", "Aetherion::Dynamics"),
    "bridge_to_estimation_transitive": ("aetherion_px4_bridge_core", "Aetherion::Estimation"),
    "dynamics_to_bridge": ("Aetherion::Dynamics", "aetherion_px4_bridge_core"),
    "environment_to_ecos": ("Aetherion::Environment", "libecos"),
}

# ADR-0007: with AETHERION_WITH_AD=OFF no component links CppAD, directly or through another library.
FORBIDDEN_AD_FREE = ("ad_free_cppad", "ad_free_cppad_transitive")


def configure(case: str):
    build = Path(tempfile.mkdtemp(prefix=f"aeth_link_{case}_"))
    try:
        return subprocess.run(
            ["cmake", "-S", str(FIXTURE), "-B", str(build),
             f"-DAETHERION_SOURCE_DIR={ROOT}", f"-DCASE={case}"],
            capture_output=True, text=True)
    finally:
        shutil.rmtree(build, ignore_errors=True)


@unittest.skipUnless(shutil.which("cmake"), "cmake not found")
class LinkGuards(unittest.TestCase):
    def test_permitted_graph_configures(self):
        for case in ("ok", "ad_free_ok"):
            with self.subTest(case=case):
                r = configure(case)
                self.assertEqual(r.returncode, 0, r.stderr)
                self.assertIn(f"case '{case}' accepted", r.stdout)

    def test_cppad_is_rejected_without_ad(self):
        for case in FORBIDDEN_AD_FREE:
            with self.subTest(case=case):
                r = configure(case)
                self.assertNotEqual(r.returncode, 0, f"{case} configured but must be rejected")
                message = " ".join(r.stderr.split())
                self.assertIn("ADR-0007", message)
                self.assertIn("must not depend on CppAD::cppad", message)

    def test_forbidden_edges_are_rejected(self):
        for case, (guarded, forbidden) in FORBIDDEN.items():
            with self.subTest(case=case):
                r = configure(case)
                self.assertNotEqual(r.returncode, 0, f"{case} configured but must be rejected")
                message = " ".join(r.stderr.split())  # CMake wraps long messages
                self.assertIn("ADR-0001", message)
                names = (forbidden,) if isinstance(forbidden, str) else forbidden
                self.assertTrue(any(f"{guarded} must not depend on {n}" in message for n in names), message)

    def test_unknown_case_is_an_error_not_a_pass(self):
        r = configure("no_such_case")
        self.assertNotEqual(r.returncode, 0)
        self.assertIn("unknown CASE", r.stderr)


if __name__ == "__main__":
    unittest.main()
