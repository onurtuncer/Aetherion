#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
"""Tests for check_dependencies.py, including the ADR-0001 negative fixtures:
the checker must detect deliberately forbidden edges."""
import contextlib, io, json, tempfile, unittest
from pathlib import Path

import check_dependencies as cd

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
CONFIG = HERE / "components.json"
EMPTY = {"schema": 1, "violations": []}


def run(root, baseline, extra=()):
    with tempfile.TemporaryDirectory() as t:
        b = Path(t) / "baseline.json"
        b.write_text(json.dumps(baseline))
        out = io.StringIO()
        with contextlib.redirect_stdout(out):
            rc = cd.main(["--root", str(root), "--config", str(CONFIG),
                          "--baseline", str(b), *extra])
    return rc, out.getvalue()


class RepoBaseline(unittest.TestCase):
    def test_repository_matches_recorded_baseline(self):
        with contextlib.redirect_stdout(io.StringIO()):
            rc = cd.main(["--root", str(ROOT)])
        self.assertEqual(rc, 0)


class NegativeFixtures(unittest.TestCase):
    def test_math_including_dynamics_is_rejected(self):
        rc, out = run(HERE / "fixtures/math_includes_dynamics", EMPTY)
        self.assertEqual(rc, 1)
        self.assertIn("FORBIDDEN", out)
        self.assertIn("(Math) -> Aetherion/FlightDynamics/Thing.h (Dynamics)", out)

    def test_component_including_aggregate_is_rejected(self):
        rc, out = run(HERE / "fixtures/dynamics_includes_aggregate", EMPTY)
        self.assertEqual(rc, 1)
        self.assertIn("(Dynamics) -> Aetherion/Aetherion.h (Aggregate)", out)

    def test_baselined_violation_passes_but_goes_stale_when_fixed(self):
        fx = HERE / "fixtures/math_includes_dynamics"
        base = {"schema": 1, "violations": [{
            "from": "Aetherion/Spatial/Bad.h",
            "to": "Aetherion/FlightDynamics/Thing.h",
            "from_component": "Math", "to_component": "Dynamics"}]}
        rc, _ = run(fx, base)
        self.assertEqual(rc, 0)
        rc, out = run(HERE / "fixtures/dynamics_includes_aggregate", base)
        self.assertEqual(rc, 1)
        self.assertIn("STALE", out)


class BridgeOnlyExternals(unittest.TestCase):
    """ADR-0008: no component sees a MAVLink or ecos header."""

    def test_component_including_mavlink_or_ecos_is_rejected(self):
        for include, name in (("mavlink/protocol.h", "MAVLink"), ("ecos/model.hpp", "ecos")):
            with self.subTest(include=include), tempfile.TemporaryDirectory() as t:
                f = Path(t) / "Aetherion/Environment/X.h"
                f.parent.mkdir(parents=True)
                f.write_text(f"#include <{include}>\n")
                rc, out = run(t, EMPTY)
                self.assertEqual(rc, 1)
                self.assertIn(f"includes {name}", out)


class ConfigSanity(unittest.TestCase):
    def test_declared_graph_is_a_dag(self):
        cfg = json.loads(CONFIG.read_text())
        self.assertIsNone(cd.config_cycles(cfg["allowed"]))

    def test_cycle_is_detected(self):
        self.assertEqual(cd.config_cycles({"A": ["B"], "B": ["A"]}), ["A", "B", "A"])

    def test_commented_include_is_ignored(self):
        text = cd.strip_comments('/*\n#include "x"\n*/\n// #include "y"\n#include "z"\n')
        self.assertEqual([m.group(2) for m in cd.INCLUDE_RE.finditer(text)], ["z"])


if __name__ == "__main__":
    unittest.main()
