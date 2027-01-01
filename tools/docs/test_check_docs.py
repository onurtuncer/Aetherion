#!/usr/bin/env python3
# ------------------------------------------------------------------------------
# Project: Aetherion
# Copyright(c) 2025-2027, Onur Tuncer, PhD, Istanbul Technical University
#
# SPDX-License-Identifier: MIT
# License-Filename: LICENSE
# ------------------------------------------------------------------------------
"""Proves that check_docs.py finds the faults it is there for."""

import json
import pathlib
import tempfile
import unittest

import check_docs

INDEX = ".. toctree::\n   :caption: How-to guides\n\n   howto/a\n\n.. toctree::\n   :caption: Reference\n\n   b\n"


class CheckDocs(unittest.TestCase):
    def setUp(self):
        directory = tempfile.TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        self.root = pathlib.Path(directory.name)
        self.write("doc/index.rst", INDEX)
        self.write("doc/howto/a.rst", "How to do a\n===========\n")
        self.write("doc/b.rst", "B\n=\n")

    def write(self, name, text):
        path = self.root / name
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(text, encoding="utf-8")

    def pages(self):
        return check_docs.check_pages(self.root / "doc")

    def test_good_tree(self):
        self.assertEqual(self.pages(), [])

    def test_orphan(self):
        self.write("doc/c.rst", "C\n=\n")
        self.assertIn("in no table of contents", self.pages()[0])

    def test_wrong_place(self):
        self.write("doc/index.rst", INDEX.replace("   howto/a\n", "").replace("   b\n", "   b\n   howto/a\n"))
        self.assertIn("belongs under 'How-to guides'", self.pages()[0])

    def test_wrong_title(self):
        self.write("doc/howto/a.rst", "Doing a\n=======\n")
        self.assertIn("should begin with 'How to'", self.pages()[0])

    def test_figures(self):
        self.write("doc/b.rst", "B\n=\n\n.. figure:: x.pdf\n\n.. figure:: y.png\n\n.. figure:: z.*\n")
        self.write("doc/tikz/z.tex", "")
        errors = check_docs.check_figures(self.root / "doc")
        self.assertEqual(len(errors), 2)

    def test_options(self):
        self.write("cmake/AetherionOptions.cmake", "option(\n  REAL \"x\" ON)\n# option(COMMENT)\n")
        self.write("cmake/VcpkgToolchain.cmake", 'set(AETHERION_ROOT ""\n    CACHE PATH "y")\n')
        self.write("CMakePresets.json", json.dumps({"configurePresets": [{"name": "fast"}, {"name": "base", "hidden": True}]}))
        self.write("doc/build_options.rst", "   * - ``REAL``\n   * - ``GONE``\n\nPresets\n\n   * - ``slow``\n")
        errors = check_docs.check_options(self.root)
        self.assertEqual([e.split(": ")[1] for e in errors],
                         ["option AETHERION_ROOT is missing", "option GONE does not exist", "preset fast is missing",
                          "preset slow does not exist"])


if __name__ == "__main__":
    unittest.main()
