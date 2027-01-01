#!/usr/bin/env python3
# ------------------------------------------------------------------------------
# Project: Aetherion
# Copyright(c) 2025-2027, Onur Tuncer, PhD, Istanbul Technical University
#
# SPDX-License-Identifier: MIT
# License-Filename: LICENSE
# ------------------------------------------------------------------------------
"""
Checks that the documentation keeps its shape:

* every page is in a table of contents;
* tutorials and how-to guides are where they belong and are named so;
* doc/build_options.rst lists the CMake options and presets that exist, and no other;
* every figure exists, or has a TikZ source from which the site build makes it.

    python3 tools/docs/check_docs.py
"""

import json
import pathlib
import re
import sys

KINDS = {"howto": ("How-to guides", "How to "), "tutorials": ("Tutorials", "Tutorial: ")}


def read(path):
    return path.read_text(encoding="utf-8-sig")


def toctrees(doc):
    """{page: caption} over all tables of contents; nested ones take the caption of their parent page."""
    found = {}
    for page in sorted(doc.rglob("*.rst")):
        text = read(page)
        for block in re.finditer(r"^( *)\.\. toctree::\n((?:\1 +.*\n|\n)+)", text + "\n", re.M):
            lines = [line.strip() for line in block.group(2).splitlines() if line.strip()]
            caption = next((line[10:] for line in lines if line.startswith(":caption: ")), "")
            for entry in (line for line in lines if not line.startswith(":")):
                target = (page.parent / (entry + ".rst")).resolve().relative_to(doc.resolve())
                found[target.as_posix()] = (caption, page.relative_to(doc).as_posix())
    return found


def caption_of(page, trees):
    while page in trees:
        caption, parent = trees[page]
        if parent == "index.rst":
            return caption
        page = parent
    return None


def title(text):
    match = re.search(r"^(\S.*)\n(=+)$", text, re.M)
    return match.group(1) if match else ""


def check_pages(doc):
    errors, trees = [], toctrees(doc)
    for page in sorted(doc.rglob("*.rst")):
        name = page.relative_to(doc).as_posix()
        if name == "index.rst":
            continue
        caption = caption_of(name, trees)
        if caption is None:
            errors.append(f"{name}: in no table of contents")
            continue
        kind = KINDS.get(name.split("/")[0]) if "/" in name else None
        if kind and caption != kind[0]:
            errors.append(f"{name}: listed under '{caption}', belongs under '{kind[0]}'")
        if kind and not title(read(page)).startswith(kind[1]):
            errors.append(f"{name}: the title should begin with '{kind[1].strip()}'")
    return errors


def check_figures(doc):
    errors = []
    for page in sorted(doc.rglob("*.rst")):
        for target in re.findall(r"^ *\.\. (?:figure|image):: (\S+)", read(page), re.M):
            path = (doc / target[1:]) if target.startswith("/") else (page.parent / target)
            made = (doc / "tikz" / (path.name.split(".")[0] + ".tex")).exists()
            if path.suffix == ".pdf":
                errors.append(f"{page.relative_to(doc)}: {target}: a web page cannot show a PDF, write '.*'")
            elif not made and not any(path.parent.glob(path.name)):
                errors.append(f"{page.relative_to(doc)}: {target} does not exist")
    return errors


def check_options(root):
    source = "".join(read(root / "cmake" / f) for f in ("AetherionOptions.cmake", "VcpkgToolchain.cmake"))
    code = re.sub(r"#.*", "", source)
    exist = set(re.findall(r"\boption\(\s*(\w+)", code))
    exist |= set(re.findall(r"\bset\((AETHERION_\w+)\s+\"\"\s+CACHE", code))
    text = read(root / "doc" / "build_options.rst")
    options, _, presets = text.partition("\nPresets\n")
    listed = set(re.findall(r"^   \* - ``(\w+)``", options, re.M))
    data = json.loads(read(root / "CMakePresets.json"))
    have = {p["name"] for p in data["configurePresets"] if not p.get("hidden")}
    named = set(re.findall(r"^   \* - ``([\w-]+)``", presets, re.M))
    errors = [f"build_options.rst: option {n} is missing" for n in sorted(exist - listed)]
    errors += [f"build_options.rst: option {n} does not exist" for n in sorted(listed - exist)]
    errors += [f"build_options.rst: preset {n} is missing" for n in sorted(have - named)]
    errors += [f"build_options.rst: preset {n} does not exist" for n in sorted(named - have)]
    return errors


def main():
    root = pathlib.Path(__file__).resolve().parents[2]
    errors = check_pages(root / "doc") + check_figures(root / "doc") + check_options(root)
    for error in errors:
        print(error)
    print(f"documentation check: {len(errors)} problem(s)")
    return 1 if errors else 0


if __name__ == "__main__":
    sys.exit(main())
