#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
"""Include-boundary inventory and checker for the ADR-0001 component DAG.

Scans C++ sources for #include edges, classifies each file into a target
component (components.json), and reports every cross-component edge. Edges
that violate the declared DAG must be listed in baseline_violations.json
(the recorded baseline). The check fails on:

* a forbidden edge that is not in the baseline (new violation),
* a baseline entry that no longer occurs (stale: remove it, the debt shrank),
* a source file that matches no component rule (unclassified),
* an unresolved Aetherion include (dangling edge),
* an ecos or MAVLink include in Aetherion/ or src/: only the PX4 bridge and the
  tests use them (ADR-0008).
* a CppAD include in Aetherion/ or src/ that an AD-free build would reach, and
  any test for the presence of the CppAD headers (ADR-0007).

Only the include graph is analysed. CMake link edges are inventoried but not
enforced yet (ADR-0001 step 3 introduces the component targets).
"""
import argparse, json, re, subprocess, sys
from collections import defaultdict
from pathlib import Path

INCLUDE_RE = re.compile(r'^\s*#\s*include\s*([<"])([^>"]+)[>"]', re.M)
SRC_EXT = {".h", ".hpp", ".inl", ".cpp", ".cc", ".cxx"}
LINK_RE = re.compile(r'target_link_libraries\s*\(\s*([^\s)]+)([^)]*)\)', re.S)


def tracked_files(root: Path):
    try:  # use git only when root is itself a repository top level (not a fixture)
        top = subprocess.run(["git", "-C", str(root), "rev-parse", "--show-toplevel"],
                             check=True, capture_output=True, text=True).stdout.strip()
        if Path(top).resolve() == root.resolve():
            out = subprocess.run(["git", "-C", str(root), "ls-files"], check=True,
                                 capture_output=True, text=True).stdout.split("\n")
            return [f for f in out if f]
    except (subprocess.CalledProcessError, FileNotFoundError):
        pass
    return sorted(p.relative_to(root).as_posix() for p in root.rglob("*") if p.is_file())


def scope_of(path: str) -> str:
    if path.startswith("tests/"):
        return "test"
    return "public" if path.startswith("Aetherion/") else "src"


def classify(path, rules):
    for r in rules:
        if path.startswith(r["prefix"]):
            return r["component"]
    return None


def external_of(inc, ext):
    best = None
    for k, v in ext.items():
        if inc == k or inc.startswith(k + "/") or inc.startswith(k + "."):
            if best is None or len(k) > len(best[0]):
                best = (k, v)
    return best[1] if best else None


COMMENT_RE = re.compile(r'/\*.*?\*/|//[^\n]*', re.S)


def strip_comments(text: str) -> str:
    """Blank out comments (keeping newlines) so commented-out includes are ignored."""
    return COMMENT_RE.sub(lambda m: re.sub(r'[^\n]', ' ', m.group(0)), text)


def scan(root: Path, cfg):
    files = [f for f in tracked_files(root)
             if Path(f).suffix in SRC_EXT
             and any(f.startswith(r + "/") for r in cfg["scan_roots"])]
    fileset = set(files)
    comp = {f: classify(f, cfg["rules"]) for f in files}
    edges, unresolved, externals = [], [], defaultdict(set)
    for f in files:
        text = strip_comments((root / f).read_text(errors="replace"))
        for m in INCLUDE_RE.finditer(text):
            kind, inc = m.groups()
            target = None
            if inc in cfg.get("generated_headers", []):
                continue  # written by CMake into the build tree
            if inc.startswith("Aetherion/"):
                target = inc if inc in fileset else None
                if target is None:
                    unresolved.append((f, inc))
                    continue
            elif kind == '"':
                cand = str(Path(f).parent / inc)
                cand = str(Path(cand)).replace("\\", "/")
                if cand in fileset:
                    target = cand
                elif inc in fileset:
                    target = inc
            if target:
                edges.append((f, target))
            else:
                ext = external_of(inc, cfg["external_prefixes"])
                if ext:
                    externals[ext].add(f)
    return files, comp, edges, unresolved, externals


def cmake_links(root: Path):
    out = {}
    for f in tracked_files(root):
        if f.endswith("CMakeLists.txt") and not f.startswith("vendor/"):
            for m in LINK_RE.finditer((root / f).read_text(errors="replace")):
                libs = [t for t in m.group(2).split()
                        if t not in ("PUBLIC", "PRIVATE", "INTERFACE")
                        and not t.startswith("$<")]
                out.setdefault(f, {}).setdefault(m.group(1), []).extend(libs)
    return out


def analyse(root: Path, cfg):
    files, comp, edges, unresolved, externals = scan(root, cfg)
    unclassified = sorted(f for f in files if comp[f] is None
                          and scope_of(f) in cfg["enforced_scopes"])
    allowed = cfg["allowed"]
    cross = defaultdict(list)
    violations = []
    for a, b in edges:
        ca, cb = comp[a], comp[b]
        if ca is None or cb is None or ca == cb:
            continue
        if scope_of(a) not in cfg["enforced_scopes"]:
            cross[(ca, cb)].append((a, b, "test"))
            continue
        ok = cb in allowed.get(ca, [])
        cross[(ca, cb)].append((a, b, "allowed" if ok else "forbidden"))
        if not ok:
            violations.append({"from": a, "to": b,
                               "from_component": ca, "to_component": cb})
    return {"files": files, "comp": comp, "edges": edges, "cross": cross,
            "violations": sorted(violations, key=lambda v: (v["from"], v["to"])),
            "unclassified": unclassified, "unresolved": unresolved,
            "externals": externals}


def to_inventory(root, cfg, res):
    comps = defaultdict(list)
    for f, c in res["comp"].items():
        comps[c or "UNCLASSIFIED"].append(f)
    return {
        "schema": 1,
        "commit": subprocess.run(["git", "-C", str(root), "rev-parse", "HEAD"],
                                 capture_output=True, text=True).stdout.strip(),
        "components": {c: sorted(v) for c, v in sorted(comps.items())},
        "component_edges": [
            {"from": a, "to": b, "count": len(v),
             "forbidden": sum(1 for x in v if x[2] == "forbidden"),
             "kind": sorted({x[2] for x in v})}
            for (a, b), v in sorted(res["cross"].items())],
        "forbidden_file_edges": res["violations"],
        "external_dependencies": {k: sorted(v) for k, v in sorted(res["externals"].items())},
        "cmake_link_edges": cmake_links(root),
    }


def config_cycles(allowed):
    """Return a component cycle in the declared DAG, or None."""
    state = {}
    def visit(n, path):
        if state.get(n) == 1:
            return path[path.index(n):] + [n]
        if state.get(n) == 2:
            return None
        state[n] = 1
        for m in allowed.get(n, []):
            c = visit(m, path + [n])
            if c:
                return c
        state[n] = 2
        return None
    for n in allowed:
        c = visit(n, [])
        if c:
            return c
    return None


FMU_SOURCE_ROOTS = ("src/Examples", "src/Simulation")


def fmu_cmake_source_edges(root: Path):
    """Plant FMU CMake files that compile Application sources directly (an edge the include scan cannot see)."""
    bad = []
    for f in tracked_files(root):
        if f.startswith("src/FMU/") and f.endswith("CMakeLists.txt"):
            for n, line in enumerate((root / f).read_text(errors="replace").splitlines(), 1):
                if line.lstrip().startswith("#"):
                    continue
                if any(r in line for r in FMU_SOURCE_ROOTS):
                    bad.append((f, n, line.strip()))
    return bad


DIRECTIVE_RE = re.compile(r'^\s*#\s*(if|ifdef|ifndef|elif|else|endif|include)\b(.*)$')
AD_GUARD_RE = re.compile(r'^\s*AETHERION_HAS_AD\s*$')
REQUIRE_AD = "Aetherion/Math/RequireAD.h"


def cppad_guard_problems(root: Path, cfg, files):
    """CppAD includes reachable with AETHERION_WITH_AD=OFF, and header-presence tests (ADR-0007).

    An include is accepted inside `#if AETHERION_HAS_AD`, or anywhere after RequireAD.h, which stops an AD-free build.
    """
    bad = []
    for f in files:
        if not f.startswith(("Aetherion/", "src/")):  # tests and the code generators are only built with AD
            continue
        stack, required = [], False
        for n, line in enumerate(strip_comments((root / f).read_text(errors="replace")).splitlines(), 1):
            if "__has_include" in line and "cppad" in line:
                bad.append((f, n, "tests for the CppAD headers; use AETHERION_HAS_AD of <Aetherion/Config.h>"))
                continue
            m = DIRECTIVE_RE.match(line)
            if not m:
                continue
            kind, rest = m.groups()
            if kind in ("if", "ifdef", "ifndef"):
                stack.append(kind == "if" and bool(AD_GUARD_RE.match(rest)))
            elif kind in ("elif", "else"):
                if stack:
                    stack[-1] = False
            elif kind == "endif":
                if stack:
                    stack.pop()
            elif REQUIRE_AD in rest:
                required = True
            elif re.match(r'\s*[<"]cppad/', rest) and not required and not any(stack):
                bad.append((f, n, "includes CppAD without `#if AETHERION_HAS_AD` or RequireAD.h"))
    return bad


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--root", default=str(Path(__file__).resolve().parents[2]))
    ap.add_argument("--config", default=str(Path(__file__).with_name("components.json")))
    ap.add_argument("--baseline", default=str(Path(__file__).with_name("baseline_violations.json")))
    ap.add_argument("--inventory", help="write machine-readable inventory JSON here")
    ap.add_argument("--write-baseline", action="store_true",
                    help="record current violations as the baseline (review the diff!)")
    a = ap.parse_args(argv)
    root = Path(a.root)
    cfg = json.loads(Path(a.config).read_text())
    cyc = config_cycles(cfg["allowed"])
    if cyc:
        print("CYCLE        declared component graph is not a DAG: " + " -> ".join(cyc))
        return 1
    res = analyse(root, cfg)
    if a.inventory:
        Path(a.inventory).write_text(json.dumps(to_inventory(root, cfg, res), indent=2) + "\n")

    key = lambda v: (v["from"], v["to"])
    if a.write_baseline:
        Path(a.baseline).write_text(json.dumps(
            {"schema": 1, "violations": res["violations"]}, indent=2) + "\n")
        print(f"baseline written: {len(res['violations'])} violations")
        return 0
    base = {}
    if Path(a.baseline).exists():
        base = {key(v): v for v in json.loads(Path(a.baseline).read_text())["violations"]}
    cur = {key(v): v for v in res["violations"]}
    new = sorted(set(cur) - set(base))
    stale = sorted(set(base) - set(cur))
    rc = 0
    for f in res["unclassified"]:
        print(f"UNCLASSIFIED {f}"); rc = 1
    for f, i in res["unresolved"]:
        print(f"UNRESOLVED   {f} includes {i}"); rc = 1
    for ext in cfg.get("bridge_only_externals", []):
        for f in sorted(res["externals"].get(ext, ())):
            if f.startswith(("Aetherion/", "src/")):
                print(f"FORBIDDEN    {f} includes {ext}, which only tools/px4_bridge may use (ADR-0008)"); rc = 1
    for f, n, why in cppad_guard_problems(root, cfg, res["comp"]):
        print(f"UNGUARDED    {f}:{n} {why}"); rc = 1
    for f, n, line in fmu_cmake_source_edges(root):
        print(f"FORBIDDEN    {f}:{n} (PlantFMU) compiles an Application source: {line}"); rc = 1
    for k in new:
        v = cur[k]
        print(f"FORBIDDEN    {v['from']} ({v['from_component']}) -> {v['to']} ({v['to_component']})"); rc = 1
    for k in stale:
        print(f"STALE        baseline entry no longer present: {k[0]} -> {k[1]}"); rc = 1
    print(f"{len(res['files'])} files, {len(res['edges'])} include edges, "
          f"{len(cur)} forbidden ({len(base)} baselined), "
          f"{len(new)} new, {len(stale)} stale")
    return rc


if __name__ == "__main__":
    sys.exit(main())
