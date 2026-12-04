#!/usr/bin/env python3
"""Commit gate: run only the robot tests affected by what changed (AA-63, owner 2026-12-02).

    python3 tools/affected_tests.py            # select, run, remember the passing state
    python3 tools/affected_tests.py --list     # show the selection and why; run nothing
    python3 tools/affected_tests.py --all      # full suites (only when the owner asks)
    python3 tools/affected_tests.py --since REF  # changes relative to a git ref instead

What counts as changed: every file under robot/, CAD/ and this script whose content differs
from the last state in which the gate passed (content hashes kept in
``.git/affected-tests-state.json``; never committed). With no state yet, changes relative to
HEAD (uncommitted work) are used.

How a change maps to tests (file level, conservative: extra tests are fine, missed ones are
not):

* Python imports (also inside functions, relative imports, ``__import__("inchworm.x")``).
* File references: any string in a .py file, and the text of .sh/.urdf/.srdf/.yaml files,
  that names another file (``"replay_sim.py"``, ``"hardware.yaml"``, ``"policy_test.sh"``,
  mesh names in a URDF) or a script by stem (``_load("calibrate_scanner")``). This is how
  tests that launch scripts in a subprocess are tied to the script and, through the
  script's imports, to the package code it calls.
* Directory scans listed in ``DIR_SCANS`` (tests that glob ``scripts/*.py`` or ``src``).
* Then the closure: a test is selected if it reaches a changed file through these edges.

Always run: the safety-rule tests (TEST_GROUPS["safety"] in tools/update-site-stats.py).
Full suite of a project: its pyproject.toml / uv.lock / conftest.py changed, this script
changed, or a changed data file cannot be tied to any code (reported as the reason).
"""
from __future__ import annotations

import argparse
import ast
import hashlib
import json
import re
import subprocess
import sys
from collections import defaultdict
from dataclasses import dataclass, field
from pathlib import Path

REPO = Path(__file__).resolve().parents[1]
SELF = "tools/affected_tests.py"
SCOPE = ("robot/", "CAD/", SELF)


@dataclass(frozen=True)
class Project:
    name: str
    cwd: str          # repo-relative directory pytest runs in
    tests: str        # repo-relative tests directory
    full_triggers: tuple[str, ...]


PROJECTS = (
    Project("robot", "robot", "robot/tests",
            ("robot/pyproject.toml", "robot/uv.lock", "robot/tests/conftest.py", SELF)),
    Project("lerobot", "robot/lerobot_env", "robot/lerobot_env/tests",
            ("robot/lerobot_env/pyproject.toml", "robot/lerobot_env/uv.lock",
             "robot/lerobot_env/tests/__init__.py", "robot/lerobot_env/tests/conftest.py",
             "robot/lerobot_plugins/lerobot_robot_inchworm/pyproject.toml",
             "robot/pyproject.toml", SELF)),
)

# Tests that scan a whole directory (glob), so any file added or changed there affects them.
DIR_SCANS = {
    "robot/tests/test_script_imports.py": ("robot/scripts/",),
    "robot/tests/test_constants.py": ("robot/src/inchworm/",),
    "robot/tests/test_ast_guard.py": ("robot/src/inchworm/",),
    "robot/tests/test_gripper_lock.py": ("robot/src/inchworm/",),
    "robot/tests/test_servo_bus.py": ("robot/src/inchworm/",),
}

# Owner records (EEPROM backups, measured ranges): no code reads them unless it names them,
# so an unreferenced file here affects nothing (instead of forcing the full suite).
RECORD_DIRS = ("robot/calibration_data/",)

# Files whose string constants are test inputs, not references (the selector's own tests).
NO_STRING_REFS = {"robot/tests/test_affected_tests.py"}

# Never affect tests: notes, docs, owner logs, results.
IGNORED = re.compile(r"(\.md$|\.txt$|^robot/docs/|^robot/udev/|^CAD/Assembly 1\.step$"
                     r"|^robot/lerobot_env/rollout_log\.jsonl$|^robot/calibration_data/.*\.jsonl$)")

CODE_SUFFIXES = {".py", ".sh"}
TEXT_SCANNED = {".sh", ".urdf", ".srdf", ".yaml", ".yml"}
FILENAME = re.compile(r"[\w.-]+\.(?:py|sh|json|yaml|yml|urdf|srdf|gcode|stl|STL|npz|csv)\b")


def git(*args: str, stdin: str | None = None) -> str:
    return subprocess.run(["git", *args], cwd=REPO, check=True, capture_output=True,
                          text=True, input=stdin).stdout


def scope_files() -> list[str]:
    out = git("ls-files", "-co", "--exclude-standard", "--", "robot", "CAD", SELF)
    return sorted(p for p in out.splitlines() if (REPO / p).is_file())


def content_hashes(paths: list[str]) -> dict[str, str]:
    if not paths:
        return {}
    out = git("hash-object", "--stdin-paths", stdin="\n".join(paths) + "\n").split()
    return dict(zip(paths, out))


def state_path() -> Path:
    return REPO / git("rev-parse", "--git-path", "affected-tests-state.json").strip()


def changed_files(since: str | None) -> tuple[set[str], set[str], str]:
    """(changed, deleted, how) for files in SCOPE."""
    files = scope_files()
    if since is None and state_path().exists():
        old = json.loads(state_path().read_text())["hashes"]
        new = content_hashes(files)
        changed = {p for p, h in new.items() if old.get(p) != h}
        deleted = set(old) - set(new)
        return changed, deleted, "since the last passing gate run"
    ref = since or "HEAD"
    names = git("diff", "--name-only", "--no-renames", ref, "--", "robot", "CAD", SELF).splitlines()
    names += git("ls-files", "-o", "--exclude-standard", "--", "robot", "CAD", SELF).splitlines()
    existing = set(files)
    return ({p for p in names if p in existing}, {p for p in names if p not in existing},
            f"relative to {ref}")


# ---------------------------------------------------------------------------- dependency graph

def module_names(path: str) -> list[str]:
    """Import names under which ``path`` can be imported."""
    p = Path(path)
    if p.suffix != ".py":
        return []
    parts = p.with_suffix("").parts
    names = [p.stem]                                    # bare (scripts/tests on sys.path)
    for root in (("robot", "src"), ("robot", "lerobot_plugins", "lerobot_robot_inchworm"),
                 ("robot", "lerobot_env")):
        if parts[:len(root)] == root:
            dotted = list(parts[len(root):])
            if dotted and dotted[-1] == "__init__":
                dotted = dotted[:-1]
            if dotted:
                names.append(".".join(dotted))
    return names


def package_of(path: str) -> str | None:
    for name in module_names(path):
        if "." in name or Path(path).name == "__init__.py":
            return name if Path(path).name == "__init__.py" else name.rsplit(".", 1)[0]
    return None


def py_refs(path: str, source: str) -> tuple[set[str], set[str], list[re.Pattern]]:
    """(imported module names, string constants, f-string file patterns) of one Python file.

    Docstrings are skipped: a module that mentions ``calibrate_scanner.py`` in prose does
    not depend on it.
    """
    try:
        tree = ast.parse(source)
    except SyntaxError:
        return set(), set(), []
    mods: set[str] = set()
    strings: set[str] = set()
    patterns: list[re.Pattern] = []
    docstrings: set[int] = set()
    for node in ast.walk(tree):
        if isinstance(node, (ast.Module, ast.ClassDef, ast.FunctionDef, ast.AsyncFunctionDef)):
            body = getattr(node, "body", [])
            if body and isinstance(body[0], ast.Expr) and isinstance(body[0].value, ast.Constant):
                docstrings.add(id(body[0].value))
        if isinstance(node, ast.JoinedStr):                 # f"leader_map_{arm}.json"
            parts = [v.value if isinstance(v, ast.Constant) else None for v in node.values]
            tail = "".join(re.escape(x) if x is not None else "\x00" for x in parts).split("/")[-1]
            if re.search(r"\\\.(?:json|yaml|yml|gcode|npz|csv)$", tail) and len(tail.replace("\x00", "")) >= 8:
                patterns.append(re.compile("^" + tail.replace("\x00", ".*") + "$"))
            for v in node.values:
                if isinstance(v, ast.Constant):
                    docstrings.add(id(v))
    pkg = package_of(path)
    for node in ast.walk(tree):
        if isinstance(node, ast.Import):
            for a in node.names:
                mods.add(a.name)
        elif isinstance(node, ast.ImportFrom):
            base = node.module or ""
            if node.level and pkg:
                up = pkg.split(".")
                up = up[:len(up) - (node.level - 1)] if node.level > 1 else up
                base = ".".join(up + ([base] if base else []))
            mods.add(base)
            for a in node.names:
                mods.add(f"{base}.{a.name}" if base else a.name)
        elif isinstance(node, ast.Constant) and isinstance(node.value, str) \
                and id(node) not in docstrings:
            strings.add(node.value)
    return mods, strings, patterns


@dataclass
class Graph:
    deps: dict[str, set[str]] = field(default_factory=lambda: defaultdict(set))

    def add(self, src: str, dst: str) -> None:
        if src != dst:
            self.deps[src].add(dst)

    def reverse(self) -> dict[str, set[str]]:
        rev: dict[str, set[str]] = defaultdict(set)
        for src, dsts in self.deps.items():
            for d in dsts:
                rev[d].add(src)
        return rev


def build_graph(files: list[str], extra_known: set[str]) -> Graph:
    known = sorted(set(files) | extra_known)
    by_module: dict[str, set[str]] = defaultdict(set)
    by_basename: dict[str, set[str]] = defaultdict(set)
    stems: dict[str, set[str]] = defaultdict(set)       # runnable scripts, by stem
    for p in known:
        for m in module_names(p):
            by_module[m].add(p)
        by_basename[Path(p).name].add(p)
        if Path(p).suffix in CODE_SUFFIXES and p.startswith(("robot/scripts/", "robot/lerobot_env/")):
            stems[Path(p).stem].add(p)

    g = Graph()

    def refer(src: str, text: str) -> None:
        for name in FILENAME.findall(text):
            for dst in by_basename.get(name, ()):
                # Package code naming a script (help text, error messages) does not run it,
                # and data files (yaml comments, URDF) never run code.
                if Path(dst).suffix in CODE_SUFFIXES and (
                        src.startswith("robot/src/") or Path(src).suffix not in CODE_SUFFIXES):
                    continue
                g.add(src, dst)

    for p in files:
        if p == SELF:
            continue                                    # its strings are config, not references
        suffix = Path(p).suffix
        if suffix == ".py":
            source = (REPO / p).read_text(encoding="utf-8", errors="replace")
            mods, strings, patterns = py_refs(p, source)
            if p in NO_STRING_REFS:
                g.add(p, SELF)
                patterns = []
            for pat in patterns:
                for d in known:
                    if pat.match(Path(d).name) and Path(d).suffix not in CODE_SUFFIXES:
                        g.add(p, d)
            for m in mods:
                for dst in by_module.get(m, ()):
                    g.add(p, dst)
            for s in () if p in NO_STRING_REFS else strings:
                refer(p, s)
                for dst in by_module.get(s, ()) if "." in s else ():
                    g.add(p, dst)                       # __import__("inchworm.torque") etc.
                if not p.startswith("robot/src/"):
                    for dst in stems.get(s, ()):
                        g.add(p, dst)                   # _load("calibrate_scanner")
        elif suffix in TEXT_SCANNED:
            refer(p, (REPO / p).read_text(encoding="utf-8", errors="replace"))
        for test, dirs in DIR_SCANS.items():
            if p == test:
                for d in known:
                    if d.startswith(dirs):
                        g.add(p, d)
    return g


# ---------------------------------------------------------------------------- selection

def safety_tests() -> list[str]:
    text = (REPO / "tools" / "update-site-stats.py").read_text()
    m = re.search(r'"safety":\s*\("\w+",\s*((?:"[^"]*"\s*)+)\)', text)
    if not m:
        raise SystemExit("cannot find TEST_GROUPS['safety'] in tools/update-site-stats.py")
    names = " ".join(re.findall(r'"([^"]*)"', m.group(1))).split()
    return [f"robot/tests/test_{n}.py" for n in names]


@dataclass
class Selection:
    tests: dict[str, dict[str, str]]     # project -> {test file: reason}
    full: dict[str, str]                 # project -> reason for the full suite
    uncovered: list[str]                 # changed code files no test reaches


def is_test(project: Project, path: str) -> bool:
    return path.startswith(project.tests + "/") and Path(path).name.startswith("test_") \
        and path.endswith(".py")


def select(changed: set[str], deleted: set[str]) -> Selection:
    files = scope_files()
    graph = build_graph(files, deleted)
    rev = graph.reverse()
    relevant = {p for p in changed | deleted if not IGNORED.search(p)}
    sel = Selection({p.name: {} for p in PROJECTS}, {}, [])

    for proj in PROJECTS:
        for trig in proj.full_triggers:
            if trig in relevant:
                sel.full.setdefault(proj.name, f"{trig} changed")
    for p in sorted(relevant):
        if p in deleted and p.startswith("robot/src/") and p.endswith(".py"):
            for proj in PROJECTS:
                sel.full.setdefault(proj.name, f"{p} was deleted")

    for p in sorted(relevant):
        seen, todo = {p}, [p]
        while todo:
            for q in rev.get(todo.pop(), ()):
                if q not in seen:
                    seen.add(q)
                    todo.append(q)
        hits = False
        for proj in PROJECTS:
            for t in sorted(seen):
                if is_test(proj, t):
                    hits = True
                    sel.tests[proj.name].setdefault(t, f"reaches {p}")
        if not hits and p not in deleted and p != SELF:
            if Path(p).suffix in CODE_SUFFIXES or p.startswith(tuple(pr.tests for pr in PROJECTS)):
                sel.uncovered.append(p)
            elif p.startswith(RECORD_DIRS):
                continue
            elif not any(p in pr.full_triggers for pr in PROJECTS):
                for proj in PROJECTS:
                    sel.full.setdefault(proj.name, f"{p} is not referenced by any code")

    for t in safety_tests():
        if (REPO / t).exists():
            sel.tests["robot"].setdefault(t, "safety rule (always run)")
    return sel


def run(sel: Selection, list_only: bool) -> int:
    rc = 0
    for proj in PROJECTS:
        tests = sel.tests[proj.name]
        if proj.name in sel.full:
            print(f"[{proj.name}] FULL suite: {sel.full[proj.name]}")
            args: list[str] = []
        elif tests:
            print(f"[{proj.name}] {len(tests)} test file(s):")
            for t, why in tests.items():
                print(f"    {Path(t).name:42s} {why}")
            args = [str(Path(t).relative_to(proj.cwd)) for t in tests]
        else:
            print(f"[{proj.name}] nothing affected, skipped")
            continue
        if list_only:
            continue
        cmd = ["uv", "run", "pytest", *(args or (["tests/"] if proj.name == "lerobot" else []))]
        print(f"[{proj.name}] $ cd {proj.cwd} && {' '.join(cmd)}", flush=True)
        r = subprocess.run(cmd, cwd=REPO / proj.cwd)
        if r.returncode not in (0, 5):                  # 5 = nothing collected
            rc = r.returncode or 1
    for p in sel.uncovered:
        print(f"note: no test covers {p}")
    return rc


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("--list", action="store_true", help="show the selection; run nothing")
    ap.add_argument("--all", action="store_true", help="run the full suites (owner request)")
    ap.add_argument("--since", metavar="REF", help="changes relative to this git ref")
    a = ap.parse_args(argv)

    changed, deleted, how = changed_files(a.since)
    print(f"{len(changed) + len(deleted)} changed file(s) in robot/ and CAD/ {how}")
    for p in sorted(changed | deleted):
        print(f"    {p}{' (deleted)' if p in deleted else ''}")
    sel = select(changed, deleted)
    if a.all:
        sel.full = {p.name: "--all requested" for p in PROJECTS}
    rc = run(sel, a.list)
    if rc == 0 and not a.list:
        files = scope_files()
        state_path().write_text(json.dumps({"head": git("rev-parse", "HEAD").strip(),
                                            "hashes": content_hashes(files)}))
        print("gate passed; state saved")
    return rc


if __name__ == "__main__":
    sys.exit(main())
