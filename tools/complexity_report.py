#!/usr/bin/env python3
"""Code complexity of dLidar's own code, measured with lizard (for the structure-reviewer agent).

  complexity_report.py [REV]   what commit REV (default HEAD) changed: each touched function
                               that is over a limit or got more complex, before -> after
  complexity_report.py --all   the working tree: every function over a limit, and the largest files

Limits: CCN > 15, NLOC > 80, parameters > 7. They mark code to read, not violations; the exit
code is 0 whatever is found. Needs lizard: python3 -m venv ~/venv-lizard &&
~/venv-lizard/bin/pip install lizard (or set LIZARD to the executable).
"""
import csv
import io
import os
import shutil
import subprocess
import sys
import tempfile
from pathlib import Path

LIMITS = {"ccn": 15, "nloc": 80, "params": 7}
ROOTS = ("src/", "tests/", "tools/")
SUFFIXES = (".cpp", ".h", ".py")
# Third-party headers, and a tool frozen on purpose.
EXCLUDED = ("src/adapters/unitree_l2/vendor/", "tools/replay_capture_format1.cpp")


def git(*args):
    return subprocess.run(["git", *args], check=True, capture_output=True).stdout


def own_code(path):
    return path.startswith(ROOTS) and path.endswith(SUFFIXES) and not path.startswith(EXCLUDED)


def find_lizard():
    venv = Path.home() / "venv-lizard/bin/lizard"
    found = os.environ.get("LIZARD") or (str(venv) if venv.exists() else shutil.which("lizard"))
    if not found:
        sys.exit("lizard not found: python3 -m venv ~/venv-lizard && ~/venv-lizard/bin/pip install lizard")
    return found


def measure(lizard, base, paths):
    """{(path, function name, nth of that name): metrics} for the files under base."""
    if not paths:
        return {}
    run = subprocess.run([lizard, "--csv", *paths], cwd=base, capture_output=True, text=True)
    if run.returncode not in (0, 1):  # 1: lizard's own warnings
        sys.exit(f"lizard failed: {run.stderr}")
    functions, seen = {}, {}
    for row in csv.reader(io.StringIO(run.stdout)):
        nloc, ccn, _tokens, params, _length, _location, path, name, _long, start, _end = row
        nth = seen[path, name] = seen.get((path, name), 0) + 1
        functions[path, name, nth] = {
            "ccn": int(ccn), "nloc": int(nloc), "params": int(params), "line": int(start)}
    return functions


def over(m):
    return [k for k, limit in LIMITS.items() if m[k] > limit]


def report_all(lizard):
    paths = [p for p in git("ls-files", "-z").decode().split("\0") if own_code(p) and Path(p).exists()]
    functions = measure(lizard, ".", paths)
    flagged = [(k, m) for k, m in functions.items() if over(m)]
    flagged.sort(key=lambda km: -km[1]["ccn"])
    print(f"{len(paths)} files, {len(functions)} functions, {len(flagged)} over a limit {LIMITS}\n")
    print("  CCN NLOC PAR  function")
    for (path, name, _), m in flagged:
        print(f"{m['ccn']:5}{m['nloc']:5}{m['params']:4}  {path}:{m['line']} {name}  [{', '.join(over(m))}]")
    print("\nLargest files (lines, functions):")
    count = {}
    for path, _, _ in functions:
        count[path] = count.get(path, 0) + 1
    lines = {p: len(Path(p).read_bytes().splitlines()) for p in paths}
    for path in sorted(lines, key=lines.get, reverse=True)[:20]:
        print(f"{lines[path]:6}{count.get(path, 0):5}  {path}")


def export(rev, paths, base):
    for path in paths:
        target = Path(base, path)
        target.parent.mkdir(parents=True, exist_ok=True)
        target.write_bytes(git("show", f"{rev}:{path}"))


def changed_files(rev):
    """(paths before, paths after) of the own code REV changed; a root commit has no before."""
    has_parent = subprocess.run(["git", "rev-parse", "--verify", "--quiet", f"{rev}^"],
                                capture_output=True).returncode == 0
    if not has_parent:
        names = git("ls-tree", "-r", "-z", "--name-only", rev).decode().split("\0")
        return [], [p for p in names if own_code(p)]
    fields = git("diff", "--name-status", "--no-renames", "-z", f"{rev}^", rev).decode().split("\0")
    before, after = [], []
    for status, path in zip(fields[::2], fields[1::2]):
        if own_code(path):
            if status != "A":
                before.append(path)
            if status != "D":
                after.append(path)
    return before, after


def report_commit(lizard, rev):
    print(git("log", "-1", "--format=%h %s", rev).decode().strip())
    before_paths, after_paths = changed_files(rev)
    with tempfile.TemporaryDirectory() as old, tempfile.TemporaryDirectory() as new:
        export(f"{rev}^", before_paths, old)
        export(rev, after_paths, new)
        before, after = measure(lizard, old, before_paths), measure(lizard, new, after_paths)
    print(f"{len(after_paths)} code files changed, limits {LIMITS}\n")
    shown = 0
    for key, m in sorted(after.items(), key=lambda km: -km[1]["ccn"]):
        was = before.get(key)
        same = was and all(was[k] == m[k] for k in LIMITS)
        worse = was and any(m[k] > was[k] for k in LIMITS)
        if same or not (over(m) or worse):
            continue
        change = ", ".join(f"{k} {was[k] if was else 'new'} -> {m[k]}" for k in LIMITS)
        mark = f"  OVER: {', '.join(over(m))}" if over(m) else ""
        print(f"{key[0]}:{m['line']} {key[1]}  {change}{mark}")
        shown += 1
    if not shown:
        print("No changed function is over a limit or more complex than before.")


def main():
    args = sys.argv[1:]
    if len(args) > 1 or (args and args[0].startswith("-") and args[0] != "--all"):
        sys.exit(__doc__)
    lizard = find_lizard()
    os.chdir(git("rev-parse", "--show-toplevel").decode().strip())
    if args == ["--all"]:
        report_all(lizard)
    else:
        rev = args[0] if args else "HEAD"
        report_commit(lizard, git("rev-parse", "--verify", f"{rev}^{{commit}}").decode().strip())


if __name__ == "__main__":
    main()
