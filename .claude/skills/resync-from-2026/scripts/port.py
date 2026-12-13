#!/usr/bin/env python3
"""Port source changes from FRC8592/2026-Rebuilt into this 2027 port.

This repo is a copy of 2026-Rebuilt's `robot-production/` made by the WPILib
"import 2025 project" flow, which rewrites `edu.wpi.first.*` -> `org.wpilib.*`
using the rename table that ships in the vscode-wpilib 2027 alpha .vsix. That
table is vendored next to this script as `java_replacements.json`, so applying
the same transform to newer upstream files reproduces exactly what a fresh
import would have produced.

Subcommands
-----------
  baseline            find the newest upstream commit whose normalized
                      robot-production/src tree equals this repo's src
  steps BASELINE      list the first-parent steps BASELINE..main, with the
                      files each one touches under robot-production/src
  diff COMMIT [FILE]  show what porting COMMIT would change here (no writes)
  apply COMMIT [FILE] write normalized upstream content over local files
  verify COMMIT       tree-compare this repo's src against normalized upstream

With no FILE arguments, `diff`/`apply` operate on every file that differs
between the local tree and normalized upstream at COMMIT. FILE paths are
repo-relative, e.g. src/main/java/frc/robot/subsystems/Turret.java
"""

import argparse
import difflib
import json
import os
import pathlib
import re
import subprocess
import sys

HERE = pathlib.Path(__file__).resolve().parent
LOCAL = pathlib.Path(os.environ.get("LOCAL_REPO", HERE.parents[3])).resolve()
UPSTREAM = pathlib.Path(os.environ.get("UPSTREAM_REPO", LOCAL.parent / "2026-Rebuilt")).resolve()
SUBDIR = os.environ.get("UPSTREAM_SUBDIR", "robot-production")
RULES = HERE / "java_replacements.json"

# Generated at build time upstream (gversion plugin) and gitignored there; it
# only exists here because the importer copied an untracked leftover.
# Constants.java has been generated from src/main/deploy/*.conf since upstream #265, gitignored the same way.
IGNORE = {
    "src/main/java/frc/robot/BuildConstants.java",
    "src/main/java/frc/robot/Constants.java",
}

_rules = None


def normalize(text: str) -> str:
    """Apply the importer's edu.wpi.first -> org.wpilib rename rules."""
    global _rules
    if _rules is None:
        _rules = []
        for entry in json.loads(RULES.read_text()):
            flags = re.MULTILINE if "m" in entry["flags"] else 0
            _rules.append([
                (re.compile(r["from"], flags), r["to"]) for r in entry["replacements"]
            ])
    for group in _rules:
        for pattern, to in group:
            text = pattern.sub(to, text)
    return text


def git(repo: pathlib.Path, *args: str, binary: bool = False):
    out = subprocess.run(
        ["git", "-C", str(repo), *args], capture_output=True, check=True
    ).stdout
    return out if binary else out.decode("utf-8", "replace")


def upstream_files(commit: str):
    """Repo-relative paths under src/ present upstream at COMMIT."""
    raw = git(UPSTREAM, "ls-tree", "-r", "-z", "--name-only", commit, f"{SUBDIR}/src")
    return {p[len(SUBDIR) + 1:] for p in raw.split("\0") if p}


def upstream_content(commit: str, rel: str) -> bytes:
    """Upstream content at COMMIT, renamed for 2027 if it is Java source."""
    raw = git(UPSTREAM, "show", f"{commit}:{SUBDIR}/{rel}", binary=True)
    if rel.endswith(".java"):
        return normalize(raw.decode("utf-8", "replace")).encode()
    return raw


def local_files():
    return {
        str(p.relative_to(LOCAL))
        for p in (LOCAL / "src").rglob("*")
        if p.is_file()
    } - IGNORE


def compare(commit: str):
    """Return (differing, only_local, only_upstream) for src/ at COMMIT."""
    up, loc = upstream_files(commit), local_files()
    differing = sorted(
        rel for rel in up & loc
        if (LOCAL / rel).read_bytes() != upstream_content(commit, rel)
    )
    return differing, sorted(loc - up), sorted(up - loc)


def resolve(commit: str, names):
    if names:
        return list(names)
    differing, _, only_upstream = compare(commit)
    return differing + only_upstream


def cmd_baseline(_args):
    local = {rel: (LOCAL / rel).read_bytes() for rel in local_files()}
    log = git(
        UPSTREAM, "log", "--all", "--format=%H|%h|%ad|%s", "--date=short",
        "--", f"{SUBDIR}/src",
    ).strip().splitlines()
    for line in log:
        full, short, date, subject = line.split("|", 3)
        up = upstream_files(full)
        if set(up) != set(local):
            continue
        if all(upstream_content(full, rel) == body for rel, body in local.items()):
            print(f"{short} {date} {subject}")
            return 0
    print("no exact match found; the local tree has diverged from upstream", file=sys.stderr)
    return 1


def cmd_steps(args):
    log = git(
        UPSTREAM, "log", "--first-parent", "--reverse", "--format=%h|%s",
        f"{args.baseline}..{args.target}",
    ).strip().splitlines()
    prev = args.baseline
    for line in log:
        short, subject = line.split("|", 1)
        touched = git(
            UPSTREAM, "diff", "--name-only", f"{prev}..{short}", "--", SUBDIR
        ).split()
        print(f"{short}  {subject}")
        for path in touched:
            print(f"      {path[len(SUBDIR) + 1:]}")
        if not touched:
            print("      (nothing under {}/ -- no-op here)".format(SUBDIR))
        prev = short
    return 0


def cmd_diff(args):
    for rel in resolve(args.commit, args.files):
        new = upstream_content(args.commit, rel).decode("utf-8", "replace")
        path = LOCAL / rel
        old = path.read_text() if path.exists() else ""
        lines = list(difflib.unified_diff(
            old.splitlines(), new.splitlines(),
            fromfile=f"a/{rel}", tofile=f"b/{rel}", lineterm="",
        ))
        print("\n".join(lines) if lines else f"# {rel}: no change")
    return 0


def cmd_apply(args):
    for rel in resolve(args.commit, args.files):
        path = LOCAL / rel
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_bytes(upstream_content(args.commit, rel))
        print(f"ported {rel}")
    return 0


def cmd_verify(args):
    differing, only_local, only_upstream = compare(args.commit)
    for rel in differing:
        print(f"differs:       {rel}")
    for rel in only_local:
        print(f"only local:    {rel}")
    for rel in only_upstream:
        print(f"only upstream: {rel}")
    if differing or only_local or only_upstream:
        return 1
    print(f"src/ matches normalized upstream at {args.commit}")
    return 0


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = parser.add_subparsers(dest="cmd", required=True)

    sub.add_parser("baseline").set_defaults(func=cmd_baseline)

    steps = sub.add_parser("steps")
    steps.add_argument("baseline")
    steps.add_argument("target", nargs="?", default="main")
    steps.set_defaults(func=cmd_steps)

    for name, func in (("diff", cmd_diff), ("apply", cmd_apply)):
        p = sub.add_parser(name)
        p.add_argument("commit")
        p.add_argument("files", nargs="*")
        p.set_defaults(func=func)

    verify = sub.add_parser("verify")
    verify.add_argument("commit")
    verify.set_defaults(func=cmd_verify)

    args = parser.parse_args()
    if not (UPSTREAM / ".git").exists():
        print(f"error: upstream repo not found at {UPSTREAM}", file=sys.stderr)
        print("       clone FRC8592/2026-Rebuilt beside this repo, or set UPSTREAM_REPO", file=sys.stderr)
        return 2
    return args.func(args)


if __name__ == "__main__":
    sys.exit(main())
