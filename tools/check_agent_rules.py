#!/usr/bin/env python3
"""Fail on breaks of the mechanical rules that AGENTS.md used to state as prose.

usage: tools/check_agent_rules.py [--root DIR] [--self-test]

Each check is textual and runs in well under a second, so an agent runs it
with the rest of bin/lint instead of rereading the rules before every commit.

  usd-free-include   a `pxr/` include in a library that links no OpenUSD
  kernel-include     a `rigExecGraph/` include in a rigExecMath `*Kernel.h`,
                     which the USD-free runtime also compiles
  evalcore-source    a new .cpp/.c under libs/rigExecEvalCore, which would
                     change the installed source manifests
  scope-name         a string literal naming an authoring scope (`"Movers"`,
                     `"Solvers"`, ...) in an engine library: discovery goes
                     through schemas and wiring, never a scope name
  tracked-artifact   a tracked build tree, generated site, assistant state or
                     docs/sizzle file
  local-path         a tracked text file that spells a home directory

Indirect includes are not followed: bin/check_runtime_usd_free.sh compiles the
runtime with no `pxr` include path for that. The scan is the rule; it carries
no allowlist, so a deliberate exception is a change to this file.
"""
import argparse
import pathlib
import re
import subprocess
import sys
import tempfile

# Libraries that link no OpenUSD library (AGENTS.md, code map).
USD_FREE_DIRS = (
    "libs/rigExecBinary",
    "libs/rigExecBuiltins",
    "libs/rigExecEvalCore",
    "libs/rigExecGpuDevice",
    "libs/rigExecGraph",
    "libs/rigExecMath",
    "libs/rigExecOps",
    "libs/rigExecRigTypes",
    "libs/rigExecRuntime",
    "libs/rigExecStdTypes",
)
EVALCORE_DIR = "libs/rigExecEvalCore"
EVALCORE_SOURCES = {"kinds.cpp"}
# Authoring code may create the conventional layout; nothing else may key on it.
SCOPE_NAME_EXEMPT = ("libs/rigExecAuthoring/",)
SOURCE_SUFFIXES = {".h", ".hpp", ".cpp", ".cc", ".c", ".inl"}
TEXT_SUFFIXES = SOURCE_SUFFIXES | {
    ".py", ".md", ".txt", ".cmake", ".json", ".usda", ".sh", ".bat", ".yml",
    ".yaml", ".toml", ".in", ".glsl", ".comp"}

_PXR_INCLUDE = re.compile(r'^\s*#\s*include\s*[<"]pxr/')
_GRAPH_INCLUDE = re.compile(r'^\s*#\s*include\s*[<"]rigExecGraph/')
_SCOPE_LITERAL = re.compile(r'"(Movers|Solvers|Controls|Joints|Weights)"')
_LOCAL_PATH = re.compile(
    r"(?<![\w.])(?:/home/[a-z][\w-]*/|/Users/[A-Za-z][\w-]*/|"
    r"[A-Za-z]:[\\/]+Users[\\/]+[A-Za-z][\w-]*)")
_ARTIFACT = re.compile(
    r"^(?:build[^/]*/|site/|docs/site/|docs/sizzle/|\.cache/|\.ccache/)|"
    r"(?:^|/)(?:CLAUDE\.local\.md|settings\.local\.json|\.DS_Store)$|"
    r"(?:^|/)\.(?:aider[^/]*|cursor)(?:/|$)|"
    r"^docs/.*\.html$")
_PLACEHOLDER_USERS = {"user", "username", "runner", "me", "you", "name"}


def _tracked(root):
    try:
        out = subprocess.run(["git", "-C", str(root), "ls-files", "-z"],
                             check=True, capture_output=True).stdout
        return [p for p in out.decode("utf-8").split("\0") if p]
    except (OSError, subprocess.CalledProcessError):
        return sorted(p.relative_to(root).as_posix()
                      for p in root.rglob("*") if p.is_file()
                      and ".git" not in p.relative_to(root).parts)


def _code_lines(text):
    """Yield (number, code) with comments removed; string contents are kept."""
    in_block = False
    for number, line in enumerate(text.splitlines(), 1):
        stripped = line.strip()
        if in_block:
            if "*/" in stripped:
                in_block = False
            continue
        if stripped.startswith("/*") and "*/" not in stripped:
            in_block = True
            continue
        if stripped.startswith(("//", "*")):
            continue
        yield number, line.split("//", 1)[0] if '"' not in line else line


def scan(root):
    root = pathlib.Path(root)
    hits = []
    files = _tracked(root)
    for rel in files:
        path = root / rel
        suffix = path.suffix
        if _ARTIFACT.search(rel):
            hits.append((rel, 0, "tracked-artifact", "remove from the index"))
            continue
        if suffix not in TEXT_SUFFIXES or not path.is_file():
            continue
        if rel.startswith(("thirdparty/", "third_party/",
                           "ovrig/libs/ovrigGraph/thirdparty/noodles/")):
            continue
        text = path.read_text(encoding="utf-8", errors="replace")
        local = ("/home/" in text or "/Users/" in text or "Users\\" in text)
        for number, line in enumerate(text.splitlines() if local else (), 1):
            match = _LOCAL_PATH.search(line)
            if match and not any(f"/{u}/" in match.group(0).lower()
                                 or match.group(0).lower().endswith(u)
                                 for u in _PLACEHOLDER_USERS):
                hits.append((rel, number, "local-path", match.group(0)))
        if suffix not in SOURCE_SUFFIXES:
            continue
        usd_free = rel.startswith(tuple(d + "/" for d in USD_FREE_DIRS))
        kernel = (rel.startswith("libs/rigExecMath/")
                  and rel.endswith("Kernel.h"))
        scope = rel.startswith("libs/") and not rel.startswith(SCOPE_NAME_EXEMPT)
        if rel.startswith(EVALCORE_DIR + "/") and suffix in {".cpp", ".cc", ".c"} \
                and path.name not in EVALCORE_SOURCES:
            hits.append((rel, 0, "evalcore-source",
                         "rigExecEvalCore stays header-only apart from "
                         + ", ".join(sorted(EVALCORE_SOURCES))))
        for number, code in _code_lines(text):
            if usd_free and _PXR_INCLUDE.search(code):
                hits.append((rel, number, "usd-free-include", code.strip()))
            if kernel and _GRAPH_INCLUDE.search(code):
                hits.append((rel, number, "kernel-include", code.strip()))
            if scope:
                match = _SCOPE_LITERAL.search(code)
                if match:
                    hits.append((rel, number, "scope-name", match.group(0)))
    return hits


def _self_test():
    cases = {
        "libs/rigExecGraph/bad.h": ('#include "pxr/base/gf/vec3f.h"\n',
                                    "usd-free-include"),
        "libs/rigExecGraph/ok.h": ('// #include "pxr/base/gf/vec3f.h"\n', None),
        "libs/rigExecScene/ok.h": ('#include "pxr/usd/usd/stage.h"\n', None),
        "libs/rigExecMath/poseKernel.h": ('#include "rigExecGraph/opGraph.h"\n',
                                          "kernel-include"),
        "libs/rigExecEvalCore/kinds.cpp": ("int x;\n", None),
        "libs/rigExecEvalCore/extra.cpp": ("int y;\n", "evalcore-source"),
        "libs/rigExec/scan.cpp": ('auto s = Child("Solvers");\n', "scope-name"),
        "libs/rigExec/comment.cpp": ('// "Solvers" is a convention\n', None),
        "libs/rigExecAuthoring/make.cpp": ('Define("Movers");\n', None),
        # Spelled in pieces so this file does not trip its own scan.
        "tools/leak.py": ('ROOT = "/ho' 'me/alice/usd-install"\n', "local-path"),
        "bin/win.bat": ("set USD=C:\\" "Users\\alice\\usd\n", "local-path"),
        "README.md": ("See `/home/user/usdRig` for an example.\n", None),
        "build/CMakeCache.txt": ("x\n", "tracked-artifact"),
        "docs/site/index.html": ("x\n", "tracked-artifact"),
        "docs/images/site/hero.png": ("x\n", None),
    }
    with tempfile.TemporaryDirectory() as tmp:
        root = pathlib.Path(tmp)
        for rel, (body, _) in cases.items():
            (root / rel).parent.mkdir(parents=True, exist_ok=True)
            (root / rel).write_text(body, encoding="utf-8")
        found = {}
        for rel, _number, kind, _text in scan(root):
            found.setdefault(rel, set()).add(kind)
    failures = []
    for rel, (_, expected) in cases.items():
        got = found.get(rel, set())
        if expected is None and got:
            failures.append(f"{rel}: expected no hit, got {sorted(got)}")
        elif expected is not None and expected not in got:
            failures.append(f"{rel}: expected {expected}, got {sorted(got)}")
    for failure in failures:
        print(failure)
    print("self-test " + ("failed" if failures else f"ok: {len(cases)} cases"))
    return 1 if failures else 0


def main():
    parser = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    parser.add_argument("--root", type=pathlib.Path,
                        default=pathlib.Path(__file__).resolve().parents[1])
    parser.add_argument("--self-test", action="store_true",
                        help="check the rules against synthetic sources")
    args = parser.parse_args()
    if args.self_test:
        return _self_test()
    hits = scan(args.root.resolve())
    for rel, number, kind, text in hits:
        print(f"{rel}:{number}: {kind}: {text}")
    if hits:
        print(f"\n{len(hits)} rule break(s); see the check list in "
              "tools/check_agent_rules.py and AGENTS.md")
        return 1
    print("ok: agent rules hold")
    return 0


if __name__ == "__main__":
    sys.exit(main())
