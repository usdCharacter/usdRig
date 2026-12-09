#!/usr/bin/env python3
"""Hold ovRig's library boundaries to ovrig/layers.json.

Four rules, each stated in ovrig/docs/architecture.md:

* A Rust crate depends only on the crates layers.json lists for it, and every
  crate under ovrig/crates/ is listed (normal, dev and build dependencies all
  count).
* Only ovrig-sys and each crate's native.rs may say `unsafe`.
* A public C header under ovrig/libs/*/include/ includes only ovrig/abi.h and
  the C standard headers layers.json names, so no OpenUSD, RigExec, ovrtx,
  CUDA or Metal type leaks across the ABI.
* An ovRig C++ library links only the ovRig and RigExec targets layers.json
  lists for it. Backend SDKs are private details and are not checked here.

Stdlib only (Python 3.11 for tomllib), no build tree needed.

Usage:
  check_layers.py              audit the checkout
  check_layers.py --self-test  run synthetic fixtures
"""
from __future__ import annotations

import argparse
import fnmatch
import json
import re
import sys
import tempfile
import tomllib
from pathlib import Path

OVRIG = Path(__file__).resolve().parents[1]

INCLUDE_RE = re.compile(r'^\s*#\s*include\s*[<"]([^>"]+)[>"]', re.M)
UNSAFE_RE = re.compile(r"\bunsafe\b")
LINK_RE = re.compile(r"target_link_libraries\(\s*(\w+)([^)]*)\)", re.S)
COMMENT_RE = re.compile(r"//[^\n]*")


def check_crates(root: Path, layers: dict) -> list[str]:
    errors = []
    allowed = layers["crates"]
    found = set()
    for manifest in sorted((root / "crates").glob("*/Cargo.toml")):
        data = tomllib.loads(manifest.read_text())
        name = data["package"]["name"]
        found.add(name)
        if name not in allowed:
            errors.append(f"{manifest.relative_to(root)}: crate {name} is not in layers.json")
            continue
        for table in ("dependencies", "dev-dependencies", "build-dependencies"):
            for dep in data.get(table, {}):
                if dep.startswith("ovrig") and dep not in allowed[name]:
                    errors.append(f"{name} depends on {dep} ({table}), which layers.json does not allow")
    for name in sorted(set(allowed) - found):
        errors.append(f"layers.json lists {name}, which has no crate")
    return errors


def check_unsafe(root: Path, layers: dict) -> list[str]:
    errors = []
    for source in sorted((root / "crates").rglob("*.rs")):
        rel = source.relative_to(root).as_posix()
        if any(fnmatch.fnmatch(rel, pattern) for pattern in layers["unsafe_allowed"]):
            continue
        text = COMMENT_RE.sub("", source.read_text())
        if UNSAFE_RE.search(text):
            errors.append(f"{rel}: `unsafe` outside ovrig-sys and native.rs")
    return errors


def check_headers(root: Path, layers: dict) -> list[str]:
    errors = []
    for header in sorted(root.glob("libs/*/include/**/*.h")):
        for include in INCLUDE_RE.findall(header.read_text()):
            if include not in layers["public_header_includes"]:
                errors.append(f"{header.relative_to(root)}: public header includes {include}")
    return errors


def check_links(root: Path, layers: dict) -> list[str]:
    errors = []
    libraries = layers["libraries"]
    text = (root / "CMakeLists.txt").read_text()
    for target, args in LINK_RE.findall(text):
        if target not in libraries:
            continue
        for token in args.split():
            if token in ("PUBLIC", "PRIVATE", "INTERFACE"):
                continue
            if (token.startswith("ovrig") or token.startswith("rigExec")) and token not in libraries[target]:
                errors.append(f"{target} links {token}, which layers.json does not allow")
    return errors


def audit(root: Path) -> list[str]:
    layers = json.loads((root / "layers.json").read_text())
    return (check_crates(root, layers) + check_unsafe(root, layers)
            + check_headers(root, layers) + check_links(root, layers))


def self_test() -> int:
    layers = {
        "crates": {"ovrig-a": [], "ovrig-b": ["ovrig-a"]},
        "unsafe_allowed": ["crates/*/src/native.rs"],
        "libraries": {"libA": ["ovrigAbi"]},
        "public_header_includes": ["ovrig/abi.h", "stdint.h"],
    }
    cases = {
        "clean": ({}, 0),
        "bad dep": ({"crates/a/Cargo.toml": '[package]\nname = "ovrig-a"\n[dependencies]\novrig-b = {path="../b"}\n'}, 1),
        "unlisted crate": ({"crates/c/Cargo.toml": '[package]\nname = "ovrig-c"\n'}, 1),
        "unsafe": ({"crates/b/src/lib.rs": "fn f() { unsafe {} }\n"}, 1),
        "unsafe in comment": ({"crates/b/src/lib.rs": "// no unsafe here\n"}, 0),
        "header": ({"libs/x/include/ovrig/x.h": "#include <pxr/usd/stage.h>\n"}, 1),
        "link": ({"CMakeLists.txt": "target_link_libraries(libA PRIVATE ovrigRender)\n"}, 1),
    }
    base = {
        "crates/a/Cargo.toml": '[package]\nname = "ovrig-a"\n',
        "crates/b/Cargo.toml": '[package]\nname = "ovrig-b"\n[dependencies]\novrig-a = {path="../a"}\n',
        "crates/b/src/native.rs": "unsafe fn ok() {}\n",
        "libs/x/include/ovrig/x.h": "#include \"ovrig/abi.h\"\n#include <stdint.h>\n",
        "CMakeLists.txt": "target_link_libraries(libA PUBLIC ovrigAbi \"${SDK}\" CUDA::cuda_driver)\n",
    }
    failures = 0
    for name, (overrides, expected) in cases.items():
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            (root / "layers.json").write_text(json.dumps(layers))
            for rel, text in {**base, **overrides}.items():
                (root / rel).parent.mkdir(parents=True, exist_ok=True)
                (root / rel).write_text(text)
            got = len(audit(root))
            if got != expected:
                failures += 1
                print(f"self-test {name}: expected {expected} error(s), got {got}: {audit(root)}")
    print("check_layers self-test", "failed" if failures else "passed")
    return 1 if failures else 0


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--self-test", action="store_true")
    args = parser.parse_args()
    if args.self_test:
        return self_test()
    errors = audit(OVRIG)
    for error in errors:
        print(error)
    if errors:
        return 1
    print("ovRig layers hold")
    return 0


if __name__ == "__main__":
    sys.exit(main())
