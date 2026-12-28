#!/usr/bin/env python3
"""Assemble a relocatable usdRig C++ SDK archive.

Packages a ``cmake --install`` prefix into a self-contained developer
archive for one of two kinds:

- ``runtime`` (built with ``-DRIGEXEC_WITH_USD=OFF``): the USD-free runtime
  SDK (``rigExecRuntime``, ``rigExecBinary``, ``rigExecOpCore``,
  ``rigExecBuiltins``, ``rigExecEvalCore``, ``rigExecMath``,
  ``rigExecGpuDevice``, vendored FlatBuffers/LZMA, CMake package configs,
  and relocated source/include manifests for non-CMake engine hosts).
- ``sdk`` (built with ``-DRIGEXEC_WITH_USD=ON``): the full C++ developer
  SDK (headers, shared/import libraries, CMake package configs, external
  op-plugin helpers, USD schema/imaging plugin resources, Python bindings,
  and optional CLI tools).

Stdlib only. Validates all inputs before copying, scrubs build-machine
paths from ``rigExecConfig.cmake``, preserves legal texts, writes
``sdk-manifest.json`` and ``README-sdk.md``, and optionally creates a
``.zip`` or ``.tar.gz`` archive.
"""

from __future__ import annotations

import argparse
import datetime
import json
import os
import re
import shutil
import sys
import tarfile
import zipfile
from pathlib import Path

PLATFORMS = ("windows", "macos", "linux")
KINDS = ("runtime", "sdk")
TOOL_NAMES = ("rigExecPose", "rigExecBake", "rigExecReplayInputs")
LEGAL_NAMES = ("LICENSE", "NOTICE", "THIRD_PARTY_NOTICES.md")
RUNTIME_LIB_NAMES = ("rigExecRuntime.lib", "librigExecRuntime.a",
                     "librigExecRuntime.so", "librigExecRuntime.dylib")
SCENE_LIB_NAMES = ("rigExecScene.dll", "rigExecScene.lib",
                   "librigExecScene.so", "librigExecScene.dylib")
_IGNORE_PATTERNS = shutil.ignore_patterns(
    "__pycache__", "*.pyc", "*.pyo", "*.pdb")

_USD_DIR_RE = re.compile(
    r'set\(rigExec_USD_INSTALL_DIR\s+"[^"]*"(\s+CACHE\s+PATH\s+"[^"]*")\)')


def _read_u32_const(path: Path, name: str) -> int | None:
    if not path.is_file():
        return None
    text = path.read_text(encoding="utf-8", errors="replace")
    match = re.search(
        rf'^\s*inline\s+constexpr\s+uint32_t\s+{re.escape(name)}\s*=\s*(\d+)\s*;',
        text, re.MULTILINE)
    return int(match.group(1)) if match else None


def _read_contract_versions(source_root: Path) -> dict[str, int | None]:
    return {
        "rigexec_format_version": _read_u32_const(
            source_root / "libs" / "rigExecBinary" / "format.h",
            "RigExecFormatVersion"),
        "registry_abi_version": _read_u32_const(
            source_root / "libs" / "rigExec" / "api" / "registry.h",
            "kRigExecRegistryAbiVersion"),
        "binder_abi_version": _read_u32_const(
            source_root / "libs" / "rigExecScene" / "externalOps.h",
            "kRigExecExternalOpBinderAbiVersion"),
    }


def _make_executable(path: Path) -> None:
    if os.name != "nt":
        target = path.resolve() if path.is_symlink() else path
        target.chmod(target.stat().st_mode | 0o755)


def _copy_tree(src: Path, dst: Path, preserve_symlinks: bool) -> None:
    shutil.copytree(src, dst, dirs_exist_ok=True, symlinks=preserve_symlinks,
                    ignore=_IGNORE_PATTERNS)


def validate(args) -> list[str]:
    problems: list[str] = []
    install = Path(args.install_dir)
    kind = args.kind
    cmake_dir = install / "lib" / "cmake" / "rigExec"
    config_file = cmake_dir / "rigExecConfig.cmake"
    targets_file = cmake_dir / "rigExecTargets.cmake"
    if not install.is_dir():
        return [f"install prefix not found: {install}"]
    for path, label in (
        (config_file, "CMake config"),
        (targets_file, "CMake targets"),
        (install / "include" / "rigExecRuntime", "rigExecRuntime headers"),
        (install / "include" / "flatbuffers", "FlatBuffers headers"),
        (install / "share" / "rigExec" / "runtimeSources.txt",
         "runtimeSources manifest"),
        (install / "share" / "rigExec" / "exactFpFlags.txt",
         "exactFpFlags manifest"),
    ):
        if not path.exists():
            problems.append(f"install prefix is missing {label}: {path}")
    for name in LEGAL_NAMES:
        legal = install / "share" / "rigExec" / name
        if not legal.is_file():
            problems.append(f"install prefix is missing legal text: {legal}")
    if not any((install / "lib" / n).is_file() for n in RUNTIME_LIB_NAMES):
        problems.append(
            f"install prefix has no rigExecRuntime library under {install / 'lib'}")

    if config_file.is_file():
        cfg_text = config_file.read_text(encoding="utf-8", errors="replace")
        if kind == "runtime" and "set(rigExec_WITH_USD ON)" in cfg_text:
            problems.append(
                "runtime SDK requires a RIGEXEC_WITH_USD=OFF install, "
                f"but {config_file} declares rigExec_WITH_USD ON")
        if kind == "sdk" and "set(rigExec_WITH_USD OFF)" in cfg_text:
            problems.append(
                "full C++ SDK requires a RIGEXEC_WITH_USD=ON install, "
                f"but {config_file} declares rigExec_WITH_USD OFF")

    if kind == "runtime":
        if (install / "include" / "rigExecScene").exists():
            problems.append(
                "runtime SDK install unexpectedly contains USD headers "
                f"under {install / 'include' / 'rigExecScene'}")
    else:
        for path, label in (
            (cmake_dir / "rigExecOpPlugin.cmake", "op-plugin CMake helper"),
            (cmake_dir / "rigexec_flags.cmake", "exact-FP CMake helper"),
            (cmake_dir / "generateMoverSchema.py", "mover schema generator"),
            (install / "include" / "rigExecScene", "rigExecScene headers"),
            (install / "include" / "rigExecAuthoring",
             "rigExecAuthoring headers"),
            (install / "lib" / "usd" / "rigExecSchema" / "resources" /
             "plugInfo.json", "rigExecSchema plugInfo"),
            (install / "lib" / "usd" / "rigExecImaging" / "resources" /
             "plugInfo.json", "rigExecImaging plugInfo"),
        ):
            if not path.exists():
                problems.append(f"SDK install is missing {label}: {path}")
        if not any((install / "lib" / n).is_file() for n in SCENE_LIB_NAMES):
            problems.append(
                f"SDK install has no rigExecScene library under {install / 'lib'}")

    if args.rig_build_dir and not Path(args.rig_build_dir).is_dir():
        problems.append(f"rig build dir not found: {args.rig_build_dir}")
    return problems


def sanitize_cmake_config(config_path: Path) -> bool:
    """Clear any build-machine USD_INSTALL_DIR baked into rigExecConfig.cmake.

    Consumers pass their own OpenUSD prefix via CMAKE_PREFIX_PATH, pxr_DIR,
    or -DrigExec_USD_INSTALL_DIR=... rather than pointing at the CI runner's
    workspace directory.
    """
    if not config_path.is_file():
        return False
    original = config_path.read_text(encoding="utf-8")
    updated = _USD_DIR_RE.sub(r'set(rigExec_USD_INSTALL_DIR ""\1)', original)
    if updated == original:
        return False
    config_path.write_text(updated, encoding="utf-8")
    return True


def readme_text(version: str, platform: str, kind: str,
                openusd_version: str, python_version: str,
                contracts: dict[str, int | None]) -> str:
    fmt = contracts.get("rigexec_format_version")
    reg_abi = contracts.get("registry_abi_version")
    binder_abi = contracts.get("binder_abi_version")
    fmt_line = f"- `.rigexec` binary format: `{fmt}`\n" if fmt else ""
    if kind == "runtime":
        abi_line = (f"- Op registry ABI: `{reg_abi}`\n"
                    if reg_abi is not None else "")
        return f"""# usdRig Runtime SDK {version} ({platform})

USD-free C++17 runtime SDK built with `-DRIGEXEC_WITH_USD=OFF`. Requires no
OpenUSD, Python, or Qt installation — intended for game engines (Godot,
Unreal, Unity), DCC playback plugins, and embedded C++ hosts playing baked
`.rigexec` rigs.

## Compatibility

{fmt_line}{abi_line}
## Consuming with CMake

```cmake
find_package(rigExec CONFIG REQUIRED)
target_link_libraries(myRuntime PRIVATE rigExec::rigExecRuntime)
```

Configure with `-DCMAKE_PREFIX_PATH=/path/to/extracted-sdk`.

## Non-CMake hosts

`share/rigExec/` ships `exactFpFlags.txt`, `runtimeSources.txt`,
`runtimeIncludes.txt`, `evalCoreSources.txt`, `evalCoreIncludes.txt`,
`opCoreSources.txt`, and the generated runtime translation units under
`share/rigExec/runtime-generated/`.

## Legal notices

Licenses and third-party notices for usdRig, vendored FlatBuffers, and the
LZMA SDK are at the root of this archive and under `share/rigExec/`.
"""
    abi_lines = ""
    if reg_abi is not None:
        abi_lines += f"- Op registry ABI: `{reg_abi}`\n"
    if binder_abi is not None:
        abi_lines += f"- Op binder ABI: `{binder_abi}`\n"
    usd_line = (f"- Built against OpenUSD `{openusd_version}`"
                + (f" and Python `{python_version}`" if python_version else "")
                + "\n") if openusd_version else ""
    return f"""# usdRig C++ SDK {version} ({platform})

Full `RIGEXEC_WITH_USD=ON` C++ developer SDK (headers, libraries, CMake
package configs, external op-plugin helpers, USD schema/imaging plugins,
Python bindings, and CLI tools).

## Compatibility

{usd_line}{fmt_line}{abi_lines}
## Consuming with CMake

Provide a matching OpenUSD installation on `CMAKE_PREFIX_PATH` (or via
`-DrigExec_USD_INSTALL_DIR=/path/to/usd-install`):

```cmake
find_package(rigExec CONFIG REQUIRED)
target_link_libraries(myApplication PRIVATE rigExec::rigExecScene)
```

For optional CPU reference checks or golden capture, also link
`rigExec::rigExecOracle`. For external movers / op plugins, call
`rigexec_add_op_plugin(...)` from the installed `rigExecOpPlugin.cmake`.

## Legal notices

Licenses and third-party notices for usdRig and its dependencies are at the
root of this archive and under `share/rigExec/`. Verify the installed tree
with `python3 share/rigExec/tools/check_licenses.py --install .`.
"""


def assemble(args) -> Path:
    output = Path(args.output).resolve()
    if output.exists() and any(output.iterdir()) and not args.force:
        raise SystemExit(f"output is not empty (pass --force): {output}")
    version = args.version.lstrip("v")
    platform = args.platform
    kind = args.kind
    install = Path(args.install_dir)
    source = Path(args.source_root) if args.source_root else Path(".")

    output.mkdir(parents=True, exist_ok=True)
    _copy_tree(install, output, preserve_symlinks=(platform != "windows"))

    sanitize_cmake_config(
        output / "lib" / "cmake" / "rigExec" / "rigExecConfig.cmake")

    if kind == "sdk" and args.rig_build_dir:
        bin_dir = output / "bin"
        for tool in TOOL_NAMES:
            for name in (tool, tool + ".exe"):
                candidate = Path(args.rig_build_dir) / name
                if candidate.is_file():
                    bin_dir.mkdir(parents=True, exist_ok=True)
                    shutil.copy2(candidate, bin_dir / name)
                    _make_executable(bin_dir / name)

    for name in LEGAL_NAMES:
        legal_src = output / "share" / "rigExec" / name
        if not legal_src.is_file():
            legal_src = source / name
        if legal_src.is_file():
            shutil.copy2(legal_src, output / name)

    contracts = _read_contract_versions(source)
    (output / "README-sdk.md").write_text(
        readme_text(version, platform, kind, args.openusd_version,
                    args.python_version, contracts),
        encoding="utf-8")

    manifest: dict[str, object] = {
        "package": "usdRig-runtime-sdk" if kind == "runtime" else "usdRig-sdk",
        "kind": kind,
        "with_usd": kind == "sdk",
        "version": version,
        "platform": args.platform_slug or platform,
        "git_sha": args.git_sha or None,
        "generated_utc": datetime.datetime.now(
            datetime.timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ"),
        "rigexec_format_version": contracts["rigexec_format_version"],
        "registry_abi_version": contracts["registry_abi_version"],
    }
    if kind == "sdk":
        manifest["binder_abi_version"] = contracts["binder_abi_version"]
        if args.openusd_version:
            manifest["openusd_version"] = args.openusd_version
        if args.python_version:
            manifest["python_version"] = args.python_version
    (output / "sdk-manifest.json").write_text(
        json.dumps(manifest, indent=2) + "\n", encoding="utf-8")
    return output


def create_archive(output: Path, archive: Path) -> Path:
    archive = Path(archive).resolve()
    archive.parent.mkdir(parents=True, exist_ok=True)
    if archive.suffix == ".zip":
        with zipfile.ZipFile(archive, "w", zipfile.ZIP_DEFLATED) as zf:
            for path in sorted(output.rglob("*")):
                if path.is_file():
                    zf.write(path, path.relative_to(output.parent))
    elif archive.name.endswith((".tar.gz", ".tgz")):
        with tarfile.open(archive, "w:gz") as tf:
            tf.add(output, arcname=output.name)
    else:
        raise SystemExit(f"unsupported archive type: {archive}")
    return archive


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--kind", choices=KINDS, required=True,
                        help="runtime (RIGEXEC_WITH_USD=OFF) or sdk "
                             "(RIGEXEC_WITH_USD=ON)")
    parser.add_argument("--install-dir", required=True,
                        help="cmake --install prefix to package")
    parser.add_argument("--output", required=True)
    parser.add_argument("--version", required=True,
                        help="release version, with or without leading v")
    parser.add_argument("--platform", choices=PLATFORMS,
                        default={"win32": "windows", "darwin": "macos"}.get(
                            sys.platform, "linux"))
    parser.add_argument("--platform-slug", default="",
                        help="manifest/archive label, e.g. linux-x64")
    parser.add_argument("--source-root", default=".",
                        help="usdRig checkout (for contract versions and "
                             "fallback legal texts)")
    parser.add_argument("--rig-build-dir", default="",
                        help="optional build tree to copy CLI tools from "
                             "(sdk kind only)")
    parser.add_argument("--openusd-version", default="",
                        help="OpenUSD version built against (sdk kind)")
    parser.add_argument("--python-version", default="",
                        help="Python version built against (sdk kind)")
    parser.add_argument("--git-sha", default="")
    parser.add_argument("--archive", default="",
                        help="also write this .zip / .tar.gz of the SDK")
    parser.add_argument("--force", action="store_true",
                        help="assemble into a non-empty output directory")
    args = parser.parse_args(argv)

    problems = validate(args)
    if problems:
        for problem in problems:
            print(f"assemble_sdk: {problem}", file=sys.stderr)
        return 2
    output = assemble(args)
    print(f"sdk: {output}")
    if args.archive:
        print(f"archive: {create_archive(output, Path(args.archive))}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
