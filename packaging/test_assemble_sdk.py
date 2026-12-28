#!/usr/bin/env python3
"""Synthetic-tree tests for packaging/assemble_sdk.py.

Exercises both ``--kind runtime`` (USD-free RIGEXEC_WITH_USD=OFF SDK) and
``--kind sdk`` (full RIGEXEC_WITH_USD=ON C++ dev SDK), including CMake
config path sanitization, archive creation, and input validation.

Run directly:  python3 packaging/test_assemble_sdk.py
Or via ctest:  testRigExecSdkPackaging.
"""

from __future__ import annotations

import json
import subprocess
import sys
import tarfile
import tempfile
import unittest
import zipfile
from pathlib import Path

HERE = Path(__file__).resolve().parent
ASSEMBLE = HERE / "assemble_sdk.py"
REPO_ROOT = HERE.parent


def touch(path: Path, text: str = "x\n") -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(text, encoding="utf-8")


def make_install(base: Path, kind: str, platform: str) -> dict[str, Path]:
    install = base / f"install-{kind}-{platform}"
    cmake_dir = install / "lib" / "cmake" / "rigExec"
    with_usd = "ON" if kind == "sdk" else "OFF"
    cfg_lines = [
        f"set(rigExec_WITH_USD {with_usd})",
    ]
    if kind == "sdk":
        cfg_lines.append(
            'set(rigExec_USD_INSTALL_DIR "/home/runner/work/usdRig/usd-install"'
            ' CACHE PATH "OpenUSD prefix RigExec was built against")')
    touch(cmake_dir / "rigExecConfig.cmake", "\n".join(cfg_lines) + "\n")
    touch(cmake_dir / "rigExecConfigVersion.cmake", "# version\n")
    touch(cmake_dir / "rigExecTargets.cmake", "# targets\n")
    touch(cmake_dir / "rigExecOpPlugin.cmake", "# op plugin\n")
    touch(cmake_dir / "rigexec_flags.cmake", "# flags\n")
    touch(cmake_dir / "generateMoverSchema.py", "# schema gen\n")

    touch(install / "include" / "rigExecRuntime" / "runtime.h", "// runtime\n")
    touch(install / "include" / "flatbuffers" / "flatbuffers.h", "// fb\n")
    lib_name = ("rigExecRuntime.lib" if platform == "windows"
                else "librigExecRuntime.a")
    touch(install / "lib" / lib_name, "archive\n")

    share = install / "share" / "rigExec"
    touch(share / "runtimeSources.txt", "libs/rigExecRuntime/open.cpp\n")
    touch(share / "exactFpFlags.txt", "-ffp-contract=off\n")
    for name in ("LICENSE", "NOTICE", "THIRD_PARTY_NOTICES.md"):
        touch(share / name, f"{name}\n")

    build = base / f"build-{kind}-{platform}"
    build.mkdir(parents=True, exist_ok=True)
    if kind == "sdk":
        touch(install / "include" / "rigExecScene" / "registerScene.h")
        touch(install / "include" / "rigExecAuthoring" / "builder.h")
        scene_lib = {"windows": "rigExecScene.dll",
                     "macos": "librigExecScene.dylib",
                     "linux": "librigExecScene.so"}[platform]
        touch(install / "lib" / scene_lib, "shared\n")
        for plug in ("rigExecSchema", "rigExecImaging"):
            touch(install / "lib" / "usd" / plug / "resources" /
                  "plugInfo.json", "{}\n")
        suffix = ".exe" if platform == "windows" else ""
        for tool in ("rigExecPose", "rigExecBake", "rigExecReplayInputs"):
            touch(build / f"{tool}{suffix}", "tool\n")

    return {"install": install, "build": build}


class AssembleSdkTest(unittest.TestCase):
    def setUp(self):
        self._tmp = tempfile.TemporaryDirectory()
        self.base = Path(self._tmp.name)

    def tearDown(self):
        self._tmp.cleanup()

    def test_runtime_sdk_linux_tarball(self):
        trees = make_install(self.base, "runtime", "linux")
        output = self.base / "usdRig-runtime-sdk-1.2.0-linux-x64"
        archive = self.base / "usdRig-runtime-sdk-1.2.0-linux-x64.tar.gz"
        proc = subprocess.run([
            sys.executable, str(ASSEMBLE),
            "--kind", "runtime",
            "--install-dir", str(trees["install"]),
            "--output", str(output),
            "--version", "v1.2.0",
            "--platform", "linux",
            "--platform-slug", "linux-x64",
            "--source-root", str(REPO_ROOT),
            "--git-sha", "abc1234",
            "--archive", str(archive),
        ], capture_output=True, text=True)
        self.assertEqual(proc.returncode, 0, proc.stderr)
        self.assertTrue((output / "lib" / "librigExecRuntime.a").is_file())
        self.assertTrue((output / "include" / "rigExecRuntime" /
                         "runtime.h").is_file())
        self.assertTrue((output / "LICENSE").is_file())
        self.assertTrue((output / "README-sdk.md").is_file())
        manifest = json.loads(
            (output / "sdk-manifest.json").read_text(encoding="utf-8"))
        self.assertEqual(manifest["package"], "usdRig-runtime-sdk")
        self.assertEqual(manifest["kind"], "runtime")
        self.assertFalse(manifest["with_usd"])
        self.assertEqual(manifest["version"], "1.2.0")
        self.assertEqual(manifest["platform"], "linux-x64")
        self.assertEqual(manifest["git_sha"], "abc1234")
        self.assertIsInstance(manifest["rigexec_format_version"], int)
        self.assertIsInstance(manifest["registry_abi_version"], int)
        self.assertTrue(archive.is_file())
        with tarfile.open(archive) as tf:
            names = tf.getnames()
        self.assertTrue(any(n.endswith("/sdk-manifest.json") for n in names))
        self.assertTrue(any(n.endswith("/lib/librigExecRuntime.a")
                            for n in names))

    def test_full_sdk_windows_zip_sanitizes_usd_dir_and_copies_tools(self):
        trees = make_install(self.base, "sdk", "windows")
        output = self.base / "usdRig-sdk-1.2.0-windows-x64"
        archive = self.base / "usdRig-sdk-1.2.0-windows-x64.zip"
        proc = subprocess.run([
            sys.executable, str(ASSEMBLE),
            "--kind", "sdk",
            "--install-dir", str(trees["install"]),
            "--output", str(output),
            "--version", "1.2.0",
            "--platform", "windows",
            "--platform-slug", "windows-x64",
            "--source-root", str(REPO_ROOT),
            "--rig-build-dir", str(trees["build"]),
            "--openusd-version", "26.08",
            "--python-version", "3.11",
            "--git-sha", "deadbeef",
            "--archive", str(archive),
        ], capture_output=True, text=True)
        self.assertEqual(proc.returncode, 0, proc.stderr)
        cfg = (output / "lib" / "cmake" / "rigExec" /
               "rigExecConfig.cmake").read_text(encoding="utf-8")
        self.assertNotIn("/home/runner/work", cfg)
        self.assertIn('set(rigExec_USD_INSTALL_DIR "" CACHE PATH', cfg)
        for tool in ("rigExecPose.exe", "rigExecBake.exe",
                     "rigExecReplayInputs.exe"):
            self.assertTrue((output / "bin" / tool).is_file())
        manifest = json.loads(
            (output / "sdk-manifest.json").read_text(encoding="utf-8"))
        self.assertEqual(manifest["package"], "usdRig-sdk")
        self.assertTrue(manifest["with_usd"])
        self.assertEqual(manifest["openusd_version"], "26.08")
        self.assertEqual(manifest["python_version"], "3.11")
        self.assertIsInstance(manifest["binder_abi_version"], int)
        with zipfile.ZipFile(archive) as zf:
            names = zf.namelist()
        self.assertTrue(any(n.endswith("bin/rigExecBake.exe") for n in names))
        self.assertTrue(any(n.endswith("sdk-manifest.json") for n in names))

    def test_runtime_kind_rejects_usd_enabled_install(self):
        trees = make_install(self.base, "sdk", "linux")
        proc = subprocess.run([
            sys.executable, str(ASSEMBLE),
            "--kind", "runtime",
            "--install-dir", str(trees["install"]),
            "--output", str(self.base / "bad-runtime"),
            "--version", "nightly",
            "--platform", "linux",
        ], capture_output=True, text=True)
        self.assertEqual(proc.returncode, 2)
        self.assertIn("RIGEXEC_WITH_USD=OFF", proc.stderr)
        self.assertIn("rigExecScene", proc.stderr)

    def test_sdk_kind_rejects_usd_free_install(self):
        trees = make_install(self.base, "runtime", "linux")
        proc = subprocess.run([
            sys.executable, str(ASSEMBLE),
            "--kind", "sdk",
            "--install-dir", str(trees["install"]),
            "--output", str(self.base / "bad-sdk"),
            "--version", "nightly",
            "--platform", "linux",
        ], capture_output=True, text=True)
        self.assertEqual(proc.returncode, 2)
        self.assertIn("RIGEXEC_WITH_USD=ON", proc.stderr)

    def test_missing_inputs_report_every_problem(self):
        empty = self.base / "empty"
        empty.mkdir()
        proc = subprocess.run([
            sys.executable, str(ASSEMBLE),
            "--kind", "sdk",
            "--install-dir", str(empty),
            "--output", str(self.base / "out"),
            "--version", "1.2.0",
            "--platform", "linux",
        ], capture_output=True, text=True)
        self.assertEqual(proc.returncode, 2)
        for needle in ("CMake config", "rigExecRuntime headers",
                       "runtimeSources manifest", "rigExecScene headers",
                       "rigExecSchema plugInfo"):
            self.assertIn(needle, proc.stderr)


if __name__ == "__main__":
    unittest.main(verbosity=2)
