#!/usr/bin/env python3
import argparse
import os
import platform
import re
import shutil
import subprocess
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
ROWS = ROOT / "tests" / "fixtures" / "execRows"
FIXTURES = ROOT / "tests" / "fixtures"
FIXTURE_CALL = re.compile(
    r"^rigexec_add_fixture_checks\((\S+)\s+(\S+)\s+(\S+)\s+(\S+)\)", re.M)
REFERENCE = re.compile(r"^protocol exec-rows reference=([a-z0-9_]+-[a-z0-9_]+-[a-z0-9]+) ")
SAFE_NAME = re.compile(r"^[A-Za-z0-9_.-]+$")
PARTS = ("rows", "fixtures", "program")


def fail(message):
    print("regenerate_goldens: " + message, file=sys.stderr)
    sys.exit(1)


def build_dir(value):
    path = Path(value or os.environ.get("RIGEXEC_BUILD_DIR") or ROOT / "build")
    return path if path.is_absolute() else ROOT / path


def executable(build, name):
    for candidate in (build / name, build / (name + ".exe")):
        if candidate.is_file():
            return candidate
    fail("%s is not built in %s" % (name, build))


def run(command, env=None):
    print("+ " + " ".join(str(part) for part in command), flush=True)
    merged = dict(os.environ)
    merged.update(env or {})
    result = subprocess.run([str(part) for part in command], cwd=ROOT, env=merged)
    if result.returncode:
        fail("%s exited with %d" % (Path(str(command[0])).name, result.returncode))


def cache_value(build, name):
    cache = build / "CMakeCache.txt"
    if not cache.is_file():
        fail("%s is not a configured build directory" % build)
    for line in cache.read_text(encoding="utf-8", errors="replace").splitlines():
        if line.startswith(name + ":"):
            return line.split("=", 1)[1]
    return ""


def fixture_reference_config(build):
    machine = platform.machine().lower()
    return (platform.system() == "Linux" and machine in ("x86_64", "amd64")
            and cache_value(build, "CMAKE_CXX_COMPILER_ID") == "GNU"
            and cache_value(build, "CMAKE_CXX_COMPILER_VERSION").startswith("13."))


def fixture_checks():
    text = (ROOT / "CMakeLists.txt").read_text(encoding="utf-8")
    return [match.groups()[1:] for match in FIXTURE_CALL.finditer(text)]


def snapshot(destination):
    if ROWS.is_dir():
        shutil.copytree(ROWS, destination)
    else:
        destination.mkdir(parents=True)


def record_rows(build, jobs):
    run(["ctest", "--test-dir", build, "-R", "^testRigExecExecGoldens_", "-j",
         str(jobs), "--output-on-failure"], {"RIGEXEC_RECORD_EXEC_ROWS": "1"})


def record_fixtures(build, out_dir):
    pose = executable(build, "rigExecPose")
    for directory, fixture, rig in fixture_checks():
        target = (out_dir or FIXTURES) / directory / (fixture + ".golden")
        target.parent.mkdir(parents=True, exist_ok=True)
        run([pose, FIXTURES / directory / (fixture + ".usda"), "--rig", rig,
             "--frames", "0,1,2,3,4", "--cpu-reference", "--golden-out", target],
            {"RIGEXEC_ENABLE_SIMD": "0"})


def record_program(build):
    run(["ctest", "--test-dir", build, "-R", "^testRigExecRuntimeFixture$",
         "--output-on-failure"], {"RIGEXEC_UPDATE_FIXTURES": "1"})


def golden_reference(path):
    with open(path, encoding="utf-8", errors="replace") as handle:
        lines = [handle.readline() for _ in range(3)]
    if lines[0].strip() != "rigexec-golden 3":
        return None
    match = REFERENCE.match(lines[2])
    return match.group(1) if match else None


def download(run_id, repo, destination):
    command = ["gh", "run", "download", str(run_id), "--dir", str(destination),
               "--pattern", "exec-rows-*", "--pattern", "fixture-goldens-*"]
    if repo:
        command += ["--repo", repo]
    run(command)


def place_ci(downloaded, keep_stale):
    sets = {}
    for path in sorted(downloaded.rglob("*.golden")):
        artifact = path.relative_to(downloaded).parts[0]
        if not SAFE_NAME.match(path.name):
            fail("unexpected file name %s" % path)
        if artifact.startswith("exec-rows-"):
            reference = golden_reference(path)
            if not reference:
                fail("%s is not an exec-row golden" % path)
            content = path.read_bytes()
            previous = sets.setdefault(reference, {}).get(path.name)
            if previous is not None and previous != content:
                fail("two artifacts disagree on %s/%s" % (reference, path.name))
            sets[reference][path.name] = content
    if not sets:
        fail("the run holds no exec-row artifacts")
    for reference, files in sorted(sets.items()):
        prefix = reference.rsplit("-", 1)[0] + "-"
        for existing in sorted(ROWS.glob(prefix + "*")):
            if existing.name != reference and not keep_stale:
                print("removing stale set %s" % existing.name)
                shutil.rmtree(existing)
        target = ROWS / reference
        if target.is_dir():
            shutil.rmtree(target)
        target.mkdir(parents=True)
        for name, content in sorted(files.items()):
            (target / name).write_bytes(content)
        print("placed %d golden(s) in %s" % (len(files), target.relative_to(ROOT)))
    known = {(directory, fixture) for directory, fixture, _ in fixture_checks()}
    for artifact in sorted(downloaded.glob("fixture-goldens-*")):
        for path in sorted(artifact.rglob("*.golden")):
            relative = path.relative_to(artifact)
            if len(relative.parts) != 2 or (relative.parts[0], path.stem) not in known:
                fail("unexpected fixture golden %s" % relative)
            shutil.copyfile(path, FIXTURES / relative)
            print("placed %s" % (FIXTURES / relative).relative_to(ROOT))


def report(build, before, path):
    sets = executable(build, "testRigExecGoldenSets")
    result = subprocess.run([str(sets), "--report", str(before), str(ROWS)],
                            cwd=ROOT, capture_output=True, text=True)
    text = result.stdout
    diff = subprocess.run(["git", "diff", "--stat", "--", "tests/fixtures"],
                          cwd=ROOT, capture_output=True, text=True).stdout
    text += "\ngit diff --stat -- tests/fixtures\n" + (diff or "(no change)\n")
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(text, encoding="utf-8")
    summary = [line for line in text.splitlines() if "branch flip(s)" in line
               and line.startswith(tuple("0123456789"))]
    for line in summary:
        print(line)
    print("review report: %s" % path)
    if result.returncode:
        fail("testRigExecGoldenSets --report exited with %d" % result.returncode)


def main(argv):
    parser = argparse.ArgumentParser(
        description="Re-record the checked-in goldens and write a review report "
        "(tests/fixtures/README.md).")
    parser.add_argument("--build-dir", help="configured build tree "
                        "(default: RIGEXEC_BUILD_DIR, then build/)")
    parser.add_argument("--from-ci", metavar="RUN_ID",
                        help="place the exec-row and fixture goldens a GitHub "
                        "Actions run recorded instead of recording locally")
    parser.add_argument("--repo", help="OWNER/REPO for --from-ci")
    parser.add_argument("--keep-stale", action="store_true",
                        help="with --from-ci, keep other compiler versions' sets")
    parser.add_argument("--only", default="rows,fixtures,program",
                        help="comma-separated subset of rows, fixtures, program")
    parser.add_argument("--fixtures-out", type=Path,
                        help="write fixture goldens under this directory "
                        "instead of tests/fixtures")
    parser.add_argument("--fixtures-anywhere", action="store_true",
                        help="record fixture goldens on a configuration other "
                        "than Linux x86-64 GCC 13")
    parser.add_argument("--jobs", type=int, default=4)
    parser.add_argument("--report", type=Path,
                        help="review report path (default: <build>/golden-review.txt)")
    parser.add_argument("--no-report", action="store_true")
    args = parser.parse_args(argv)
    parts = [part for part in args.only.split(",") if part]
    if not parts or any(part not in PARTS for part in parts):
        parser.error("--only takes a comma-separated subset of %s" % ", ".join(PARTS))
    build = build_dir(args.build_dir)
    report_path = args.report or build / "golden-review.txt"
    with tempfile.TemporaryDirectory(prefix="rigexec-goldens-") as scratch:
        before = Path(scratch) / "before"
        snapshot(before)
        if args.from_ci:
            downloaded = Path(scratch) / "download"
            downloaded.mkdir()
            download(args.from_ci, args.repo, downloaded)
            place_ci(downloaded, args.keep_stale)
        else:
            if "rows" in parts:
                record_rows(build, args.jobs)
            if "fixtures" in parts:
                if args.fixtures_out or args.fixtures_anywhere or \
                        fixture_reference_config(build):
                    record_fixtures(build, args.fixtures_out)
                else:
                    print("skipping fixture goldens: they are recorded on Linux "
                          "x86-64 GCC 13 (or pass --fixtures-anywhere)")
            if "program" in parts:
                record_program(build)
        if not args.no_report:
            report(build, before, report_path)
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
