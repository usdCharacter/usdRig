#!/usr/bin/env python3
"""Pick the tests a change can affect from the code each test actually runs.

usage:
  tools/coverage_tests.py record BUILD MAP.json [-j N] [-R REGEX] [--functions]
  tools/coverage_tests.py select MAP.json [--build DIR] [--diff REV] [paths...]
  tools/coverage_tests.py --self-test

record runs every test of a tree built with --coverage, each with its own
GCOV_PREFIX, and writes MAP.json: for each test, the translation units it
executed (any counted arc) and its run time. Configure such a tree with
  cmake -S . -B build-cov -G Ninja -DCMAKE_BUILD_TYPE=Release \\
    -DCMAKE_CXX_FLAGS="--coverage -fprofile-update=atomic" \\
    -DCMAKE_C_FLAGS=--coverage -DCMAKE_EXE_LINKER_FLAGS=--coverage \\
    -DCMAKE_SHARED_LINKER_FLAGS=--coverage ...
(GCC; recording takes about twice a normal full run).

select maps changed paths to tests. A C++ source selects the tests that ran
it. A header selects the tests that ran any source including it, read from
the Ninja dependency log of --build (default: $RIGEXEC_BUILD_DIR or build).
Tests the map does not know (added since it was recorded) are always
selected. Any other path (CMake, scripts, example data, a source the map and
the dependency log both lack) falls back: select prints the reason and exits
3, and the caller runs tools/select_affected_tests.py's set instead.

With --functions, record keeps the functions each test executed, and the
source lines of every function (from gcov-dump on the .gcno files). select
then diffs each changed C++ file against the map's revision: when every
changed line lies inside functions some test ran, it selects only the tests
that ran those functions (in any unit, so an inline or template function in
a header counts wherever it was compiled). A change anywhere else in the
file (declarations, globals, macros, a function no test ran, a new function)
selects by file as above.

The map is a record of one revision. A change can make a test reach code it
did not run before only by changing code that test did run, which selects it.
What it cannot see: data files, CMake, and code reached only through a
changed path the map lacks; those fall back. Run the full suite before
merging; this is for the edit-build-test loop.
"""

from __future__ import annotations

import argparse
import json
import os
import re
import struct
import subprocess
import sys
import tempfile
import time
from collections import defaultdict
from concurrent.futures import FIRST_COMPLETED, ThreadPoolExecutor, wait

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
FALLBACK = 3
CXX = re.compile(r"\.(c|cc|cpp|cxx|h|hh|hpp|hxx|inl)$")
GCDA_ARCS = 0x01A10000


def gcda_executed(data: bytes) -> bool:
    """True when a .gcda image holds a nonzero arc counter."""
    if len(data) < 16 or data[:4] not in (b"adcg", b"gcda"):
        return False
    pos = 16  # magic, version, stamp, checksum (GCC 12+)
    while pos + 8 <= len(data):
        tag, length = struct.unpack_from("<Ii", data, pos)
        pos += 8
        if length < 0:  # GCC writes all-zero counters as a negated length
            continue
        if tag == GCDA_ARCS and any(
                struct.unpack_from("<%dq" % (length // 8), data, pos)):
            return True
        pos += length
    return False


GCDA_FUNCTION = 0x01000000


def gcda_functions(data: bytes) -> set:
    """Idents of the functions in a .gcda image with a nonzero arc counter."""
    out, current, pos = set(), None, 16
    while pos + 8 <= len(data):
        tag, length = struct.unpack_from("<Ii", data, pos)
        pos += 8
        if tag == GCDA_FUNCTION and length >= 4:
            current = struct.unpack_from("<I", data, pos)[0]
        elif (tag == GCDA_ARCS and length > 0 and current is not None and any(
                struct.unpack_from("<%dq" % (length // 8), data, pos))):
            out.add(current)
        if length > 0:
            pos += length
    return out


def _ctest_tests(build):
    out = subprocess.check_output(
        ["ctest", "--test-dir", build, "--show-only=json-v1"], text=True)
    for test in json.loads(out)["tests"]:
        props = {p["name"]: p["value"] for p in test.get("properties", [])}
        if test.get("command") and not props.get("DISABLED"):
            yield test["name"], test["command"], props


def _ordered(tests):
    """(name, command, props, prerequisites) in CTest's declared order; the
    prerequisites are DEPENDS and the setup tests of required fixtures."""
    names = {name for name, _, _ in tests}
    setups = defaultdict(set)
    for name, _, props in tests:
        for fixture in props.get("FIXTURES_SETUP") or []:
            setups[fixture].add(name)
    ordered = []
    for name, command, props in tests:
        needs = set(props.get("DEPENDS") or [])
        for fixture in props.get("FIXTURES_REQUIRED") or []:
            needs |= setups.get(fixture, set())
        ordered.append((name, command, props, (needs & names) - {name}))
    return ordered


def _environment(props, prefix):
    env = dict(os.environ)
    for item in props.get("ENVIRONMENT") or []:
        key, _, value = item.partition("=")
        env[key] = value
    for item in props.get("ENVIRONMENT_MODIFICATION") or []:
        key, rest = item.split("=", 1)
        op, _, value = rest.partition(":")
        current = env.get(key, "")
        if op == "set":
            env[key] = value
        elif op == "reset":
            env.pop(key, None)
        elif op == "path_list_prepend":
            env[key] = value + (os.pathsep + current if current else "")
        elif op == "path_list_append":
            env[key] = (current + os.pathsep if current else "") + value
    env["GCOV_PREFIX"] = prefix
    env["GCOV_PREFIX_STRIP"] = "0"
    return env


def _units(prefix, functions=False):
    units = set()
    for directory, _, files in os.walk(prefix):
        for name in files:
            if not name.endswith(".gcda"):
                continue
            path = os.path.join(directory, name)
            match = re.search(r"/CMakeFiles/[^/]+\.dir/(.+)\.gcda$", path)
            if match:
                with open(path, "rb") as handle:
                    data = handle.read()
                if functions:
                    units.update(f"{match.group(1)}#{ident}"
                                 for ident in gcda_functions(data))
                elif gcda_executed(data):
                    units.add(match.group(1))
    return units


def record(args):
    build = os.path.abspath(args.build)
    tests = [t for t in _ctest_tests(build) if re.search(args.R or "", t[0])]
    scratch = tempfile.mkdtemp(prefix="coverage-tests-")
    result = {"revision": subprocess.run(
        ["git", "-C", ROOT, "rev-parse", "HEAD"], capture_output=True,
        text=True).stdout.strip(), "tests": {}}
    failed = []

    def run(item):
        name, command, props = item
        prefix = os.path.join(scratch, re.sub(r"[^\w.-]", "_", name))
        start = time.time()
        try:
            code = subprocess.run(
                command, cwd=props.get("WORKING_DIRECTORY") or build,
                env=_environment(props, prefix), stdout=subprocess.DEVNULL,
                stderr=subprocess.DEVNULL,
                # Instrumented code runs slower; allow four times the limit.
                timeout=4 * (props.get("TIMEOUT") or 1500)).returncode
        except subprocess.TimeoutExpired:
            code = "timeout"
        seconds = time.time() - start
        units = _units(prefix, args.functions)
        if args.functions:
            units = sorted({key.split("#")[0] for key in units}), units
        else:
            units = sorted(units), None
        subprocess.run(["rm", "-rf", "--", prefix])
        return name, code, seconds, units, props.get("SKIP_RETURN_CODE")

    index, ids = ([], {})
    if args.functions:
        index = function_index(build)
        ids = {entry[0]: number for number, entry in enumerate(index)}
        result["functions"] = index
    order = _ordered(tests)
    total = len(order)
    with ThreadPoolExecutor(args.j) as pool:
        pending = {}
        finished = set()
        queue = list(order)
        done = 0
        while queue or pending:
            # Start every test whose prerequisites have finished.
            for item in list(queue):
                if len(pending) >= args.j:
                    break
                if item[3] <= finished:
                    queue.remove(item)
                    pending[pool.submit(run, item[:3])] = item[0]
            if not pending:
                raise SystemExit("coverage_tests: dependency cycle among "
                                 + " ".join(i[0] for i in queue))
            future = next(iter(wait(pending, return_when=FIRST_COMPLETED).done))
            finished.add(pending.pop(future))
            name, code, seconds, (units, keys), skip = future.result()
            done += 1
            result["tests"][name] = {"seconds": round(seconds, 2),
                                     "units": units}
            if keys is not None:
                result["tests"][name]["functions"] = sorted(
                    ids[k] for k in keys if k in ids)
            print(f"{done}/{total} {name} rc={code} {seconds:.1f}s "
                  f"{len(units)} units", flush=True)
            if code not in (0, skip):
                failed.append(name)
    with open(args.map, "w") as handle:
        json.dump(result, handle, indent=0 if not args.functions else None,
                  sort_keys=True, separators=None if not args.functions else (",", ":"))
    os.rmdir(scratch) if not os.listdir(scratch) else None
    if failed:
        print("failed under coverage (still recorded): " + " ".join(failed))
    return 0


def function_index(build):
    """[unit#ident, repo-relative source, first line, last line] for every
    function the instrumented build compiled from a source in this repository."""
    pattern = re.compile(r"FUNCTION ident=(\d+),.*?`[^']*' (\S+):(\d+):\d+-(\d+):\d+")
    notes = []
    for directory, _, files in os.walk(build):
        notes += [os.path.join(directory, f) for f in files if f.endswith(".gcno")]

    def read(path):
        match = re.search(r"/CMakeFiles/[^/]+\.dir/(.+)\.gcno$", path)
        if not match:
            return []
        text = subprocess.run(["gcov-dump", path], capture_output=True,
                              text=True).stdout
        rows = []
        for line in text.splitlines():
            found = pattern.search(line)
            if not found:
                continue
            source = found.group(2)
            if not os.path.isabs(source):
                source = os.path.normpath(os.path.join(build, source))
            if source.startswith(ROOT + "/"):
                rows.append([f"{match.group(1)}#{found.group(1)}",
                             source[len(ROOT) + 1:], int(found.group(3)),
                             int(found.group(4))])
        return rows

    with ThreadPoolExecutor(os.cpu_count() or 4) as pool:
        return [row for rows in pool.map(read, sorted(notes)) for row in rows]


def changed_lines(revision, path):
    """Line ranges of `path` at `revision` that the working tree changed, as
    (first, last) pairs; an insertion after line n is (n, n)."""
    out = subprocess.run(["git", "-C", ROOT, "diff", "-U0", revision, "--", path],
                         capture_output=True, text=True).stdout
    ranges = []
    for match in re.finditer(r"^@@ -(\d+)(?:,(\d+))? ", out, re.M):
        first, count = int(match.group(1)), int(match.group(2) or 1)
        ranges.append((first, first + count - 1) if count else (first, first))
    return ranges


def header_users(build):
    """repo-relative path -> repo-relative sources whose objects depend on it."""
    try:
        out = subprocess.check_output(["ninja", "-C", build, "-t", "deps"],
                                      text=True, stderr=subprocess.DEVNULL)
    except (OSError, subprocess.CalledProcessError):
        return {}
    return _parse_deps(out, ROOT)


def _parse_deps(text, root):
    users = defaultdict(set)
    unit = None
    for line in text.splitlines():
        if line and not line[0].isspace():
            match = re.search(r"CMakeFiles/[^/]+\.dir/(.+)\.o(bj)?: #deps", line)
            unit = match.group(1) if match else None
        elif unit:
            dep = line.strip()
            if dep.startswith(root + "/"):
                users[dep[len(root) + 1:]].add(unit)
    return users


def choose(tests, all_names, users, paths, functions=None, changes=None):
    """(selected names, fallback reason or None, paths narrowed to functions).

    functions: the map's function index, when it has one. changes: path ->
    changed line ranges at the map's revision (None for a new file)."""
    by_unit = defaultdict(set)
    by_function = defaultdict(set)
    for name, entry in tests.items():
        for unit in entry["units"]:
            by_unit[unit].add(name)
        for number in entry.get("functions", ()):
            by_function[number].add(name)
    spans = defaultdict(list)
    for number, (_, source, first, last) in enumerate(functions or ()):
        spans[source].append((first, last, number))
    selected = set(n for n in all_names if n not in tests)
    narrowed = []
    for path in paths:
        if not CXX.search(path) or not path.startswith(("libs/", "tests/")):
            return None, f"{path} is not a C++ source or header under libs/ or tests/", []
        lines = (changes or {}).get(path)
        if lines and spans.get(path):
            # Every changed line must sit inside a function some test ran.
            hit = set()
            for low, high in lines:
                inside = {n for first, last, n in spans[path]
                          if first <= low and high <= last}
                if not inside or not any(by_function.get(n) for n in inside):
                    hit = None
                    break
                hit |= {n for n in inside if by_function.get(n)}
            if hit:
                for number in hit:
                    selected |= by_function[number]
                narrowed.append(path)
                continue
        units = {path} | users.get(path, set())
        if path not in by_unit and path not in users:
            return None, f"{path} is in neither the coverage map nor the build's dependency log", []
        for unit in units:
            selected |= by_unit.get(unit, set())
    return selected, None, narrowed


def select(args):
    with open(args.map) as handle:
        data = json.load(handle)
    tests = data["tests"]
    paths = list(args.paths)
    if args.diff:
        paths += subprocess.check_output(
            ["git", "-C", ROOT, "diff", "--name-only", "--diff-filter=ACMR",
             args.diff], text=True).split()
        paths += subprocess.check_output(
            ["git", "-C", ROOT, "ls-files", "--others", "--exclude-standard"],
            text=True).split()
    paths = sorted(set(paths))
    if not paths:
        print("coverage_tests: no paths", file=sys.stderr)
        return 2
    build = args.build or os.environ.get("RIGEXEC_BUILD_DIR") or os.path.join(ROOT, "build")
    commands = ({n: c for n, c, _ in _ctest_tests(build)}
                if os.path.isdir(build) else {})
    names = list(commands) or list(tests)
    functions = data.get("functions")
    changes = None
    if functions and data.get("revision"):
        changes = {p: changed_lines(data["revision"], p) for p in paths
                   if CXX.search(p)}
    chosen, reason, narrowed = choose(tests, names, header_users(build), paths,
                                      functions, changes)
    if reason:
        print("fallback: " + reason)
        return FALLBACK
    chosen = sorted(chosen)
    seconds = sum(tests.get(n, {}).get("seconds", 0) for n in chosen)
    if narrowed:
        print("by function: " + " ".join(narrowed))
    print(f"tests ({len(chosen)}, about {seconds:.0f} test-seconds under coverage):")
    for name in chosen:
        print("  " + name)
    # Build the selected tests' own executables; a test that runs through
    # another program (cmake -P, a script) needs the whole tree.
    targets = set()
    for name in chosen:
        exe = (commands.get(name) or [""])[0]
        if os.path.dirname(exe) == os.path.abspath(build):
            targets.add(os.path.basename(exe))
        else:
            targets = None
            break
    print("build:")
    if targets is None or not commands:
        print("  cmake --build build")
    elif targets:
        print("  cmake --build build --target " + " ".join(sorted(targets)))
    print("ctest:")
    if chosen:
        print("  ctest --test-dir build -R '^(" + "|".join(map(re.escape, chosen)) + ")$'")
    else:
        print("  (none: no test runs this code)")
    return 0


def self_test():
    # A gcda image: header, a function record, then arc counters.
    header = b"adcg" + struct.pack("<III", 0, 0, 0)
    zero = header + struct.pack("<Ii", GCDA_ARCS, -16)
    hit = header + struct.pack("<Ii", GCDA_ARCS, 16) + struct.pack("<qq", 0, 3)
    assert not gcda_executed(zero) and gcda_executed(hit)
    deps = ("CMakeFiles/a.dir/libs/x/a.cpp.o: #deps 2, deps mtime 1 (VALID)\n"
            "    /r/libs/x/a.cpp\n    /r/libs/x/a.h\n    /usr/include/z.h\n")
    users = _parse_deps(deps, "/r")
    assert users["libs/x/a.h"] == {"libs/x/a.cpp"} and "/usr/include/z.h" not in users
    tests = {"t1": {"units": ["libs/x/a.cpp"]}, "t2": {"units": ["libs/y/b.cpp"]}}
    names = ["t1", "t2", "t3"]
    assert gcda_functions(header + struct.pack("<II", GCDA_FUNCTION, 12)
                          + struct.pack("<III", 7, 0, 0) + struct.pack("<Ii", GCDA_ARCS, 8)
                          + struct.pack("<q", 2)) == {7}
    assert choose(tests, names, users, ["libs/x/a.h"])[0] == {"t1", "t3"}
    assert choose(tests, names, users, ["libs/y/b.cpp"])[0] == {"t2", "t3"}
    assert choose(tests, names, users, ["CMakeLists.txt"])[1]
    assert choose(tests, names, users, ["libs/z/new.cpp"])[1]
    # Function level: f0 (lines 1-5) ran in t1 and t2, f1 (8-9) only in t2.
    ftests = {"t1": {"units": ["libs/x/a.cpp"], "functions": [0]},
              "t2": {"units": ["libs/x/a.cpp"], "functions": [0, 1]}}
    index = [["libs/x/a.cpp#1", "libs/x/a.cpp", 1, 5],
             ["libs/x/a.cpp#2", "libs/x/a.cpp", 8, 9],
             ["libs/x/a.cpp#3", "libs/x/a.cpp", 11, 12]]
    def pick(lines):
        return choose(ftests, ["t1", "t2"], {}, ["libs/x/a.cpp"], index,
                      {"libs/x/a.cpp": lines})[0]
    assert pick([(8, 9)]) == {"t2"}
    assert pick([(2, 3)]) == {"t1", "t2"}
    assert pick([(6, 6)]) == {"t1", "t2"}  # between functions: by file
    assert pick([(11, 11)]) == {"t1", "t2"}  # a function no test ran: by file
    print("coverage_tests self-test: ok")
    return 0


def main(argv=None):
    if argv is None:
        argv = sys.argv[1:]
    if argv == ["--self-test"]:
        return self_test()
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = parser.add_subparsers(dest="cmd", required=True)
    rec = sub.add_parser("record")
    rec.add_argument("build")
    rec.add_argument("map")
    rec.add_argument("-j", type=int, default=os.cpu_count() or 4)
    rec.add_argument("-R", default="")
    rec.add_argument("--functions", action="store_true")
    sel = sub.add_parser("select")
    sel.add_argument("map")
    sel.add_argument("--build")
    sel.add_argument("--diff")
    sel.add_argument("paths", nargs="*")
    args = parser.parse_args(argv)
    return record(args) if args.cmd == "record" else select(args)


if __name__ == "__main__":
    sys.exit(main())
