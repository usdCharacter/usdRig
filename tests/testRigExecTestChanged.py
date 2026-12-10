#!/usr/bin/env python3
"""Check that bin/test_changed.sh hands its paths to the test selector.

usage: tests/testRigExecTestChanged.py

Without a coverage map the script used to call tools/select_affected_tests.py
with no arguments, so every invocation stopped at the selector's usage error.
Each case runs the script without --run and expects the selector's ctest line.
"""
import os
import pathlib
import subprocess
import sys

ROOT = pathlib.Path(__file__).resolve().parents[1]
SCRIPT = ROOT / "bin" / "test_changed.sh"

CASES = [
    (["libs/rigExecMath/dualQuatKernel.h"], "testRigExecDualQuatKernel"),
    (["--quick", "libs/rigExecMath/dualQuatKernel.h"], "testRigExecDualQuatKernel"),
]


def main() -> int:
    failures = []
    for args, expected in CASES:
        env = {k: v for k, v in os.environ.items() if k != "RIGEXEC_COVERAGE_MAP"}
        result = subprocess.run(["bash", str(SCRIPT), *args], cwd=ROOT,
                                capture_output=True, text=True, env=env)
        if result.returncode != 0 or "ctest --test-dir build" not in result.stdout \
                or expected not in result.stdout:
            failures.append(f"bin/test_changed.sh {' '.join(args)}: exit "
                            f"{result.returncode}\n{result.stderr.strip()}")
    for failure in failures:
        print(failure)
    print("testRigExecTestChanged:", "FAILED" if failures else "ok")
    return 1 if failures else 0


if __name__ == "__main__":
    sys.exit(main())
