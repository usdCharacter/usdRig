#!/bin/bash
# Run a command that downloads something, up to three times. pip retries a
# refused connection itself, but not a download that ends early, which it
# reports as a hash mismatch.
#
# Usage: tools/ci_retry.sh COMMAND [ARG...]
set -uo pipefail

for attempt in 1 2 3; do
    "$@" && exit 0
    status=$?
    echo "attempt $attempt of 3 failed (exit $status): $*" >&2
    [ "$attempt" -lt 3 ] && sleep "${CI_RETRY_DELAY:-15}"
done
exit "$status"
