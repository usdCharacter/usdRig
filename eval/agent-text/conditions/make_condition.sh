#!/bin/bash
# Rebuild a condition tree from commit 619eb64a. usage: make_condition.sh <repo> <A|B|C>
set -euo pipefail
repo=$1; cond=$2; here=$(cd "$(dirname "$0")" && pwd)
git -C "$repo" checkout -q --detach 619eb64a
if [ "$cond" != A ]; then
    cp "$here/AGENTS.$cond.md" "$repo/AGENTS.md"
    git -C "$repo" rm -rq skills
    python3 - "$repo/asset_lib/components/README.md" <<'PY'
import sys
p = sys.argv[1]; s = open(p).read()
old = ("character. [worked-control-handoff.md](../../skills/compose-character/worked-control-handoff.md)\n"
       "walks through the table columns, the pose and the rebuild sequence.")
assert old in s
open(p, "w").write(s.replace(old, "character."))
PY
    git -C "$repo" add -A AGENTS.md asset_lib/components/README.md
fi
git -C "$repo" write-tree
