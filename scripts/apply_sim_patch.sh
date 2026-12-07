#!/bin/bash
# Applies patches/crazyswarm2-sim.patch to the Crazyswarm2 clone in src/deps, once.
set -e
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
PATCH="$HERE/patches/crazyswarm2-sim.patch"
cd "$HERE/../deps/crazyswarm2"
if git apply --check --reverse "$PATCH" 2>/dev/null; then
    echo "already applied"
else
    git apply "$PATCH"
    echo "applied"
fi
