#!/bin/bash
# Regenerates the SVGs next to the sources: ./render.sh (needs graphviz: `dot` and `neato`)
cd "$(dirname "$0")" || exit 1
neato -n -Tsvg overview.dot -o overview.svg
neato -n -Tsvg level.dot -o level.svg
for f in inputs safety sim; do dot -Tsvg "$f.dot" -o "$f.svg"; done
