#!/usr/bin/env bash
set -euo pipefail
REPO_ROOT="$(cd "$(dirname "$0")/.." && pwd)"
mkdir -p "$REPO_ROOT/build/release"
METALLIB="$REPO_ROOT/build/viewer.metallib"
BIN="$REPO_ROOT/build/release/hw_cad_viewer"

if [ ! -f "$METALLIB" ] || [ "$REPO_ROOT/tools/viewer/shaders.metal" -nt "$METALLIB" ]; then
  AIR="$REPO_ROOT/build/viewer.air"
  xcrun -sdk macosx metal -c "$REPO_ROOT/tools/viewer/shaders.metal" -o "$AIR"
  xcrun -sdk macosx metallib "$AIR" -o "$METALLIB"
fi

NEEDS_BUILD=0
if [ ! -x "$BIN" ] || [ "$METALLIB" -nt "$BIN" ] || [ "$REPO_ROOT/tools/viewer/main.odin" -nt "$BIN" ]; then
  NEEDS_BUILD=1
elif [ -n "$(find "$REPO_ROOT/src" -name '*.odin' -newer "$BIN" -print -quit 2>/dev/null)" ]; then
  NEEDS_BUILD=1
fi
if [ "$NEEDS_BUILD" -eq 1 ]; then
  hw-odin build "$REPO_ROOT/tools/viewer" \
    -collection:hwcad="$REPO_ROOT/src" \
    -collection:polygon="$REPO_ROOT/../hw_polygon" \
    -collection:rune="$REPO_ROOT/../hw_odin_rune" \
    -o:speed -out:"$BIN"
fi
exec "$BIN" "$@"
