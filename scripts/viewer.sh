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

if [ ! -x "$BIN" ] || [ "$REPO_ROOT/tools/viewer/main.odin" -nt "$BIN" ] || [ "$METALLIB" -nt "$BIN" ]; then
  hw-odin build "$REPO_ROOT/tools/viewer" \
    -collection:hwcad="$REPO_ROOT/src" \
    -collection:polygon="$REPO_ROOT/../hw_polygon" \
    -collection:rune="$REPO_ROOT/../hw_odin_rune" \
    -o:speed -out:"$BIN"
fi
exec "$BIN" "$@"
