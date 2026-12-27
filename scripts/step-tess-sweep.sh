#!/usr/bin/env bash
set -euo pipefail
REPO_ROOT="$(cd "$(dirname "$0")/.." && pwd)"
mkdir -p "$REPO_ROOT/build/release"
BIN="$REPO_ROOT/build/release/step_tess_sweep"
hw-odin build "$REPO_ROOT/tools/step_tess_sweep" \
  -collection:hwcad="$REPO_ROOT/src" \
  -collection:polygon="$REPO_ROOT/../hw_polygon" \
  -o:speed -out:"$BIN"
exec "$BIN" "$@"
