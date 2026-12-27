#!/usr/bin/env bash
set -euo pipefail
REPO_ROOT="$(cd "$(dirname "$0")/.." && pwd)"
BIN="$REPO_ROOT/build/release/hw_cad"
mkdir -p "$REPO_ROOT/build/release"
if [ ! -x "$BIN" ]; then
  hw-odin build "$REPO_ROOT/tools/hw_cad" -collection:hwcad="$REPO_ROOT/src" -collection:polygon="$REPO_ROOT/../hw_polygon" -o:speed -out:"$BIN"
fi
exec "$BIN" "$@"
