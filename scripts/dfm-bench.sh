#!/usr/bin/env bash
set -euo pipefail
REPO_ROOT="$(cd "$(dirname "$0")/.." && pwd)"
cd "$REPO_ROOT"
BIN="build/release/dfm_bench"
NEED_BUILD=0
[[ ! -x "$BIN" ]] && NEED_BUILD=1
if [[ "$NEED_BUILD" -eq 0 ]]; then
  for f in tools/dfm_bench/*.odin src/mesh/*.odin src/dfm/*.odin src/ir/*.odin; do
    if [[ "$f" -nt "$BIN" ]]; then NEED_BUILD=1; break; fi
  done
fi
if [[ "$NEED_BUILD" -eq 1 ]]; then
  mkdir -p build/release
  hw-odin build tools/dfm_bench -collection:hwcad=src -collection:polygon=../hw_polygon -o:speed -vet -strict-style -out:"$BIN"
fi
exec "$BIN" "$@"
