#!/usr/bin/env bash
set -euo pipefail
REPO_ROOT="$(cd "$(dirname "$0")/.." && pwd)"
cd "$REPO_ROOT"
BIN="build/release/step_tess_sweep"
NEED_BUILD=0
[[ ! -x "$BIN" ]] && NEED_BUILD=1
if [[ "$NEED_BUILD" -eq 0 ]]; then
  for f in tools/step_tess_sweep/*.odin src/brep/*.odin src/step_brep/*.odin src/step_p21/*.odin src/nurbs/*.odin src/mesh/*.odin src/sketch2d/*.odin; do
    if [[ "$f" -nt "$BIN" ]]; then NEED_BUILD=1; break; fi
  done
fi
if [[ "$NEED_BUILD" -eq 1 ]]; then
  mkdir -p build/release
  hw-odin build tools/step_tess_sweep -collection:hwcad=src -collection:polygon=../hw_polygon -o:speed -vet -strict-style -out:"$BIN"
fi
exec "$BIN" "$@"
