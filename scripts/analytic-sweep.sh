#!/usr/bin/env bash
set -euo pipefail
REPO_ROOT="$(cd "$(dirname "$0")/.." && pwd)"
cd "$REPO_ROOT"
BIN="build/release/analytic_sweep"
NEED_BUILD=0
[[ ! -x "$BIN" ]] && NEED_BUILD=1
if [[ "$NEED_BUILD" -eq 0 ]]; then
  for f in tools/analytic_sweep/*.odin src/step_brep/*.odin src/step_p21/*.odin src/nurbs/*.odin; do
    if [[ "$f" -nt "$BIN" ]]; then NEED_BUILD=1; break; fi
  done
fi
if [[ "$NEED_BUILD" -eq 1 ]]; then
  mkdir -p build/release
  hw-odin build tools/analytic_sweep -collection:hwcad=src -o:speed -vet -strict-style -out:"$BIN"
fi
exec "$BIN" "$@"
