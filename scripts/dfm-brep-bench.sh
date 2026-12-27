#!/usr/bin/env bash
set -euo pipefail
REPO_ROOT="$(cd "$(dirname "$0")/.." && pwd)"
cd "$REPO_ROOT"

mkdir -p build/release
hw-odin build tools/dfm_brep_bench -out:build/release/dfm_brep_bench \
  -collection:hwcad=src -collection:polygon=../hw_polygon -o:speed -vet -strict-style
exec ./build/release/dfm_brep_bench "$@"
