#!/usr/bin/env bash
set -euo pipefail
REPO_ROOT="$(cd "$(dirname "$0")/.." && pwd)"
cd "$REPO_ROOT"

mkdir -p build/release
hw-odin build tools/dfm_bench_v2 -out:build/release/dfm_bench_v2 \
  -collection:hwcad=src -collection:polygon=../hw_polygon -o:speed -vet -strict-style
exec ./build/release/dfm_bench_v2 "$@"
