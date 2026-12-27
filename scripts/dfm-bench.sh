#!/usr/bin/env bash
set -euo pipefail
REPO_ROOT="$(cd "$(dirname "$0")/.." && pwd)"
cd "$REPO_ROOT"
exec hw-odin run tools/dfm_bench -collection:hwcad=src -collection:polygon=../hw_polygon -o:speed -- "$@"
