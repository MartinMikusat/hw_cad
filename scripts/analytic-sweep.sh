#!/usr/bin/env bash
set -euo pipefail
REPO_ROOT="$(cd "$(dirname "$0")/.." && pwd)"
cd "$REPO_ROOT"
exec hw-odin run tools/analytic_sweep -collection:hwcad=src -o:speed -- "$@"
