#!/usr/bin/env bash
set -euo pipefail
REPO_ROOT="$(cd "$(dirname "$0")/.." && pwd)"
cd "$REPO_ROOT"

MODE="${1:-debug}"
OUT_DIR="build/$MODE"
mkdir -p "$OUT_DIR"

FLAGS=(-collection:hwcad=src -collection:polygon=../hw_polygon -collection:rune=../hw_odin_rune -vet -strict-style)
case "$MODE" in
  debug)   FLAGS+=(-debug) ;;
  release) FLAGS+=(-o:speed) ;;
  *) echo "usage: $0 [debug|release]" >&2; exit 2 ;;
esac

hw-odin check src/ir -no-entry-point "${FLAGS[@]}"
hw-odin check src/hwcb -no-entry-point "${FLAGS[@]}"
hw-odin check src/hwcad_text -no-entry-point "${FLAGS[@]}"
hw-odin check src/sketch2d -no-entry-point "${FLAGS[@]}"
hw-odin check src/mesh -no-entry-point "${FLAGS[@]}"
hw-odin check src/dfm -no-entry-point "${FLAGS[@]}"
hw-odin check src/step_p21 -no-entry-point "${FLAGS[@]}"
hw-odin check src/nurbs -no-entry-point "${FLAGS[@]}"
hw-odin check src/step_brep -no-entry-point "${FLAGS[@]}"
hw-odin check src/brep -no-entry-point "${FLAGS[@]}"
hw-odin check src/render -no-entry-point "${FLAGS[@]}"
hw-odin check src/mcp -no-entry-point "${FLAGS[@]}"
hw-odin check tools/corpus_check -vet -strict-style
hw-odin check tools/fetch_corpus -vet -strict-style
hw-odin check tools/dfm_bench -collection:hwcad=src -vet -strict-style
hw-odin check tools/dfm_bench_v2 -collection:hwcad=src -collection:polygon=../hw_polygon -vet -strict-style
hw-odin check tools/dfm_brep_bench -collection:hwcad=src -collection:polygon=../hw_polygon -vet -strict-style
hw-odin check tools/p21_sweep -collection:hwcad=src -vet -strict-style
hw-odin check tools/nurbs_sweep -collection:hwcad=src -vet -strict-style
hw-odin check tools/analytic_sweep -collection:hwcad=src -vet -strict-style
hw-odin check tools/curve_sweep -collection:hwcad=src -vet -strict-style
hw-odin check tools/step_tess_sweep -collection:hwcad=src -collection:polygon=../hw_polygon -vet -strict-style
hw-odin check tools/hw_cad -collection:hwcad=src -collection:polygon=../hw_polygon -vet -strict-style
hw-odin check tools/viewer -collection:hwcad=src -collection:polygon=../hw_polygon -collection:rune=../hw_odin_rune -vet -strict-style

echo "build check ok ($MODE)"
