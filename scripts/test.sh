#!/usr/bin/env bash
set -euo pipefail
REPO_ROOT="$(cd "$(dirname "$0")/.." && pwd)"
cd "$REPO_ROOT"

FLAGS=(-collection:hwcad=src -collection:polygon=../hw_polygon -collection:rune=../hw_odin_rune -vet -strict-style)

hw-odin test src/ir "${FLAGS[@]}"
hw-odin test src/hwcb "${FLAGS[@]}"
hw-odin test src/hwcad_text "${FLAGS[@]}"
hw-odin test src/sketch2d "${FLAGS[@]}"
hw-odin test src/mesh "${FLAGS[@]}"
hw-odin test src/dfm "${FLAGS[@]}"
hw-odin test src/step_p21 "${FLAGS[@]}"
hw-odin test src/nurbs "${FLAGS[@]}"
hw-odin test src/step_brep "${FLAGS[@]}"
hw-odin test src/brep "${FLAGS[@]}"
hw-odin test src/render "${FLAGS[@]}"
hw-odin test src/mcp "${FLAGS[@]}"

echo "all tests passed"
