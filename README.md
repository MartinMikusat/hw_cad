# hw_cad

Apple Silicon–native parametric CAD engine, desktop Metal viewer, CLI, and stdio MCP server written in **pure Odin + Metal** (zero Python, zero Node.js, zero browser, zero required OCCT runtime).

## What Works Today

- **Parametric IR & Codecs:** flat arena-backed `Document` with deterministic 64-bit entity IDs, RPN expression evaluator, provenance records, `.hwcad` text format, and checksummed `.hwcb` binary snapshots (`src/ir`, `src/hwcad_text`, `src/hwcb`).
- **2D Exact-Integer Geometry:** `hw_polygon` adapter for exact booleans, offsetting, `ir.Sketch` arc/Bezier discretization, hole-aware CDT triangulation, and AutoCAD `AC1015` ASCII DXF export (`src/sketch2d`).
- **NURBS & Analytic B-Rep Kernel (`usd-brep`/SMLib Apache-2.0 port):** rational/non-rational basis & derivatives, Boehm knot insertion, curve splitting, grid/adaptive tessellation, analytic & NURBS surface-surface intersections (SSI), arc-length quadrature/inversion, fundamental-form curvatures, Weingarten offsets, and closest-point projection (`src/nurbs`).
- **STEP AP203/AP214/AP242 I/O:** zero-copy streaming Part-21 parser (**14.3M entities / 981.7 MB in 2.95 s**), analytic/B-spline extraction, exporter-agnostic assembly placement instancing (SolidWorks + CATIA/OCCT), trimmed face-loop tessellation (**261,464/261,838 faces = 99.86% across 609 real STEP files**), and `FACETED_BREP` AP242 export (`src/step_p21`, `src/step_brep`, `src/brep/step_*.odin`).
- **Solid Modeling:** analytic primitives (`box`, `cylinder`, `cone`, `sphere`, `torus`), `extrude`, `revolve`, `loft`, RMF `sweep`, hollow `shell`, winding-safe `mirror`, linear/circular `pattern`, ISO involute spur `gear`, SMLib rational fillet/chamfer with exact `arris` NX fixture parity, and 3D f64 BSP CSG Booleans (`union`, `subtract`, `intersect`) (`src/brep`).
- **Mesh, Formats, Mass & DFM:** SoA `Tri_Mesh`, 32-byte flat BVH, dual-BVH SAT interference, STL/OBJ/GLB/3MF I/O, vertex welding & Euler `V-E+F` topology diagnostics, origin-shifted inertia tensor & material cost estimator, and 4-thread shared-thickness DFM (`printing`, `molding`, `cnc`, `sheet` — **34.3 ms median** across 203 real STLs) (`src/mesh`, `src/dfm`).
- **Native Metal Viewer & Drawings:** live `CAMetalLayer` + headless `--png` viewer with smooth crease-aware normals (`S`), wireframe (`W`), anti-aliased Swiss Grid Dark ground plane (`G`), right-drag pan, and live Z-section cutaway plane (`[`/`]`, `--clip-z`) (`tools/viewer`); plus 4-view orthographic hidden-line SVG engineering drawings (`src/render/drawing.odin`).
- **CLI & MCP Server:** unified `hw_cad` CLI (`tools/hw_cad`) and pure-Odin stdio JSON-RPC 2.0 MCP server (`src/mcp`) exposing 14 validated tools.

## Quick Commands

```bash
./scripts/build.sh debug          # Typecheck all packages & tools (-vet -strict-style)
./scripts/test.sh                 # Run full unit/integration test suite (tracking allocator)
./scripts/viewer.sh model.step    # Open native Metal 3D viewport (or pass --png out.png)
./scripts/hw-cad.sh --help        # Unified native CLI
./scripts/step-tess-sweep.sh      # 609-file STEP tessellation benchmark
./scripts/dfm-bench.sh            # 203-STL 1T vs 4T DFM benchmark
```

## License & Attribution

MIT (`LICENSE`). Selected NURBS/SSI/blend/offset concepts ported from `NVIDIA-Omniverse/usd-brep` (SMLib, tag `v2.0.0`, commit `f5aa90d`) under Apache-2.0 (`NOTICE`).
