# hw_cad

Apple Silicon–native parametric CAD engine, desktop Metal viewer, CLI, and stdio MCP server written in **pure Odin + Metal** (zero Python, zero Node.js, zero browser, zero required OCCT runtime).

## What Works Today

- **Parametric IR & Codecs:** flat arena-backed `Document` with deterministic 64-bit entity IDs, recursive-descent `$param` arithmetic expression evaluator (`+ - * / ()`), provenance records, `.hwcad` multi-feature DAG evaluator (`eval`), and checksummed `.hwcb` binary snapshots (`src/ir`, `src/hwcad_text`, `src/hwcb`).
- **2D Exact-Integer Geometry:** `hw_polygon` adapter for exact booleans, offsetting, `ir.Sketch` arc/Bezier discretization, hole-aware CDT triangulation, AutoCAD `AC1015` ASCII DXF export, and DXF 2D importer (`LINE` chaining, `CIRCLE`, `ARC`, `LWPOLYLINE` bulges, `$INSUNITS`) (`src/sketch2d`).
- **NURBS & Analytic B-Rep Kernel (`usd-brep`/SMLib Apache-2.0 port):** rational/non-rational basis & derivatives, exact rational conic/quadric/torus primitives, Boehm knot insertion, curve splitting, surface constructors (`extrude`, `ruled`, `revolve`, `coons`, A10.1 `skin`, A10.3 `gordon`), A9.1/A9.4/A9.7 fitting, analytic & NURBS SSI, arc-length quadrature, fundamental-form curvatures, Weingarten offsets, closest-point projection, and UV trim-loop classification (`src/nurbs`).
- **STEP AP203/AP214/AP242 I/O & BOM/PMI:** zero-copy streaming Part-21 parser (**14.3M entities / 981.7 MB in 2.95 s**), analytic/B-spline/`OFFSET_SURFACE`/`SURFACE_OF_LINEAR_EXTRUSION`/`SURFACE_OF_REVOLUTION` extraction, exporter-agnostic assembly instancing (SolidWorks + CATIA/OCCT), conformal UV-trimmed face-loop tessellation (**261,825/261,838 faces = 100.00% across 609 real STEP files, only 13 skipped, 602/609 at 0 skips** in 27.6 s), semantic AP242 GD&T/PMI extraction, RFC-4180 CSV/Markdown assembly BOM, and `FACETED_BREP` AP242 export (`src/step_p21`, `src/step_brep`, `src/brep`).
- **Solid, Sheet-Metal, Kinematics & Half-Edge Modeling:** half-edge B-rep topology kernel with Euler operators (`mvfs`/`mev`/`mef`), analytic primitives, `extrude`, `revolve`, `loft`, RMF `sweep`, hollow `shell`, winding-safe `mirror`, linear/circular `pattern`, ISO involute spur `gear`, GT2 timing-belt `pulley` (flanged/unflanged), ISO 68-1 threaded `shaft`, ISO 4017/4032/7089 fasteners, helical compression `spring`, bolt-circle/grid mounting plates, single-manifold rounded electronics `enclosure` with corner PCB standoffs, cylinder-plane fillet/chamfer collar, SMLib rational fillet/chamfer with `arris` NX fixture parity, chained f64 BSP CSG Booleans, K-factor sheet-metal brackets & `CUT`/`BEND` DXF flat patterns, kinematic FK/DLS-IK solvers, multi-link self-collision checker, URDF XML exporter, planar slicer, and FDM toolpath/G-code estimator (`src/brep`).
- **Mesh, SDF, Formats & DFM:** SoA `Tri_Mesh`, 32-byte flat BVH, dual-BVH SAT interference, STL/OBJ/GLB/3MF (incl. ZIP64 + DEFLATE) I/O, vertex welding & Euler `V-E+F` repair, BVH voxelizer/FDM support estimator, area-weighted LOD simplifier, exact BVH SDF/Hausdorff deviation, Marching Tetrahedra TPMS gyroid/SDF mesher, Gottschalk continuous-surface PCA OBB & 6-axis FDM auto-orientation, inertia tensor & material cost presets, CPU DFM (`203/203` real STLs, `exit 0`), and Apple Silicon Metal compute DFM (**0.06 ms** on `benchy.stl` 225k tris, **0.01 ms** on 1.3k-tri enclosure) (`src/mesh`, `src/dfm`).
- **Native Metal Viewer & Drawings:** live `CAMetalLayer` + headless `--png` viewer (`.stl`/`.obj`/`.3mf`/`.step`/`.stp`) with smooth crease-aware normals (`S`), wireframe (`W`), Swiss Grid Dark ground plane (`G`), screen-space right-drag pan, CAD view presets (`--view`, `F`/`B`/`T`/`L`/`I`), 7 material presets (`--material`, `M`), multi-part anodized colors (`--color-parts`, `P`), and live Z-section cutaway plane (`[`/`]`, `--clip-z`) (`tools/viewer`); plus 4-view orthographic hidden-line SVG drawings, ANSI-31 Swiss-Grid 2D cross-section SVGs, and Swiss-Grid Dark DFM scorecard SVGs (`src/render`).
- **CLI & MCP Server:** unified `hw_cad` CLI (`tools/hw_cad`) and pure-Odin stdio JSON-RPC 2.0 MCP server (`src/mcp`) exposing **48 JSON-validated tools**.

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
