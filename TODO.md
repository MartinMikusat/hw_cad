# TODO — hw_cad

## Phase 0: Baseline & Decisions (Complete — idle-host re-run queued)

- [x] Profile 3+ real models in `~/projects/text-to-CAD/projects/` using `profile=True` and record startup, Python/wrapper, naming, mesh/DFM, viewer, and `OCCT` splits in `docs/baselines.md`.
- [x] Run `dfm_bench.py` from `text-to-cad` on representative STEP parts (first 8 parts, 31 checks) and record median/p95/max times in `docs/baselines.md`.
- [x] Confirm repo license (`MIT`) and add `LICENSE` file.
- [x] Confirm authoring front-end choice: pure native IR/DSL (`.hwcad`), zero Python.
- [x] Confirm SMLib (`NVIDIA-Omniverse/usd-brep`) policy: direct port with Apache-2.0 `NOTICE`; cloned `v2.0.0` (`f5aa90d`) into gitignored `references/usd-brep`.
- [x] Confirm temporary Phase 1 dev-only `OCCT` C shim for STEP viewing while Phase 2 builds native analytic B-rep.
- [x] Draft v0 parametric IR and topology provenance schema in `docs/ir.md`.
- [ ] Re-run `docs/baselines.md` timing tables on an idle host (load < 2.0), including `wall_cleat.step`, `dirigera_holder.step`, and `cr_box_assembly.step`, to tighten median ± IQR wall-time baselines.

## Phase 1: Native Shell, Viewport, 2D & Mesh/DFM Pipeline

- [x] Set up Odin project layout (`src/`, `scripts/build.sh`, `scripts/test.sh`, `ols.json`, `.hw-tests.json`).
- [x] Implement core IR types, arena storage, deterministic `Entity_Id` hashing, provenance table, and typed `Eval_Error` (`src/ir`, `docs/ir.md`).
- [x] Implement `.hwcad` text parser/formatter (`src/hwcad_text`) and `.hwcb` flat binary snapshot round-trip with checksum verification (`src/hwcb`).
- [x] Wire `hw_polygon` for exact integer 2D booleans and offsetting (`src/sketch2d`).
- [x] Extend `src/sketch2d` with `ir.Sketch` arc/spline discretization, DXF export (`AC1015`, `$INSUNITS=4` mm, `LWPOLYLINE`), and hole-aware loop triangulation (`src/sketch2d/discretize.odin`).
- [x] Implement native SoA mesh, binary/ASCII STL I/O, watertightness check, 32-byte flat BVH (`src/mesh`), geometry-based DFM checks for `printing`/`molding`/`cnc`/`sheet` (`src/dfm`), and pure-Odin `tools/dfm_bench` (`scripts/dfm-bench.sh`). First 1T run across 203 real STLs (812 checks, up to 225k tris): median `molding` 37.5 ms, `printing` 22.8 ms, `cnc` 38.4 ms, `sheet` 23.4 ms.
- [ ] Extend `src/mesh` + `src/dfm` with 3MF/GLB I/O, shared multi-process thickness pass, interference broad-phase/narrow-phase, and Metal compute kernels + full OCCT rule parity.
- [ ] Stand up native CLI, daemon/MCP server, and `CAMetalLayer` + `hw_odin_rune` viewer.
- [ ] Add optional dev-only `OCCT` C shim behind a build flag for immediate STEP viewing.
- [x] Set up multi-domain CAD test corpus (`tests/corpus/manifest.json`, `tools/fetch_corpus`, `tools/corpus_check`, `scripts/fetch-corpus.sh`, `scripts/corpus-check.sh`, `docs/test-suite.md`) — 100% Odin (zero Python), 609 validated STEP files (981.7 MB) + 530 SMLib fixtures + 11 torture specs + 5 planetary-gearbox meshes.
- [x] Implement zero-copy STEP Part-21 entity-graph parser (`src/step_p21`) + `tools/p21_sweep` (`scripts/p21-sweep.sh`). Swept all **609/609 corpus files** (981.7 MB, **14,337,427 entities**, **533,590 complex**) in **2.95 s (332.4 MB/s)** with 0 failures; slowest file `V0.2R1 Master Assembly v63.step` (171 MB) in 384.8 ms.
- [x] Start direct `references/usd-brep` (SMLib, Apache-2.0) port in Odin: `src/nurbs` (`NL_BasisBasic.cpp` `find_span`, `basis_eval`, `basis_derivs`, rational curve/surface evaluation, derivatives, normals, Newton inversion, `[B405]` degenerate knot guard).
- [x] Build initial semantic STEP B-rep/NURBS surface extractor (`src/step_brep`): extracts length scale, topology/analytic/B-spline summaries, and standalone/complex/rational `B_SPLINE_SURFACE_WITH_KNOTS`; verified end-to-end on 11 real surfaces (`arris` NX bicubic, `NIST` AP242 rational, `hd17` harmonic-drive rational).
- [x] Continue `references/usd-brep` port: Boehm homogeneous knot insertion, `curve_split`, convex-hull bounds (`src/nurbs/knot_ops.odin`), and grid/adaptive tessellation (`src/nurbs/tessellate.odin`).
- [x] Full-corpus STEP NURBS torture sweep (`tools/nurbs_sweep`, `scripts/nurbs-sweep.sh`): scanned 609 files (113 with B-spline surfaces), **35,224/35,224 surfaces extracted OK (0 fail)**, **317,016/317,016 evaluations OK (0 fail, 0 NaN/Inf)** in **6.67 s**.
- [x] Add analytic STEP surface/curve extractor (`src/step_brep/analytic.odin`), analytic B-rep solid primitives with watertight tessellation & provenance (`src/brep`), exact dual-BVH SAT interference (`src/mesh/interference.odin`), headless BVH ray-cast PNG snapshot renderer (`src/render`), and unified native CLI (`tools/hw_cad`, `scripts/hw-cad.sh`).
- [x] Full-corpus STEP analytic sweep (`tools/analytic_sweep`, `scripts/analytic-sweep.sh`): **227,456/227,456 analytic surfaces OK** (plane, cyl, cone, sphere, torus; 0 fail, 0 eval-fail, 0 NaN) and **928,296/928,296 analytic curves OK** (line, circle, ellipse incl. 2D UV pcurves; 0 fail, 0 NaN) in **16.0 s**.
- [x] Add B-spline curve extractor, `ADVANCED_FACE`/`FACE_BOUND`/`VERTEX_LOOP` topology resolver, `NEXT_ASSEMBLY_USAGE_OCCURRENCE` extractor (`src/step_brep/curves.odin`), smooth crease-aware vertex normals & Wavefront `.obj` export (`src/mesh/obj_export.odin`), and pure-Odin stdio MCP server (`src/mcp/`, integer JSON-RPC IDs verified).
- [x] Sweep all 609 corpus files for `B_SPLINE_CURVE_WITH_KNOTS` & `ADVANCED_FACE` topology (`tools/curve_sweep`, `scripts/curve-sweep.sh`): **180,340/180,340 B-spline curves OK (0 fail, incl. 2D UV pcurves)**, **541,020/541,020 evals OK (0 non-finite)**, **261,838/261,838 faces OK (296,397 bounds, 1,346,971 edges)**, **20,500 assembly occurrences** in **5.96 s**.
- [x] Add `extrude` & `revolve` solid builders (`src/brep/features.odin`) using `hw_polygon` triangulation/profiles (exact hole extrusion, cone poles, sector caps, provenance).
- [x] Add live Apple Silicon Metal + `hw_odin_rune` interactive 3D viewport (`tools/viewer/`, `scripts/viewer.sh`) with headless `--png` capture and `.stl`/`.step` loading.
- [x] Add parallel shared-thickness `dfm.check_all` (`src/dfm/parallel.odin`, 4-thread race-free).
- [x] Continue `references/usd-brep` port: analytic & NURBS surface-surface intersections (`src/nurbs/ssi.odin` — line/plane, plane/plane, plane/sphere, plane/cylinder, ray/sphere, ray/cylinder, ray/cone, perp cyl-cyl, surface-plane marching squares, curve-plane bisection/Newton, NURBS Newton-corrector tangent-predictor marching SSI).
- [x] Add native trimmed STEP face-loop tessellator (`src/step_brep/face_loops.odin`, `src/brep/step_mesh.odin`) + exporter-agnostic STEP assembly instancer (`src/brep/step_assembly.odin` supporting both SolidWorks and CATIA/OCCT `RR`/`IDT` conventions via `NAUO` + `SHAPE_DEFINITION_REPRESENTATION`). Verified on Metal: `nist_ctc_05` **209/209 faces (0 skipped)**, `Honda B16A1` **45 instances / 1,533/1,533 unique faces (0 skipped) / 287k tris in 490 ms**, `Radial Engine.STEP` **246 instances / 3,409/3,421 unique faces / 981k tris in 524 ms**.
- [x] Add smooth crease-aware normals (`S`/`--smooth`), wireframe mode (`W`/`--wire`), right-drag pan, and automatic `src/` rebuild check to `tools/viewer/` + `scripts/viewer.sh`.
- [x] Add DFM v1 geometry checks (`src/dfm/dfm_v1.odin` — sharp concave CNC corners, sheet bend & opposing-face thickness, bed contact area, overhang area ratio, aspect ratio) and 1T vs 4T `dfm.check_all` benchmark in `tools/dfm_bench` (`all-4T` median **34.3 ms**, p95 **99.8 ms**, recorded in `docs/baselines.md`).
- [x] Expand stdio MCP server (`src/mcp/`) to 8 tools: added `cad_batch_dfm`, `cad_nurbs_info`, `cad_assembly_tree`.
- [x] Add SMLib-inspired rational quadratic fillet surface, bilinear chamfer bevel, analytic `box-all-edges-fillet` & chamfer solids/meshes, signed distance, and exact `arris` NX fixture parity (`src/brep/blend.odin` — 24V/48E/26F, vol `7.80469611112753`, area `21.89451271946677`, all 8 probe points match).
- [x] Full-corpus 609-file native STEP tessellation sweep (`tools/step_tess_sweep`, `scripts/step-tess-sweep.sh`): **606/609 OK (0 err)**, **261,594/261,838 faces tessellated (99.91%, 244 skipped)** after `VERTEX_LOOP` cone/sphere apex and 2-loop full-turn cylinder/cone/sphere bridge fixes (`nist_ctc_02` 164→0 skips!), **16.19M tris in 27.35 s**.
- [x] Add end-to-end `ir.Document` evaluator (`src/brep/eval_doc.odin`) and `hw_cad` CLI v2 subcommands (`step-to-stl`, `batch-dfm`, `nurbs-info`, `asm-tree`, `eval`).
- [x] Add 3D f64 BSP CSG Boolean kernel (`src/brep/csg.odin` — `Union`, `Subtract`, `Intersect`, T-junction boundary sewing, provenance; exact overlapping boxes, box-minus-cylinder through-hole, disjoint cases verified watertight & leak-free).
- [x] Add pure-Odin ISO 10303-21 STEP AP242 `FACETED_BREP` writer (`src/brep/step_export.odin`) + `hw_cad export-step` / `hw_cad eval --step`, verified round-trip through `src/step_p21` (`AP242`, deduplicated `VERTEX_POINT`/`PLANE`, exact `POLY_LOOP` count).
- [x] Add Swiss Grid Dark anti-aliased fading ground plane grid with X/Y datum axes to Metal viewer (`tools/viewer/shaders.metal`, `G`/`--no-grid`).
- [x] Wire `Fillet` and `Chamfer` box solid builders into `src/brep/eval_doc.odin`.
- [x] Continue `references/usd-brep` port: NURBS differential geometry, composite Gauss-Legendre arc length & inversion, curvature, exact 2nd partial derivatives, fundamental forms (Gaussian/mean/principal), and planar/Weingarten offsets (`src/nurbs/offset.odin`).
- [x] Add Wavefront ASCII `.obj` importer (`src/mesh/obj_import.odin` — `v`, `v/vt`, `v//vn`, `v/vt/vn`, negative indices, n-gon fan triangulation, round-trip verified) and wire `.obj` into `tools/viewer` and `hw_cad info`.
- [x] Wire `hw_cad csg` CLI and expand stdio MCP server (`src/mcp/`) to 10 JSON-validated tools (`cad_csg`, `cad_export_step`).
- [x] Add watertight 3D Loft and Rotation-Minimizing-Frame (RMF) Sweep solid builders with closed-path twist correction (`src/brep/sweep_loft.odin` — square-to-circle loft, torus sweep, S-curve sweep verified watertight).
- [x] Add hollow-shell solid builders (`src/brep/shell.odin` — open-top/closed box shells + `acid-1` half-torus inward shell).
- [x] Add mesh vertex welding, Union-Find connected components, Euler `V-E+F` topology diagnostics, and outward-winding repair (`src/mesh/repair.odin`) + `hw_cad repair` CLI.
- [x] Fix bowtie bug in trimmed STEP `B_SPLINE_CURVE_WITH_KNOTS` edge sampling (`src/step_brep/face_loops.odin`: closest-parameter inversion on `[u0, u1]`); re-swept all 609 files: **606/609 OK (0 err)**, **261,464/261,838 faces (99.86%, 374 genuine sliver skips)** in 31.8 s.
- [x] Add 3D transforms, winding-safe mirror, linear/circular patterns, and parametric ISO involute spur gear builder (`src/brep/patterns.odin`) + `hw_cad gear` CLI.
- [x] Add pure-Odin glTF 2.0 Binary (`.glb`) exporter (`src/mesh/glb_export.odin` — validated JSON chunk, aligned BIN bufferViews, PBR material, smooth/flat normals) + `hw_cad export-glb` CLI.
- [x] Add 4-view third-angle orthographic hidden-line SVG engineering drawing generator (`src/render/drawing.odin` — FRONT/TOP/RIGHT/ISO, BVH occlusion dashed hidden lines, bounding dimensions, Swiss-grid title block) + `hw_cad drawing` CLI.
- [x] Add origin-shifted Mirtich/Eberly 3D inertia tensor, center of mass, and material mass/cost estimator (`src/mesh/mass_props.odin` — 8 engineering presets) + `hw_cad mass` CLI.
- [x] Add live interactive Metal Z-section cutaway plane (`[`/`]`, `--clip-z FRAC`) with amber cut-edge highlight to `tools/viewer/`.
- [x] Continue `references/usd-brep` port: allocation-free NURBS closest-point projection, curve-curve minimum distance, and point-on-curve/surface classification (`src/nurbs/project.odin`).
- [x] Add pure-Odin 3MF (`.3mf`) uncompressed ZIP-store archive exporter with CRC-32 (`src/mesh/threemf_export.odin`, verified with `unzip -t`) + `hw_cad export-3mf` CLI.
- [x] Expand stdio MCP server (`src/mcp/`) to 14 JSON-validated tools (`cad_mass`, `cad_repair`, `cad_drawing`, `cad_gear`) and refresh `README.md`.
- [x] Implement Apple Silicon Metal GPU compute DFM classifier (`src/dfm/metal_gpu.odin` — runtime inline MSL, unified-memory zero-repack SoA upload, threadgroup reduction + `f64` sum; **`0.09 ms` on `benchy.stl` 225k tris**, exact CPU parity) + `hw_cad batch-dfm --gpu`.
- [x] Upgrade `src/brep/eval_doc.odin` into a full multi-feature DAG evaluator (`Box`/`Cylinder`/`Cone`/`Sphere`/`Torus`/`Fillet`/`Chamfer`/`Shell`/CSG Booleans/`Linear_Pattern`/`Circular_Pattern`/`Mirror`) and extend `hw_cad eval` to emit all 7 formats (`.stl`, `.obj`, `.glb`, `.3mf`, `.step`, `.svg`, `.hwcb`).
- [x] Add multi-fixture `arris` NX & `acid-1` differential parity suite (`src/brep/arris_parity_test.odin` — inertia tensor, operand STEP sweep, genus-1 torus shell Euler χ=0).
- [ ] Continue `references/usd-brep` port: general trimmed NURBS surface-surface intersection & B-rep boolean parity against `acid-1` to `acid-10` / `arris` blend operand pairs.
- [ ] Close remaining 244/261,838 (0.09%) STEP tessellation skips (starting with `hd17-output-preloader.step` 30 cylinder faces) and add true curved-face boundary loop clipping for zero-gap rendering.
