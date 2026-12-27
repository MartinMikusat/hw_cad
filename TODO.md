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
- [ ] Extend `src/sketch2d` with `ir.Sketch` arc/spline discretization, DXF export, and triangulation.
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
- [ ] Extend `src/step_brep` to extract `B_SPLINE_CURVE_WITH_KNOTS`, trimmed face loops (`EDGE_CURVE`, `ORIENTED_EDGE`, `FACE_BOUND`), and assembly transforms across all 609 corpus files.
- [ ] Add `src/mcp/` native Odin stdio MCP server + live Metal/`hw_odin_rune` interactive viewport.
- [ ] Continue `references/usd-brep` port: curve-curve & surface-surface intersection (SSI), trimming, and fillets/chamfers validated against `arris` NX pairs.
