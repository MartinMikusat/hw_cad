# hw_cad — Architecture & Execution Plan

Status: Draft v1 (2026-12-27)

## 1. Thesis & Goal

Build an Apple Silicon–native parametric CAD engine, desktop viewer, CLI, and MCP server in **Odin + Metal** that targets **10x–100x** improvements in startup, rebuild latency, memory footprint, and interactive rendering over current Python/browser/OCCT stacks.

The same playbook already delivered 10x–100x gains in `hw_printer` (replacing Klipper's Python host, Moonraker/Mainsail, and OrcaSlicer/Clipper2 with native Odin, NEON/ARM64 assembly, Metal compute kernels, and `hw_polygon`). Traditional "established" C++ CAD stacks carry the same class of 1990s OOP design, heap-allocation churn, single-threaded execution, and multi-layer wrapper overhead.

## 2. Baseline Measurements (`text-to-cad` 0.11.24, measured 2026-12-27)

Inspected directly on this machine against the local `text-to-cad` checkout and `~/.cache/cad/base/`.

### `text-to-cad` own source

Zero lines of native code (no C, C++, Rust, Go, Zig, Odin, Metal, or WASM) exist in the `text-to-cad` repository.

| Area | Language | Files | Raw LOC | Role |
| --- | --- | ---: | ---: | --- |
| `packages/cad/src/cad` | Python | 254 | 118k | Engine (`63k`), `build123d` layer (`19k`), internals (`17k`), tool wrappers (`16k`) |
| `packages/cad/src/cad_server` | Python | 143 | 41.2k | Daemon, CLI, viewer server, auto-update |
| `packages/cad/src/cad_mcp` + `cadgen` | Python | 7 | 1.2k | Stdio MCP transport and alias |
| `packages/core/src` (prod) | JS / TS | 155 | 35.1k | Three.js WebGL runtime and XBF scene code |
| `packages/ui/src` (prod) | JS / TS / JSX / TSX / CSS | 419 | 54.4k | Shared viewer UI |
| `apps/{api,web,mcp,docs}` | JS / TS / MJS / CSS | 185 | 19.1k | Host apps |
| **Total production** | **Python + Web** | **1,163** | **~269k** | *(+162k test LOC, 14k scripts, 152k sample models)* |

For scale, `hw_printer` is **1,299 files / 755k raw LOC** (`712k` non-blank) of Odin/Metal/ObjC/ASM/C—so `text-to-cad`'s entire application and viewer layer is roughly one-third the size of what we have already built natively.

### Installed runtime (`cad[build123d]`)

Total `site-packages`: **602 MB** — **336 MB (56%) native binaries** (`.so`/`.dylib`), **130 MB (22%) Python**, **135 MB (22%) data/assets** (`threejs_materials` = `90 MB`).

| Component | Native | Python | Notes |
| --- | ---: | ---: | --- |
| `OCP` (`cadquery-ocp-novtk` 8.0) | 234 MB | 0.0 MB | OpenCascade C++ B-rep kernel |
| `scipy` + `sklearn` + `numpy` | 64.5 MB | 45.9 MB | Numerics, KD-trees, connected components |
| `PIL` + `lib3mf` + `shapely` + `matplotlib` + `fontTools` + `ezdxf` | 33.7 MB | 19.9 MB | Raster, 3MF, GEOS 2D, PDF/DXF |
| `build123d` | 0.0 MB | 1.45 MB | Pure Python (`38.5k` LOC) wrapping `OCP` |
| `sympy` | 0.0 MB | 26.2 MB | Pure Python symbolic math |
| Optional: `kicode` (KiCad nightly) | 176 MB | 1.8 MB | Headless `kicad-cli` + KiPy (`312 MB` total) |
| Optional: `netgen` + `cad_ccx` | ~46.7 MB | — | 3D FEA mesher (`30.3 MB`) + CalculiX solver (`16.4 MB`) |
| Optional (manifest) | — | — | `mujoco-core`, `coacd`, `omega-core` (Go/Fidget/Manifold/OpenVDB), `bpy`, `rtree` |

### Approximate external kernel sizes (public estimates)

| Kernel / engine | Language | Approx. LOC |
| --- | --- | --- |
| OpenCascade (`OCCT`) | C++ | ~1.5M–2M |
| KiCad (full suite) | C++ | ~2M–3M |
| Netgen | C++ / Python | Hundreds of thousands |
| CalculiX (`ccx`) | C / Fortran | ~150k–300k+ |
| MuJoCo (core) | C / C++ | ~100k–200k |
| Three.js (incl. loaders/examples) | JS / TS | Hundreds of thousands |
| SolveSpace kernel (contrast) | C++ | <10k |

## 3. Prior Art Survey (Why This Is Not Duplicate Work)

We checked existing rewrites before starting:

| Project | Stack | Target / focus | Why it does not cover our goal |
| --- | --- | --- | --- |
| `NVIDIA-Omniverse/usd-brep` (SMLib) | C++ / Python, Apache 2.0 | OpenUSD NURBS B-rep kernel | Legacy C++ architecture; great algorithmic reference, not an Odin/Metal native CAD engine |
| `SolidCraft` / `solidcore` | Safe Rust (port of ~400k LOC SMLib subset) | Desktop + WASM parametric CAD with MCP | Targets safe Rust + WASM portability, not Apple Silicon NEON/Metal/arena control |
| `arris-labs/arris` | Pure Rust (`no unsafe`) | From-scratch B-rep kernel for code-CAD/AI, OCCT-tested | Prioritizes zero-`unsafe` and WASM determinism over SIMD/NEON/Metal performance |
| `muni-works/vcad` | Pure Rust + WASM | Modular B-rep crates + MCP (~450 KB WASM) | Browser/WASM-first target |
| `ricosjp/truck` | Pure Rust + WebGPU | Pure-Rust B-rep/NURBS + `ruststep` | WebGPU/portable focus, not native Apple Silicon |
| Zoo (formerly KittyCAD) | Custom (Rust/C++/GPU) | Cloud API + KCL language | Cloud/commercial/closed-core engine |
| `elalish/manifold` | C++ | Watertight manifold mesh booleans | Mesh-only (no exact NURBS/B-rep STEP) |
| `mkeeter/fidget` | Rust | Fast SDF/implicit evaluation | Implicit/SDF only (no exact B-rep/STEP) |
| `hannobraun/fornjot` | Pure Rust | Code-first B-rep CAD | **Archived June 19, 2026** (useful for lessons learned) |

**Conclusion:** Every active rewrite optimizes for **WASM/browser portability**, **zero-`unsafe` Rust**, or **cloud/CUDA stacks**. None target an **Apple Silicon–native, arena/SoA, Odin + NEON + Metal** CAD stack.

We avoid duplicating the hardest geometry math unnecessarily by using:
- **`usd-brep` / SMLib (Apache 2.0)** as a clean CPU algorithmic reference for NURBS, surface-surface intersection, trimming, and fillets (the same role Klipper/OrcaSlicer played for `hw_printer`).
- **`OCCT`** strictly as a **differential test oracle** (parity checks for volumes, bounds, face counts, normals, mass properties, and STEP round-trips), matching `orca-ab-audit.py` and `klippy` checks in `hw_printer`.

## 4. What We Are Doing

1. **Profile before rewriting (Phase 0):** Measure representative models from `~/projects/text-to-CAD/projects/` with `text-to-cad`'s built-in `profile=True` and `dfm_bench.py` to rank exact bottlenecks across startup, Python wrapper/memo/naming, mesh/DFM, viewer, and `OCCT` C++.
2. **Native Odin core & daemon:** Arena-backed feature graph / compact parametric IR, deterministic caching and memoization, explicit topological provenance records (created/modified/deleted entities—never fragile integer indices), wire format, CLI, and MCP server.
3. **Reuse proven sibling Odin/Metal infrastructure:**
   - `hw_polygon` for exact integer 2D booleans, offsetting, Minkowski, triangulation, and arrangement.
   - `hw_odin_rune` for immediate-mode GPU UI, typography, and Metal platform primitives.
   - `hw_printer/slicer` patterns and modules for `CAMetalLayer` viewport, Metal compute pipelines, mesh repair/formats (STL/3MF/GLB), worker pools, and A/B benchmarking harnesses.
4. **Native DFM, BVH, ray-casting, and tessellation:** SoA mesh buffers, parallel CPU + Metal compute kernels for undercut, wall-thickness, draft, overhang, interference, and clearance checks.
5. **Direct Metal viewport & offscreen snapshots:** Instant-launch native macOS rendering with unified memory and zero browser/Chromium/Three.js overhead.
6. **Incremental native B-rep/NURBS kernel:** Start with analytic primitives and surfaces (planes, cylinders, cones, spheres, tori), sketches, extrusions, revolves, and analytic booleans, then add general NURBS evaluation, surface-surface intersection, trimming, fillets/chamfers, shells/offsets, and STEP AP242 I/O—verified continuously against `OCCT` as the oracle.
7. **Deterministic benchmark & parity harness from day one:** Native Odin interleaved A/B runner (median ± IQR), 1T instructions retired, peak RSS, and geometric/STEP parity suites modeled on the methodology of `hw_printer/slicer/scripts/ab-bench.py` and `orca-ab-audit.py` (**zero Python** in `hw_cad` itself).

## 5. What We Are Not Doing (and Why)

| Non-goal | Why |
| --- | --- |
| **No WASM, WebGPU, or browser target** | Forces lowest-common-denominator memory/shader models and kills Apple Silicon unified-memory, NEON, and Metal advantages. |
| **No CUDA** | Does not run on Apple Silicon. |
| **No cross-platform abstraction tax up front** | Supporting Windows/Linux before macOS ARM64 hits peak quality slows iteration and waters down platform-native design. Keep core geometry/IR clean, but target macOS ARM64 directly. |
| **No Python, Node.js, Electron, or Chromium in the shipped runtime** | Reintroduces cold-start latency, GC/GIL overhead, duplicate buffers, and bloated distribution size. |
| **No full `build123d` Python API compatibility layer inside the kernel** | `build123d`'s API shape (`38.5k` Python LOC) leaks OCCT idioms and Python monkey-patches (`Vertex.__hash__`, constructor wrapping). Target a clean native IR first. |
| **No rewriting specialized external solvers in Phase 1–3** | KiCad (`2M–3M` LOC), CalculiX (`150k–300k+`), Netgen, MuJoCo (`100k–200k`), and Blender are already native, distinct domains. Keep them as optional out-of-process adapters if ever needed. |
| **No big-bang blind B-rep rewrite** | Writing general NURBS intersection and healing from scratch without an oracle or phased targets is how projects like Fornjot stall. Measure first, build incrementally, and verify every op against `OCCT`. |
| **No trading accuracy/determinism for benchmark theater** | Every speedup must pass geometric parity checks (bounds, volume, topology validity, watertightness, STEP round-trip) alongside 1T instruction and RSS counters. |

## 6. Phased Milestones

### Phase 0 — Baseline & Architecture Lock
- Profile 3+ real models (`~/projects/text-to-CAD/projects/`) with `profile=True` and run `dfm_bench.py`.
- Record baseline wall time, cold/warm startup, peak RSS, and `OCCT` vs Python vs viewer share in `docs/baselines.md`.
- Clone reference repos into gitignored `references/` (e.g., `usd-brep` for SMLib algorithmic study).
- Resolve open decisions below.
- **Exit gate:** Ranked bottleneck table and locked v0 IR spec.

### Phase 1 — Native Shell, Viewport, 2D & Mesh/DFM Pipeline
- Set up Odin build/test/dev/bench scripts (`build.sh`, `test.sh`, native Odin A/B harness).
- Stand up native daemon, CLI, MCP server, and `CAMetalLayer` + `hw_odin_rune` viewer.
- Wire `hw_polygon` for 2D profiles, booleans, offsets, DXF export, and triangulation.
- Implement native STL/3MF/GLB I/O, BVH, collision/interference, and parallel/Metal DFM checks.
- Optional temporary bridge: narrow C shim to `OCCT` strictly for STEP import and unported B-rep ops during migration.
- **Exit gate:** Instant-start native viewer + DFM/mesh/2D benchmarks beating `text-to-cad` by >= 10x with parity checks green.

### Phase 2 — Analytic B-rep Core & Differential Oracle
- Implement Odin arena/SoA B-rep data structures with deterministic IDs and provenance tracking.
- Implement analytic geometry (plane, cylinder, cone, sphere, torus, line, circle, ellipse), sketches, extrude, revolve, loft (basic), and analytic CSG booleans.
- Build an automated differential parity harness comparing volume, bbox, face/edge counts, normals, and signed-distance samples against `OCCT`.
- Implement fast native tessellation (CPU SIMD + Metal where profitable).
- **Exit gate:** Real mechanical brackets/enclosures/assemblies build end-to-end with zero `OCCT` runtime calls and pass parity checks.

### Phase 3 — NURBS, Fillets, Shells & STEP AP242
- Port/implement NURBS curves & surfaces, evaluation/derivatives (NEON), surface-surface intersection, curve projection, and trimming (referencing `usd-brep`/SMLib).
- Implement constant/variable fillets, chamfers, shell/offset, sweeps, and topology validation/healing.
- Implement native STEP AP242 reader/writer with assembly hierarchy, names, colors, and materials.
- **Exit gate:** Representative `text-to-CAD/projects/` models build natively without `OCCT` and round-trip STEP cleanly into external CAD tools (FreeCAD/OrcaSlicer/Fusion).

### Phase 4 — Authoring Ergonomics & AI/Agent Workflow
- Finalize the model-authoring UX (parametric tuning, live hot-reload, visual inspection refs/pick IDs, engineering snapshots, kinematics/joints).
- Tune MCP tools and compact error diagnostics for LLM authoring reliability.
- Retire any temporary `OCCT` bridge paths; keep `OCCT` strictly in offline test CI.

## 7. Decisions & Open Items

- **Repository license (decided):** **MIT** ([LICENSE](../LICENSE)). Keep `hw_cad` free of GPL dependencies so it remains permissively licensed.
- **Authoring front-end (decided):** **Pure native IR/DSL only (`.hwcad`)** — zero Python anywhere in the runtime or authoring workflow.
- **SMLib reference policy (decided):** **Direct port** from `NVIDIA-Omniverse/usd-brep` (Apache-2.0, cloned into gitignored `references/usd-brep` at `v2.0.0` / `f5aa90d`) with Apache-2.0 attribution recorded in [NOTICE](../NOTICE).
- **Temporary Phase 1 `OCCT` C shim (decided):** **Include an optional dev-only `OCCT` C shim** in Phase 1 for immediate STEP viewing while Phase 2 builds native analytic B-rep. Retire the shim once Phase 3 native STEP AP242 lands.
- **Test-case suite (planned):** Build a full differential test suite (primitives, booleans, fillets, shells, assemblies, DFM, STEP round-trips, and real-world mechanical parts) once active implementation starts.
