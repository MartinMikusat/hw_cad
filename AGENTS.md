# AGENTS.md — hw_cad

Native Odin + Metal parametric CAD engine, desktop viewer, and MCP server for Apple Silicon (macOS ARM64).

Read [docs/plan.md](docs/plan.md) before proposing architectural changes.

## Scope & Platform

- **Target:** Apple Silicon (macOS ARM64) first. Use Metal, unified memory, NEON/ARM64 kernels, and explicit arenas/SoA layouts directly. Do not add WASM, WebGPU, browser, or cross-platform abstraction layers.
- **Runtime:** Odin, Metal, minimal Objective-C (`AppKit`/`CAMetalLayer`), and optional ARM64 assembly for hot inner loops. Do not embed Python, Node.js, Electron, or Chromium in the shipped runtime.
- **Zero Python anywhere:** Do not write **any** Python in `hw_cad` — including small scripts, corpus tools, validators, benchmarks, and test harnesses. Write all project code and tooling in **Odin** (minimal POSIX `bash` only as thin build/run wrappers).
- **External solvers:** Keep specialized non-CAD engines (KiCad DRC/ERC, CalculiX, Netgen, MuJoCo, Blender) out-of-process behind clean optional adapters if/when needed. Do not rewrite them inside `hw_cad`.
- **Test oracle:** OpenCascade (`OCCT`) and `text-to-cad` are permitted strictly as offline differential test oracles and benchmark baselines, never as required runtime dependencies of native `hw_cad` features (except during temporary Phase 1 bridge work behind a narrow C shim if explicitly adopted).

## Reuse Before Rebuilding

Check sibling repos before writing new infrastructure:
- `../hw_polygon` — exact integer 2D polygon booleans, offsetting, Minkowski, triangulation, differential Clipper2 oracle.
- `../hw_odin_rune` — immediate-mode GPU UI, text, motion, and Metal platform layer.
- `../hw_printer/slicer` — `CAMetalLayer` viewport, Metal compute pipeline, mesh/repair/formats, worker pool, `.hwsdesign`-style graph evaluator, MCP server patterns, and A/B benchmarking scripts.

## Engineering Discipline

- **Memory:** Explicit allocators and arenas; zero hidden per-feature heap churn inside geometry hot loops.
- **Determinism & Provenance:** Every modeling op must produce deterministic entity IDs and explicit provenance records (created/modified/deleted topology) instead of fragile index assumptions.
- **Precision:** Keep tolerances, snap grids, and chordal-error limits configurable parameters rather than scattered magic constants.
- **Benchmarking:** Never act on single-run timings. Compare candidate vs baseline using interleaved pairs, discarded warmups, median ± IQR, 1T instructions retired, peak RSS, and bit-exact/geometric parity checks.
- **Errors:** Return typed, actionable errors naming the failing feature, entity/topology, and concrete fix—never silent corruption or bare numeric codes.
- **References:** Store cloned third-party reference repos (e.g. `usd-brep`, `OCCT`, test STEP files) under gitignored `references/`. Do not commit generated exports or scratch artifacts.
