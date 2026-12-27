# hw_cad

An Apple Silicon–native parametric CAD engine, viewport, and MCP server written in Odin and Metal.

**Status:** Planning / pre-alpha. No runtime code has landed yet; start with [docs/plan.md](docs/plan.md) for the thesis, baseline measurements, prior-art survey, explicit non-goals, and phased plan.

## Why this exists

Existing code-CAD stacks wrap legacy 1990s C++ (`OCCT`) in heavy Python and browser/WebGL layers (`build123d`, Three.js, daemon pools). Newer rewrites target WASM/WebGPU, zero-`unsafe` portability, or cloud/CUDA stacks. None target a native Apple Silicon machine with explicit arena/SoA memory layouts, NEON/ARM64 kernels, direct Metal rendering, and zero browser or Python runtime.

`hw_cad` applies the same architecture and parity-testing playbook proven in `hw_printer` and `hw_polygon`.

## Key documents

- [docs/plan.md](docs/plan.md) — full architecture plan, scope, non-goals, prior art, and milestones
- [AGENTS.md](AGENTS.md) — engineering rules and toolchain conventions
- [TODO.md](TODO.md) — Phase 0 baseline checklist
- [LICENSE](LICENSE) — MIT License
