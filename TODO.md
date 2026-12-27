# TODO — hw_cad

## Phase 0: Baseline & Decisions

- [ ] Profile 3+ real models in `~/projects/text-to-CAD/projects/` using `profile=True` and record startup, Python/wrapper, naming, mesh/DFM, viewer, and `OCCT` splits in `docs/baselines.md`.
- [ ] Run `dfm_bench.py` from `text-to-cad` on representative STEP parts and record median/p95/max times in `docs/baselines.md`.
- [x] Confirm repo license (`MIT`) and add `LICENSE` file.
- [ ] Build a full differential test-case suite (primitives, booleans, fillets, shells, assemblies, DFM, STEP round-trips) once active implementation starts.
- [ ] Confirm authoring front-end choice (native IR/DSL vs optional thin Python-to-IR compiler).
- [ ] Confirm SMLib (`NVIDIA-Omniverse/usd-brep`) reference vs direct-port policy and clone into gitignored `references/` if approved.
- [ ] Confirm whether Phase 1 uses a temporary dev-only `OCCT` C shim for STEP viewing while Phase 2 builds native analytic B-rep.
- [ ] Draft v0 parametric IR and topology provenance schema in `docs/ir.md`.

## Acceptance check for Phase 0

`docs/baselines.md` contains reproducible benchmark tables (interleaved runs, median ± IQR, peak RSS), all open decisions in `docs/plan.md` are resolved, and `docs/ir.md` defines deterministic entity IDs and provenance records.
