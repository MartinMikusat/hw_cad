# hw_cad — Phase 0 Baselines (`text-to-cad` 0.11.24)

Measured **2026-12-27** on Apple Silicon macOS (10 cores, 32 GB RAM) using `/Users/martin/.cache/cad/base/58e23c68761883cc/bin/python` (CPython 3.14, `cad` 0.11.24, `build123d`, `OCP` 8.0).

## Measurement Caveats

- **Host load:** Background processes pushed load average from **84.4** (early runs: `dirigera_mount`, `hg8145x6_mount`, `dfm_bench`) down to **28.1** (`cr_box` and end of run). Treat absolute wall times as order-of-magnitude baselines until re-run on an idle host; **peak RSS**, **call counts**, and **relative `cProfile` shares** remain directly actionable.
- **Profiler overhead:** `profile=True` wraps Python calls with `cProfile` (`builtins=False`), inflating call-heavy Python overhead slightly while attributing native `OCP` C++ calls to their calling functions.
- **Lazy imports:** Bare `import cad; import build123d; import OCP` measured **0.6–1.4 ms / 20.0 MB RSS** only because `__init__.py` defers submodule loading. Actual dynamic loading (`_imp.create_dynamic` for **161** native extensions) executes during the build call itself.
- **Cache mode:** Model builds ran with `daemon=False` and an isolated temp `CAD_CACHE_DIR`/`CAD_STATE_DIR` (to avoid touching `~/.cache/cad`). Both runs reported `cache.used = False` (`"the engine keeps no cache to take it from"`), so "cold" vs "warm" reflect OS disk-cache warmth rather than memo replay.

## 1. Real Assembly Builds (`api.build_script(..., profile=True, daemon=False)`)

| Model | Run | Elapsed (s) | Peak RSS (MB) | Bodies | Memo misses | Queries run | `dis.py` self (s) | Import/marshal self (s) | Ser. self (s) | `OCP.*` top-20 self (s) |
| --- | --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| `dirigera_mount_assembly` | cold | 102.2 | 544.9 | 4 | 252 | 250 | 21.8 | 17.8 | 0.00 | 4.24 |
| `dirigera_mount_assembly` | warm | 47.3 | 498.2 | 4 | 252 | 250 | 11.4 | 7.14 | 0.00 | 4.04 |
| `hg8145x6_mount_assembly` | cold | 142.0 | 368.2 | 4 | 290 | 578 | 26.4 | 26.6 | 0.00 | 6.84 |
| `hg8145x6_mount_assembly` | warm | 116.1 | 489.0 | 4 | 290 | 578 | 17.0 | 39.8 | 0.00 | 1.33 |
| `standby_dock_assembly` | cold | 70.1 | 566.8 | 6 | 553 | 900 | 12.0 | 8.11 | 0.00 | 1.64 |
| `standby_dock_assembly` | warm | 22.1 | 576.3 | 6 | 553 | 900 | 2.13 | 4.92 | 0.00 | 0.35 |
| `cr_box_assembly` | cold | 22.6 | 954.4 | 16 | 1,265 | 2,184 | 2.27 | 2.18 | 3.42 | 0.72 |
| `cr_box_assembly` | warm | 25.7 | 951.6 | 16 | 1,265 | 2,184 | 3.13 | 3.74 | 2.13 | 0.72 |

Notes on top-20 self-time rows:
- **`cr_box_assembly` (cold, load ~28):** The #1 single function by self time is **`json.encoder.iterencode` (`2.20 s`, 384 calls)**, followed by `_imp.create_dynamic` (`1.90 s`, 161 calls), `dis._get_instructions_bytes` (`0.94 s` self / `2.52 s` cumulative, 243k calls), `binascii.b2a_base64` (`0.86 s`, 486 calls), `dis._unpack_opargs` (`0.62 s`, 486k calls), and **`dict.get` (`0.58 s`, 1.88M calls)**. No `OCP.*` geometry call reached the top 8 self-time functions.
- **`standby_dock_assembly` (cold):** `_imp.create_dynamic` (`7.38 s`, 161 calls), `dis._get_instructions_bytes` (`4.94 s` self / `13.3 s` cumulative, 226k calls), `memo.py:Build` (`1.37 s`, 122 calls), **`dict.get` (`1.26 s`, 1.53M calls)**, `OCP.TopExp.MapShapes_s` (`0.86 s`, 13.3k calls), `OCP.collections.FindKey` (`0.78 s`, 147k calls).
- **`dirigera_mount_assembly` (cold/warm):** `dis._get_instructions_bytes` cumulative is **23.5 s / 12.0 s** (~23% / 25% of total elapsed). `OCP.BRepAlgoAPI.Build` is **2.61 s / 1.75 s** (2.6% / 3.7%); `OCP.BRepBndLib.AddOptimal_s` is `2.29 s` warm.

## 2. DFM Benchmarks (`scripts/bench/dfm_bench.py`)

Ran on the 8 smallest STEP parts in `~/projects/text-to-CAD/projects/` (31 completed checks across 4 processes before stopping to reduce contention; 40 STEP files exist in total). Routed through the persistent `cad` daemon worker (~316 MB RSS).

### Summary (first 7 complete parts × 4 processes)

| Process | Parts | Median (s) | p95 (s) | Max (s) | Raised | Unmeasured |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| `cnc` | 7 | 3.33 | 27.8 | 27.8 | 0 | 0 |
| `sheet` | 7 | 0.745 | 5.07 | 5.07 | 0 | 1 |
| `molding` | 7 | 18.2 | 32.6 | 32.6 | 0 | 0 |
| `printing` | 7 | 8.25 | 18.0 | 18.0 | 0 | 0 |

### Per-part timings (all 31 completed checks)

| Part | Size (KB) | Faces | `cnc` (s) | `sheet` (s) | `molding` (s) | `printing` (s) |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| `precision_shaft_d05_l0100_chamfered.step` | 13.5 | 6 | 27.8* | 0.745 | 10.7 | 2.74 |
| `set_screw_m3_l0006_cup_point_simple.step` | 32.4 | 12 | 2.37 | 0.538 | 18.2 | 14.2 |
| `bearing_625_zz_shielded_simple.step` | 38.0 | 16 | 3.33 | 1.62 | 31.4 | 8.25 |
| `iso4762_socket_head_cap_screw_m5x20.step` | 38.6 | 15 | 2.60 | 0.386 | 11.7 | 1.86 |
| `shaft_collar_set_screw_bore_d05_simple.step` | 44.4 | 13 | 0.320 | 0.203 | 16.1 | 8.94 |
| `iso4762_socket_head_cap_screw_m3x12.step` | 57.4 | 16 | 7.31 | 1.90 | 31.6 | 18.0 |
| `punch_band_feeler_arm.step` | 86.9 | 22 | 6.43 | 5.07 | 32.6 | 7.14 |
| `iso4032_hex_nut_m5.step` | 89.1 | 23 | 4.14 | 1.92 | 23.9 | — |

*\*First `cnc` check likely includes one-time worker lazy-import warmup.*

Even on trivial 6–23 face mechanical parts (a chamfered shaft, M3/M5 screws, hex nut), **`molding` DFM takes 10.7–32.6 s** and **`printing` DFM takes 1.86–18.0 s**.

## 3. Ranked Structural Bottlenecks & `hw_cad` Remedies

| Rank | Bottleneck | Observed Cost | `hw_cad` Remedy |
| --- | --- | --- | --- |
| **1** | **Bytecode-disassembly memoization (`dis.py`)** | 10–25% of total elapsed (`226k–252k` `_get_instructions_bytes` calls per build) | Native IR canonical hashing over flat feature/RPN structs (zero bytecode introspection) |
| **2** | **Dynamic Python/C-extension startup (`_imp.create_dynamic`)** | 161 `.so` loads per process (`1.9–39.8 s`) + ~316–954 MB RSS | Single statically linked Odin + Metal binary (~10 ms launch, arena-bounded RSS) |
| **3** | **JSON + base64 document serialization** | Top #1 self-time on `cr_box` (`3.42 s` cold / `2.13 s` warm, 13.5% of total) | Flat binary `.hwcb` arena snapshot + zero-copy Metal unified memory |
| **4** | **Python/OCCT DFM checking on small parts** | 10.7–32.6 s (`molding`), 1.86–18.0 s (`printing`) for 6–23 face parts | SoA mesh + BVH + parallel CPU/Metal compute kernels for draft/overhang/wall/undercut |
| **5** | **Topology query churn & wrapper overhead** | `1.53M–1.88M` `dict.get` calls, `13.3k` `MapShapes_s`, `147k` `FindKey`, `2.18k` queries | Deterministic 64-bit `Entity_Id`s + explicit `Provenance_Entry` records in contiguous arrays |

## 4. Phase 1 Native `hw_cad` DFM Check (1T Odin, `-o:speed`, 2026-12-27)

Ran `./scripts/dfm-bench.sh` across **203 real STL parts** (`planetary-nema17`, `hw_printer` resources & AB fixtures — 12 to 225,706 triangles, **812 checks** in **31.5 s total**):

| Process | `hw_cad` 1T Median (ms) | p95 (ms) | Max (ms) | `text-to-cad` Baseline Median (s)* |
| --- | ---: | ---: | ---: | ---: |
| `cnc` | 38.4 | 109 | 240 | 3.33 |
| `sheet` | 23.4 | 69.1 | 147 | 0.745 |
| `molding` | 37.5 | 96.2 | 348 | 18.2 |
| `printing` | 22.8 | 59.9 | 174 | 8.25 |

*\*Apples-to-oranges note: `text-to-cad` ran full B-rep/OCCT rule checks on 6–23 face STEP parts; `hw_cad` Wave 2 ran mesh+BVH ray-cast DFM on real STLs (single-threaded, before Metal compute or shared thickness pass).*

Headline single-part timing (`benchy.stl`, 225,706 tris): load **70.5 ms**, BVH build **42.3 ms**, `printing` **55.6 ms**, `sheet` **49.4 ms**, `cnc` **68.2 ms**, `molding` **96.2 ms**.

### 4b. Wave D — Shared Wall-Thickness Pass & 4-Thread `dfm.check_all` (203 STLs)

| Check | Wave B (1T unshared) | Wave D (shared thickness) | p95 | Max | Speedup vs Wave B |
| --- | ---: | ---: | ---: | ---: | ---: |
| `thickness` (once) | — | 24.3 ms | 111.8 ms | 324.4 ms | shared across all 4 |
| `cnc` | 38.4 ms | 7.67 ms | 42.5 ms | 122.6 ms | 5.0× |
| `sheet` | 23.4 ms | 0.00 ms | 0.01 ms | 0.02 ms | >2,000× |
| `molding` | 37.5 ms | 7.76 ms | 49.2 ms | 137.1 ms | 4.8× |
| `printing` | 22.8 ms | 0.03 ms | 0.14 ms | 0.74 ms | 760× |
| **`all-1T` (`check_all`, 1 thread)** | ~122.1 ms sum | **44.2 ms** | 165.1 ms | 369.3 ms | 2.8× |
| **`all-4T` (`check_all`, 4 threads)** | ~122.1 ms sum | **34.3 ms** | **99.8 ms** | **234.9 ms** | **3.6×** |

Total 203-STL sweep wall time (incl. disk load, BVH build, unshared per-process timing, **plus** both `all-1T` and `all-4T` runs): **37.7 s**.

### 4c. Wave L — Apple Silicon Metal GPU Compute DFM (`benchy.stl`, 225,706 tris)

| Kernel | Triangles | Overhang | Zero-Draft | Bed Contact | GPU Compute | CPU Parity |
| --- | ---: | ---: | ---: | ---: | ---: | --- |
| `gpu_dfm_classify` (MSL threadgroup reduce) | 225,706 | 26,944 (560.3 mm²) | 8,904 | 2,580 (447.7 mm²) | **0.09 ms** | exact (`bed_area` 447.7 = 447.7 mm²) |

### 4d. 609-File Real STEP Tessellation Sweep (981.7 MB, 261,838 `ADVANCED_FACE`s)

| Milestone | Files OK / Empty / Err | Faces Tessellated | Skipped | Hit Rate | Triangles | Time (s) |
| --- | --- | ---: | ---: | ---: | ---: | ---: |
| Wave P–V (pole-lune sphere fix) | 606 / 3 / 0 | 261,543 / 261,838 | 295 | 99.89% | 16.26M | — |
| Wave 6 (`face_loops` closed B-spline) | 606 / 3 / 0 | 261,667 / 261,838 | 171 | 99.93% | 16.27M | — |
| Wave 9 (Newton endpoints) | 606 / 3 / 0 | 261,693 / 261,838 | 145 | 99.94% | 15.70M | — |
| Wave X + 10 (conformal B-spline + torus) | 606 / 3 / 0 | 261,753 / 261,838 | 85 | 99.97% | 15.97M | — |
| Wave 12 + 14 (`rect_clip` + meridian-slit) | 606 / 3 / 0 | 261,818 / 261,838 | 20 | 99.99% | 15.95M | 31.9 |
| **Wave AE (`OFFSET`/`EXTRUSION`/`REVOLUTION` + seam-slit cone)** | **606 / 3 / 0** | **261,825 / 261,838** | **13** | **100.00%** | **15.86M** | **27.6** |

602 of 609 files (98.9%) tessellate with zero skipped faces. The remaining 13 skipped faces are degenerate or mis-exported source geometry across 7 files (10 from the same broken KiCad SMD pin cylinder in 5 PCB STEPs, 2 planar slivers in `BTT E3 SKR MINI V3.0.step`, and 1 of 60,543 faces in `V0.2R1 Master Assembly v63.step`).

### 4e. Post-Wave-16 `dfm_bench` Re-Run (203 STLs, after `temp_allocator` race fix)

| Check | Median (ms) | p95 (ms) | Max (ms) |
| --- | ---: | ---: | ---: |
| `thickness` (shared) | 34.77 | 142.05 | 236.46 |
| `cnc` | 7.44 | 72.20 | 129.42 |
| `sheet` | 0.00 | 0.01 | 0.03 |
| `molding` | 7.80 | 63.80 | 145.35 |
| `printing` | 0.03 | 0.12 | 6.84 |
| `all-1T` | 40.97 | 155.64 | 296.58 |
| `all-4T` | 40.62 | 149.11 | 310.87 |

Note: total wall time **47.0 s**, `exit 0` (previously SIGSEGV due to concurrent `context.temp_allocator` passed to `dfm.check_all`). Absolute times reflect concurrent host load; compare `all-1T` vs `all-4T` on an idle host (load < 2.0).

### 4f. Post-Wave-26 Refresh (`fe00931`, `-o:speed`, incl. `FACETED_BREP` & peer Wave 3/5/6 speedups)

**203-STL `dfm_bench` (`6,838.5 ms` total — down from `37.7 s` Wave D / `47.0 s` Wave 16):**

| Check | Median (ms) | p95 (ms) | Max (ms) | vs Wave D |
| --- | ---: | ---: | ---: | ---: |
| `thickness` (shared) | 6.37 | 10.43 | 25.53 | 3.8× faster |
| `cnc` | 2.56 | 5.48 | 14.20 | 3.0× faster |
| `sheet` | 0.01 | 0.01 | 0.03 | — |
| `molding` | 2.46 | 5.36 | 19.31 | 3.2× faster |
| `printing` | 0.09 | 0.38 | 2.65 | — |
| **`all-1T`** | **8.85** | **15.97** | **28.23** | **5.0× faster** |
| **`all-4T`** | **2.97** | **6.16** | **13.40** | **11.5× faster** |

`benchy.stl` (225,706 tris): load `36.23 ms`, BVH `52.70 ms`, thickness `14.19 ms`, `cnc` `6.97 ms`, `molding` `7.73 ms`, `printing` `1.62 ms`, `sheet` `0.01 ms`.

**609-file real STEP tessellation sweep (`step_tess_sweep`):**

| Files OK / Empty / Err | Faces Tessellated | Skipped | Hit Rate | Triangles | Time (s) | Throughput |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| **607 / 2 / 0** | **261,829 / 261,842** | **13** | **100.00%** | **15,867,824** | **13.93** | **1.14M tris/s** |

Down from `27.6 s` (**2.0× faster**); `FACETED_BREP` fallback lifted OK files from `606` to `607` (`2` empty, `0` err). *(Measured under light concurrent background activity; re-run on idle host for final IQR intervals.)*

### 4g. Goal 3 Final Refresh (`e8da117`, `-o:speed`, trimmed B-rep + chamfered plates + corner-chamfer reverse + viewer WT badge)

- **Codebase:** **150,832 LOC** pure Odin (**0** Python), **963/963** tests passing across all 12 packages under `mem.Tracking_Allocator` (zero leaks), **65** JSON-validated MCP tools (incl. 9 analytic shapes in `cad_export_analytic_step` and corner-fillet + corner-chamfer recovery in `cad_reverse_brep_step`).
- **203-STL `dfm_bench` (`9,550.0 ms` total):** `all-1T` median **`10.71 ms`** (p95 `29.33 ms`, max `65.23 ms`), `all-4T` median **`3.41 ms`** (p95 `12.95 ms`, max `48.83 ms`), `thickness` median `6.84 ms`, `cnc` `2.69 ms`, `molding` `2.71 ms`, `printing` `0.10 ms`, `sheet` `0.01 ms`.
- **609-file `step_tess_sweep`:** `607 ok / 2 empty / 0 err`, **`261,827 / 261,842`** faces (`99.99%`, `15` skipped), **`13,380,107` tris** (`-15.6%` redundant cylinder tris vs `15.87M`), `20.37 s`. `brep_plate.step` (`--res 10`) open edges dropped **`108 -> 24` (`-77.8%`)**.
- **NEMA-17 rounded-plate round-trip:** `bolt-plate -> reverse -> eval -> diff` Hausdorff **`0.0455 mm`** (down from `1.24 mm`, `-96.3%`), RMS `0.0124 mm`, `vol_delta +0.158%`, `area_delta +0.044%`, `wt=true`.
- **Chamfered-plate `reverse-brep` round-trip:** `export-brep chamfered-plate 60 40 8 5 -> step-to-stl -> reverse-brep -> step-to-stl -> deviation` recovered `10/10` faces, `chamfer=5.00 mm`, **`max=0.0000 mm` / `rms=0.0000 mm` / `mean=0.0000 mm`** (`0.9 ms` / `1.1 ms`).
- **Lossless AP242 `ADVANCED_FACE` export round-trips (`step-to-stl`):** `box` (`6.5 KB`, 6/6, `wt=true`), `cylinder` (`3.0 KB`, 3/3, `wt=true`), `cone` (`2.5 KB`, 2/2, `wt=true`), `frustum` (`3.0 KB`, 3/3, `wt=true`), `torus` (`1.85 KB`, 1/1, `wt=true`), `rounded-plate` (54/54, `wt=true`), `chamfered-plate` (10/10, `wt=true`, `vol=7008.000`), `chamfered-plate-with-holes` (14/14, `wt=true`), `reverse-brep` NEMA-17 (59/59, `3.0 ms`), plus polynomial & rational `B_SPLINE_SURFACE_WITH_KNOTS` patches (0 skipped).

### 4h. Goal 4 Final Refresh (`93c8c22`, `-o:speed`, DFM v2 rule engine + 10+ mechanical AP242 primitives + 71 MCP tools)

- **Codebase:** **165,260 LOC** pure Odin (**0** Python), **1,084/1,084** tests passing across all 12 packages under `mem.Tracking_Allocator` (zero leaks), **71** JSON-validated MCP tools (added `cad_dfm_v2`, `cad_optimal_pull_axis`, `cad_export_mech_step`, `cad_tbrep_euler_check`, `cad_dfm_matrix`, `cad_dfm_v2_scorecard_svg`).
- **203-STL `dfm_bench` (`6,607.4 ms` total — all-time record):** `all-1T` median **`9.05 ms`** (p95 `14.81 ms`, max `30.09 ms`), `all-4T` median **`2.79 ms`** (p95 `5.11 ms`, max `10.36 ms`), `thickness` median `6.18 ms`, `cnc` `2.58 ms`, `molding` `2.48 ms`, `printing` `0.09 ms`, `sheet` `0.01 ms`.
- **39-part `text-to-CAD` real STEP `dfm_bench_v2` (`18,432.8 ms` total, `39/39` scanned, `0` skipped):**
  - `cnc`: median **`1.74 ms`**, p95 **`13.24 ms`**, max **`16.56 ms`** (down from `112.57 ms`, **6.8× faster**).
  - `molding`: median **`1.37 ms`**, p95 **`12.88 ms`**, max **`18.21 ms`** (down from `304.48 ms`, **16.7× faster**).
  - `sheet`: median **`0.00 ms`**, max **`0.01 ms`**; `printing`: median **`0.00 ms`**, max **`0.02 ms`**.
- **187-part corpus STEP `dfm_bench_v2` (`8,802.0 ms` total, `186/187` scanned, `1` empty NIST skip):** `cnc` median **`1.20 ms`** (max `14.72 ms`), `molding` median **`0.99 ms`** (max `13.11 ms`), `sheet` `0.00 ms`, `printing` `0.01 ms`.
- **609-file `step_tess_sweep`:** `607 ok / 2 empty / 0 err`, **`261,827 / 261,842`** faces (`99.99%`, `15` skipped), **`13,380,107` tris**, **`13.35 s`**.
- **New lossless AP242 mechanical `TBRep_Solid` primitives (all verified w/ `tbrep_euler_check` & Metal `--png` `[WT]`):** `tube`, `counterbore-plate`, `flange-bushing` (genus 1), `boss-plate`, `pocket-plate` (11F), `l-bracket` (8F), `u-channel` (10F), `tslot-plate` (14F), `stair-block` (10F), `dovetail-plate` (10F), `rib-plate` (10F), `rect-tube` (10F, genus 1), `hex-prism` (8F), `hex-standoff` (9F, genus 1), `stepped-shaft` (7F), `slotted-plate` (10F, genus 1), `c-channel` (14F), `angle-gusset` (5F).

### 4i. Goal 4 Phase 2 Final Refresh (`fee1c67`, `-o:speed`, exact B-rep DFM + hole L:D ratio + 609-STEP sweeper + 9 new AP242 solids + 73 MCP tools)

- **Codebase:** **173,882 LOC** pure Odin (**0** Python, `+23,050` LOC vs Goal 3), **1,121/1,121** tests passing across all 12 packages under `mem.Tracking_Allocator` (zero leaks, `+158` tests vs Goal 3), **73** live JSON-validated MCP tools (added `cad_brep_dfm`, `cad_brep_dfm_svg` in Phase 2).
- **609-file `dfm_brep_bench` (zero-tessellation-error exact analytic B-rep DFM, `3,337.7 ms` total w/ split half-cylinder L:D ratio!):**
  - `609/609` real STEP files scanned (`0` skipped, `981.7 MB`), **`261,836 / 261,838`** faces classified (**`99.999%`**: `plane=138,820`, `cyl=68,545`, `cone=12,247`, `sphere=3,979`, `torus=3,047`, `bspline=35,192`, `swept=6`).
  - `parse_ms` median **`0.43 ms`** (p95 `11.26 ms`, max `423.14 ms`); `analyze_ms` median **`0.05 ms`** (`50 µs`, p95 `2.12 ms`, max `183.37 ms`).
  - **`34,419` exact analytic holes** measured; `files_with_findings=497`, `files_failed=10` (all 10 verified genuine `0.0076–0.0471 mm` SMD/PCB/wire/fillet features); top codes: `molding.draft_zero` (`490`), `cnc.internal_corner_small` (`155`), `cnc.hole_depth_ratio` (`29` seam-slit & `>= 170°` split half-cylinder bores `> 4:1`), `cnc.hole_diameter_small` (`27`), `molding.cone_draft_low` (`16`), `molding.draft_min` (`15`), `cnc.hole_diameter` (`10`).
- **203-STL `dfm_bench` (`6,060.2 ms` total — all-time record):** `all-1T` median **`8.06 ms`** (p95 `13.84 ms`, max `24.72 ms`), `all-4T` median **`2.62 ms`** (p95 `4.88 ms`, max `10.45 ms`), `thickness` `5.72 ms`, `cnc` `2.45 ms`, `molding` `2.26 ms`, `printing` `0.08 ms`, `sheet` `0.01 ms`.
- **39-part `text-to-CAD` `dfm_bench_v2` (`19,434.7 ms`, `39/39`, `0` skipped):** `cnc` median **`1.60 ms`** (p95 `13.30 ms`, max `15.45 ms`), `molding` median **`1.22 ms`** (p95 `13.06 ms`, max `14.23 ms`), `sheet` `0.00 ms`, `printing` `0.00 ms`.
- **187-part corpus `dfm_bench_v2` (`6,964.1 ms`, `186/187`, `1` empty skip):** `cnc` median **`1.07 ms`** (max `14.32 ms`), `molding` median **`0.89 ms`** (max `12.48 ms`), `sheet` `0.00 ms`, `printing` `0.01 ms`.
- **609-file `step_tess_sweep`:** `607 ok / 2 empty / 0 err`, **`261,827 / 261,842`** faces (`99.99%`, `15` skipped), **`13,380,172` tris**, **`12.55 s`** (down from `13.35 s`).
- **Phase 2 new lossless AP242 `TBRep_Solid` primitives (verified w/ `tbrep_euler_check`, exact DFM parity matrix, & Metal PNG `[WT]`):** `multi-slot-plate` (genus N), `hollow-sphere` (closed spherical void; fixed Gauss divergence check for zero-flux closed shells), `bolt-circle-plate` (genus N or N+1), `mounting-plate` (genus 4 or 5), `pipe-flange` (genus N+1), `bolted-flange-hub` (genus N+1), `bearing-housing` (6F, genus 1), `flange-spool` (8F, genus 1), `u-clevis` (12F, horizontal coaxial bores, genus 2). Viewer STEP loader now falls back to `quant_inv=100.0` (`0.01 mm`) when `1000.0` hits a `10 nm` `f32` rounding cliff on irrational/concentric rims.

## 5. Next Verification Step (Idle-Host Re-run)

Once the host load drops below ~2.0, re-run an interleaved idle-host baseline for both `profile_phase0.py` and `dfm_bench.py` (including `wall_cleat.step`, `dirigera_holder.step`, and `cr_box_assembly.step`) to tighten wall-time confidence intervals (median ± IQR) for Phase 1 A/B comparisons.
