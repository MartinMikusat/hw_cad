# hw_cad — Test Suite & CAD Corpus

`hw_cad` validates parsing, B-rep kernels, fillets/shells, NURBS, tessellation, DFM, and assembly handling against a **multi-domain corpus** combining:
- Local first-party projects (`hw_printer`, `text-to-CAD`)
- Official standards suites (NIST MBE PMI AP203/AP242, `step242` EXPRESS fixtures)
- Kernel torture & differential oracle suites (`arris` NX ground-truth pairs, `cad-acid-tests`, `usd-brep` SMLib fixtures)
- Complex online real-world mechanical assemblies (radial aircraft engine, Honda B16A1 rotating assembly, 20:1 harmonic drive, centrifugal pump + cutaway, DN50 industrial valves, quadcopter, turbine wheel, IP65 sheet-metal enclosure, NEMA17 planetary gearbox)

Binaries stay out of git: external sources download into gitignored `references/`, and only [tests/corpus/manifest.json](../tests/corpus/manifest.json), [tools/fetch_corpus/main.odin](../tools/fetch_corpus/main.odin), and [tools/corpus_check/main.odin](../tools/corpus_check/main.odin) (wrapped by thin `scripts/*.sh` entrypoints) are committed.

## Quick Commands

```bash
./scripts/fetch-corpus.sh        # Download/clone all pinned external corpora (Odin, idempotent)
./scripts/corpus-check.sh        # Validate ISO-10303-21 integrity, schemas, entity counts & write index (Odin)
```

All `hw_cad` tooling and test harnesses are written in Odin (zero Python anywhere in the repository).

## Verified Corpus Inventory (`./scripts/corpus-check.sh`, 2026-12-27)

| Source | Kind | Tier | STEP | Valid | MB | Faces | B-Spline | Asm Occ. |
| --- | --- | --- | ---: | ---: | ---: | ---: | ---: | ---: |
| `nist-pmi` | external | `core` | 33 | 33 | 54.3 | 7,902 | 2,073 | 0 |
| `arris` | external | `oracle_brep` | 112 | 112 | 14.8 | 8,100 | 3,091 | 4 |
| `cad-acid-tests` | external | `oracle_brep` | 0* | — | — | — | — | — |
| `step242` | external | `smoke` | 6 | 6 | 10.3 | 744 | 36 | 0 |
| `hd20` | external | `core` | 9 | 9 | 11.4 | 5,339 | 12,141 | 0 |
| `radial-engine` | external | `core` | 1 | 1 | 13.4 | 3,421 | 927 | 201 |
| `mechanical-assemblies` | external | `core` | 13 | 13 | 16.6 | 3,847 | 4,032 | 174 |
| `honda-b16a1` | external | `core` | 10 | 10 | 8.0 | 2,439 | 1,896 | 50 |
| `sheetmetal-rpi4` | external | `smoke` | 3 | 3 | 1.4 | 468 | 176 | 54 |
| `planetary-nema17` | external | `mesh_dfm` | 0† | — | — | — | — | — |
| `usd-brep-testfiles` | external | `oracle_brep` | 0‡ | — | — | — | — | — |
| `text-to-cad-projects` | local | `core` | 40 | 40 | 105.4 | 20,911 | 46,495 | 4,789 |
| `hw-printer-drawings` | local | `smoke` | 4 | 4 | 0.6 | 152 | 176 | 1 |
| `hw-printer-fea` | local | `smoke` | 8 | 8 | 1.1 | 322 | 260 | 25 |
| `hw-printer-pcb` | local | `core` | 1 | 1 | 0.2 | 126 | 0 | 1 |
| `hw-printer-mini180` | local | `stress` | 351 | 351 | 277.5 | 60,231 | 92,181 | 5,055 |
| `hw-printer-refs` | local | `stress` | 18 | 18 | 466.7 | 147,836 | 99,352 | 10,146 |
| **Total** | | | **609** | **609** | **981.7** | **261,838** | **262,836** | **20,500** |

*Schemas: `AP214` (463), `AP242` (108), `AP203` (38). Invalid/truncated P21: **0**. Scan time: **2,889 ms** (vs ~27 s Python).*
*\*11 parametric torture-test specs + expected values/volumes. †5 STL/3MF planetary gearbox meshes. ‡530 SMLib `.smb`/`.smp`/`.pbp`/`.smc`/`.stl` fixtures.*

## Tiers

| Tier | Purpose | Examples |
| --- | --- | --- |
| `smoke` | Fast per-PR parser/DFM/tessellation checks | OrcaSlicer edge cases, `wall_cleat`, `flexure_end_mount`, `sheetmetal-rpi4`, `hd17-shear-pin`, `Ball_Valve_DN50`, `turbine-wheel`, `nist_ftc_06` |
| `core` | Full real-world mechanical parts & multi-part assemblies | `NIST-PMI` (33), `hd20` (9), `radial-engine`, `honda-b16a1` (10), `mechanical-assemblies` (13), `cr_box_assembly`, `dirigera_holder`, `marble_machine` (37), `rp2350b_controller` |
| `stress` | Large assembly throughput, RSS, and Metal instancing | Voron `V0.2R1` (171 MB), RatRig `V-Core 3.1 500` (69 MB) + Enclosure (68 MB), `mini180 revb` (52 MB), `mini.step` (13 MB) |
| `oracle_brep` | Differential kernel & blend/NURBS verification | `arris` (112 NX operand/result STEP pairs), `cad-acid-tests` (11 torture specs + expected volumes), `usd-brep` (530 SMLib fixtures) |
| `mesh_dfm` | Mesh I/O, BVH, collision, and DFM benchmarks | `planetary-nema17` STL/3MF gears & carrier, `hw_printer` STLs |

## Licensing Notes

- Permissive / public-domain corpora: `nist-pmi` (Public Domain), `usd-brep` (Apache-2.0), `cad-acid-tests` (Apache-2.0), `arris` (MIT OR Apache-2.0), `radial-engine` (MIT), `planetary-nema17` (MIT).
- Copyleft test-only data (never linked or copied into runtime code): `hd20` (CC-BY-SA-4.0), `step242` (MPL-2.0).
- `UNSPECIFIED-LOCAL-ONLY` (`mechanical-assemblies`, `honda-b16a1`, `sheetmetal-rpi4`): no license file upstream; downloaded strictly into gitignored `references/` for local testing and never redistributed.
