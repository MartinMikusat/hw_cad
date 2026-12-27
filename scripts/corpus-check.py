#!/usr/bin/env python3
"""Validate and index the hw_cad STEP & CAD test corpus (offline test tooling).

Scans all external sources (under references/) and available local sibling repos listed in
tests/corpus/manifest.json. For every .step/.stp file:
  - Checks ISO-10303-21 header and END-ISO-10303-21; terminator
  - Extracts FILE_SCHEMA (AP203/AP214/AP242/other) and originating system
  - Counts key B-rep entity types (faces, shells, analytic surfaces, B-splines, assemblies)
Writes references/corpus/index.json and prints a concise summary table.
"""

from __future__ import annotations

import argparse
import json
import re
import sys
from collections import Counter
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parent.parent
MANIFEST_PATH = REPO_ROOT / "tests" / "corpus" / "manifest.json"
INDEX_OUT = REPO_ROOT / "references" / "corpus" / "index.json"

SCHEMA_RE = re.compile(r"FILE_SCHEMA\s*\(\s*\(\s*'([^']+)'", re.IGNORECASE)
ORIGIN_RE = re.compile(r"FILE_NAME\s*\([^;]*?'([^']*)'\s*,\s*'([^']*)'\s*\)\s*;", re.IGNORECASE | re.DOTALL)

ENTITY_PATTERNS = {
    "advanced_face": (b"ADVANCED_FACE(", b"ADVANCED_FACE ("),
    "closed_shell": (b"CLOSED_SHELL(", b"CLOSED_SHELL ("),
    "open_shell": (b"OPEN_SHELL(", b"OPEN_SHELL ("),
    "plane": (b"PLANE(", b"PLANE ("),
    "cylinder": (b"CYLINDRICAL_SURFACE(", b"CYLINDRICAL_SURFACE ("),
    "cone": (b"CONICAL_SURFACE(", b"CONICAL_SURFACE ("),
    "sphere": (b"SPHERICAL_SURFACE(", b"SPHERICAL_SURFACE ("),
    "torus": (b"TOROIDAL_SURFACE(", b"TOROIDAL_SURFACE ("),
    "bspline_surf": (b"B_SPLINE_SURFACE",),
    "bspline_curve": (b"B_SPLINE_CURVE",),
    "occurrence": (b"NEXT_ASSEMBLY_USAGE_OCCURRENCE",),
    "manifold_solid": (b"MANIFOLD_SOLID_BREP",),
}


def classify_schema(raw: str) -> str:
    u = raw.upper()
    if "AP242" in u or "MANAGED_MODEL_BASED_3D_ENGINEERING" in u:
        return "AP242"
    if "AUTOMOTIVE_DESIGN" in u or "AP214" in u:
        return "AP214"
    if "CONFIG_CONTROL_DESIGN" in u or "AP203" in u:
        return "AP203"
    return raw[:24] if raw else "UNKNOWN"


def inspect_step(path: Path) -> dict:
    size = path.stat().st_size
    with path.open("rb") as f:
        head = f.read(4096)
        if size > 4096:
            f.seek(max(0, size - 1024))
            tail = f.read(1024)
        else:
            tail = head

    has_header = b"ISO-10303-21;" in head
    has_end = b"END-ISO-10303-21;" in tail
    is_lfs = b"git-lfs" in head

    head_text = head.decode("latin-1", errors="replace")
    m_schema = SCHEMA_RE.search(head_text)
    schema = classify_schema(m_schema.group(1) if m_schema else "")

    # Count entities in streaming chunks for huge files (>50 MB) without loading all into RAM.
    counts = {k: 0 for k in ENTITY_PATTERNS}
    carry = b""
    chunk_size = 4 * 1024 * 1024
    with path.open("rb") as f:
        while True:
            buf = f.read(chunk_size)
            if not buf:
                break
            data = carry + buf
            # Leave small overlap so tokens spanning chunk boundaries are counted accurately.
            if len(buf) == chunk_size:
                scan = data[:-64]
                carry = data[-64:]
            else:
                scan = data
                carry = b""
            for k, pats in ENTITY_PATTERNS.items():
                counts[k] += sum(scan.count(p) for p in pats)

    return {
        "bytes": size,
        "valid_p21": has_header and has_end and not is_lfs,
        "has_header": has_header,
        "has_end": has_end,
        "is_lfs": is_lfs,
        "schema": schema,
        "counts": counts,
    }


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    parser.add_argument("--no-index", action="store_true", help="Do not write references/corpus/index.json")
    parser.add_argument("--max-mb", type=float, default=250.0, help="Skip entity scan above this size")
    args = parser.parse_args()

    manifest = json.loads(MANIFEST_PATH.read_text(encoding="utf-8"))
    sources = []
    for s in manifest["external_sources"]:
        sources.append(("external", s["id"], REPO_ROOT / s["dest"] / s.get("scan_subdir", ""), s["category"], s["tier"], s["license"], s.get("min_step_files", 0)))
    for s in manifest["local_sources"]:
        sources.append(("local", s["id"], (REPO_ROOT / s["path"]).resolve(), s["category"], s["tier"], "local", s.get("min_step_files", 0)))

    index_entries = []
    source_rows = []
    schema_totals: Counter[str] = Counter()
    invalid_files = []
    missing_required = []

    print(f"{'Source':<24} {'Kind':<8} {'Tier':<11} {'STEP':>5} {'Valid':>5} {'MB':>7} {'Faces':>8} {'BSpline':>8} {'AsmOcc':>7}")
    print("-" * 92)

    for kind, sid, root, category, tier, lic, min_steps in sources:
        if not root.exists():
            if kind == "external":
                missing_required.append(f"{sid}: missing {root}")
            source_rows.append((sid, kind, tier, 0, 0, 0.0, 0, 0, 0, "MISSING"))
            print(f"{sid:<24} {kind:<8} {tier:<11} {'MISS':>5} {'-':>5} {'-':>7} {'-':>8} {'-':>8} {'-':>7}")
            continue

        step_files = sorted(p for p in root.rglob("*") if p.is_file() and p.suffix.lower() in (".step", ".stp"))
        valid_count = 0
        total_bytes = 0
        total_faces = 0
        total_bspline = 0
        total_occ = 0

        for p in step_files:
            sz = p.stat().st_size
            total_bytes += sz
            if sz > args.max_mb * 1e6:
                continue
            info = inspect_step(p)
            if info["valid_p21"]:
                valid_count += 1
            else:
                invalid_files.append((sid, str(p), info["has_header"], info["has_end"], info["is_lfs"]))
            schema_totals[info["schema"]] += 1
            c = info["counts"]
            total_faces += c["advanced_face"]
            total_bspline += c["bspline_surf"] + c["bspline_curve"]
            total_occ += c["occurrence"]
            index_entries.append({
                "source": sid,
                "kind": kind,
                "category": category,
                "tier": tier,
                "license": lic,
                "path": str(p),
                **info,
            })

        if len(step_files) < min_steps:
            missing_required.append(f"{sid}: found {len(step_files)} STEP files, expected >= {min_steps}")

        source_rows.append((sid, kind, tier, len(step_files), valid_count, total_bytes / 1e6, total_faces, total_bspline, total_occ, "OK"))
        print(f"{sid:<24} {kind:<8} {tier:<11} {len(step_files):>5} {valid_count:>5} {total_bytes/1e6:>7.1f} {total_faces:>8} {total_bspline:>8} {total_occ:>7}")

    total_steps = sum(r[3] for r in source_rows)
    total_valid = sum(r[4] for r in source_rows)
    total_mb = sum(r[5] for r in source_rows)
    total_faces = sum(r[6] for r in source_rows)
    total_bspline = sum(r[7] for r in source_rows)
    total_occ = sum(r[8] for r in source_rows)
    print("-" * 92)
    print(f"{'TOTAL':<24} {'':<8} {'':<11} {total_steps:>5} {total_valid:>5} {total_mb:>7.1f} {total_faces:>8} {total_bspline:>8} {total_occ:>7}")
    print(f"\nSchemas: {dict(schema_totals.most_common())}")
    print(f"Invalid/truncated P21: {len(invalid_files)}")
    for bad in invalid_files[:10]:
        print("  INVALID:", bad)
    if missing_required:
        print(f"Missing/short sources: {len(missing_required)}")
        for msg in missing_required:
            print("  SHORT:", msg)

    if not args.no_index:
        INDEX_OUT.parent.mkdir(parents=True, exist_ok=True)
        INDEX_OUT.write_text(json.dumps({
            "schema_totals": dict(schema_totals),
            "total_step_files": total_steps,
            "total_valid_p21": total_valid,
            "total_mb": round(total_mb, 2),
            "total_faces": total_faces,
            "total_bspline_entities": total_bspline,
            "total_assembly_occurrences": total_occ,
            "entries": index_entries,
        }, indent=2), encoding="utf-8")
        print(f"Wrote {INDEX_OUT.relative_to(REPO_ROOT)}")

    return 1 if (invalid_files or missing_required) else 0


if __name__ == "__main__":
    raise SystemExit(main())
