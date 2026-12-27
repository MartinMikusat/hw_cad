# hw_cad — Parametric IR & Topology Provenance Schema (v0 Draft)

Status: Draft v0 (2026-12-27)

## 1. Design Principles

1. **Arena/SoA first:** Every document stores parameters, sketches, features, topology tables, and provenance records in flat contiguous arrays backed by explicit arenas. Feature evaluation never performs hidden per-entity heap allocations.
2. **Zero fragile indices:** User/agent-facing selectors and cross-feature references address **deterministic 64-bit `Entity_Id`s** derived from feature provenance—never raw array indices or post-boolean face order.
3. **Explicit precision & units:** Lengths are stored in millimeters (`f64`), angles in radians (`f64`), and tolerances live on the `Document_Config` struct (linear, angular, chordal tessellation, and `hw_polygon` integer snap scale) instead of scattered magic constants.
4. **Canonical hashing:** Parameter values, feature inputs, and upstream hashes feed deterministic `blake3`/SipHash-style 64-bit/128-bit keys for incremental rebuild memoization and replay verification.
5. **Typed, actionable errors:** Every evaluation failure returns a structured `Eval_Error` naming the failing `Feature_Id`, `Entity_Id` (when relevant), error kind, measured value vs limit, and a concrete fix.

## 2. Core Identifiers & Handles

```odin
Param_Id   :: distinct u32 // Dense index into Document.params (internal storage only)
Sketch_Id  :: distinct u32 // Dense index into Document.sketches
Feature_Id :: distinct u64 // Deterministic hash of (scope_id, authored_key)
Entity_Id  :: distinct u64 // Deterministic topological identity (face/edge/vertex/body)
Node_Id    :: distinct u64 // Deterministic assembly instance ID
Span_U32   :: struct { offset, count: u32 } // Contiguous slice inside an arena array
```

### `Entity_Id` Derivation (Topological Naming)

Every topological entity created by a feature receives a deterministic ID computed from:

```text
Entity_Id = hash64(
    TAG_ENTITY,
    feature_id,        // Owning feature's deterministic Feature_Id
    role_tag,          // Semantic role (e.g. CAP_START, CAP_END, SIDE_WALL, FILLET_BLEND)
    source_key,        // Upstream Entity_Id or sketch segment local_id
    occurrence_index,  // Disambiguator when one role+source splits into N entities (sorted canonically)
)
```

Canonical split ordering uses deterministic geometric invariants (signed distance / centroid in feature-local coordinates with tolerance quantization), **not** pointer addresses, hash-map iteration order, or B-rep traversal order.

## 3. Document & Parameter Graph

```odin
Tolerance_Config :: struct {
    linear_mm:          f64, // Default 1e-4 mm (B-rep coincidence & sewing)
    angular_rad:        f64, // Default 1e-6 rad (tangency & plane alignment)
    chordal_mm:         f64, // Default 0.05 mm (tessellation deflection)
    polygon_scale_inv:  i64, // Default 1_000_000 (1 nm grid for hw_polygon exact i64 ops)
}

Param_Kind :: enum u8 { Float, Int, Bool, String, Color }

Param :: struct {
    key:      string,      // Stable authored name (e.g. "back_thickness")
    kind:     Param_Kind,
    value:    Param_Value, // Tagged union / fixed slot
    min_val:  f64,         // Optional constraint bounds (NaN if unset)
    max_val:  f64,
    unit:     string,      // "mm", "deg", "count", ""
}

Param_Expr :: union {
    f64,       // Literal
    Param_Id,  // Direct parameter ref
    u32,       // Index into flat RPN bytecode arena (Document.expr_ops)
}
```

Storing derived expressions as a compact RPN bytecode span avoids heap-allocated AST trees and evaluates deterministically in linear time with zero recursion.

## 4. 2D Sketch IR (Mapped Directly to `hw_polygon`)

Real models (`dirigera_mount`, `hg8145x6_mount`, `cr_box`, `standby_dock`) rely heavily on planar profiles combining lines, circular arcs, slots, rounded rectangles, G1-tangent splines, and 2D corner fillets prior to extrusion or revolution.

```odin
Plane_Ref :: struct {
    origin: [3]f64,
    x_dir:  [3]f64,
    y_dir:  [3]f64,
    z_dir:  [3]f64, // Derived unit normal (or anchored to an Entity_Id face)
    anchor: Entity_Id, // 0 for datum planes (XY/XZ/YZ), else planar face Entity_Id
}

Sketch_Seg_Kind :: enum u8 {
    Line,
    Arc,      // Center, radius, start/sweep angles
    Spline,   // Control points + optional endpoint tangents (G1)
}

Sketch_Seg :: struct {
    local_id: u32,             // Stable authored segment key within sketch
    kind:     Sketch_Seg_Kind,
    pts:      Span_U32,        // Slice into Document.pts_2d ([2]f64)
    tangents: Span_U32,        // Optional start/end tangents for G1 splines
    params:   [4]Param_Expr,   // Arc radius/angles, fillet radius, etc.
}

Sketch_Op_Kind :: enum u8 {
    Fillet_Vertex,
    Chamfer_Vertex,
    Boolean_Union,
    Boolean_Subtract,
    Boolean_Intersect,
    Offset_2D,
}
```

- Exact 2D booleans, offsetting, and triangulation route through **`hw_polygon`** using `Tolerance_Config.polygon_scale_inv`.
- Analytic segments (lines, arcs) preserve exact analytic metadata alongside discretized `hw_polygon` paths so downstream extrude/revolve produce exact cylinders/planes rather than faceted prisms.

## 5. Solid Feature Graph IR (SoA-Friendly)

```odin
Feature_Kind :: enum u8 {
    // Analytic primitives
    Box,
    Cylinder,
    Cone,
    Sphere,
    Torus,
    // Sketch-based solids
    Extrude,
    Revolve,
    Sweep,
    Loft,
    // Booleans & modifiers
    Boolean_Union,
    Boolean_Subtract,
    Boolean_Intersect,
    Fillet,
    Chamfer,
    Shell,
    // Transforms & patterns
    Transform,
    Linear_Pattern,
    Circular_Pattern,
    Mirror,
    // External / fixture reference (STEP/mesh import, oracle-only in early phases)
    Import_Ref,
}

Feature :: struct {
    id:          Feature_Id,
    label:       string,
    kind:        Feature_Kind,
    deps:        Span_U32, // Slice of upstream Feature_Id indices (DAG order)
    payload_idx: u32,      // Index into typed SoA payload table per Feature_Kind
    cache_key:   u64,      // hash(op_kind, normalized_params, upstream cache_keys, config_hash)
}
```

### Edge & Face Selectors (No Raw Lambda Scraping)

Where `build123d` scripts currently filter edges/faces by scanning every entity after each operation (e.g., `filter_by(lambda e: abs(e.center().Z - h) < 0.05)`), `hw_cad` supports two deterministic selector forms:

1. **Provenance selector (preferred):** `(feature_id, role_tag, source_key)` — e.g., "top outer loop created by `base_extrude`". Survives unrelated dimension edits and neighbor cuts.
2. **Geometric query selector (when authored programmatically):** Typed predicate (`Axis_Aligned`, `On_Plane`, `Radius_Range`, `Created_By`, `Normal_Dir`, `Extent_Extreme`) evaluated against canonical entity properties, returning sorted `Entity_Id`s with an explicit ambiguity check (`Expected_One` vs `All`).

## 6. Explicit Provenance Records

Every feature evaluation appends a `Provenance_Record` slice to the evaluation arena:

```odin
Prov_Op :: enum u8 {
    Created,   // Brand-new entity owned by this feature
    Modified,  // Same logical entity, geometry updated (e.g. trimmed by boolean)
    Split,     // 1 upstream entity -> N downstream entities
    Merged,    // N upstream entities -> 1 downstream entity
    Deleted,   // Removed/consumed completely
}

Entity_Kind :: enum u8 { Body, Shell, Face, Loop, Edge, Vertex }

Provenance_Entry :: struct {
    feature_id: Feature_Id,
    op:         Prov_Op,
    kind:       Entity_Kind,
    out_id:     Entity_Id, // 0 when op == Deleted
    in_ids:     Span_U32,  // Slice of upstream Entity_Ids in Document.prov_ids
    role_tag:   u16,       // Semantic role (CAP_START, SIDE_WALL, FILLET_BLEND, ...)
}
```

### Why This Enables Fast Incremental Rebuilds & Reliable Agents

- **Selective invalidation:** A parameter edit hashes only downstream features whose `cache_key` changes; untouched bodies replay straight from the arena cache.
- **Stable selectors:** Downstream `Fillet`/`Chamfer`/`Mate` ops follow `Modified`/`Split`/`Merged` lineage edges instead of silently grabbing the wrong face or crashing with `ValueError`.
- **Actionable diagnostics:** When a fillet fails (e.g., radius too large for an adjacent face), the error includes the failing `Feature_Id`, exact `Entity_Id` edge chain, local curvature/width limit, and concrete retry suggestion—eliminating trial-and-error loops like `for r in (1.4, 1.1, 0.8): try: ...`.

## 7. Assembly Hierarchy & Metadata

```odin
Material_Spec :: struct {
    key:             string,  // e.g. "pla_fdm", "aluminum_6061"
    color_rgba:      [4]f32,
    density_kg_m3:   f64,
    process_hint:    string,  // "fdm", "cnc", "sheet", "molding"
}

Assembly_Node :: struct {
    id:           Node_Id,
    label:        string,
    parent:       u32,         // 0 = root
    body_feature: Feature_Id,  // 0 for group/compound node
    transform:    [16]f64,     // Column-major rigid/affine transform (mm)
    material_idx: u32,
    explode_vec:  [3]f64,      // Optional exploded-view displacement (mm)
}
```

- Shared parts (e.g., 8× `cam_latch`, 4× `corner_foot`, 2× `starkvind_filter` in `cr_box`) evaluate **once** and instance via `Assembly_Node.transform`, avoiding duplicate B-rep builds and duplicate tessellation buffers.

## 8. Typed Evaluation Errors

```odin
Error_Kind :: enum u8 {
    Param_Out_Of_Range,
    Sketch_Open_Profile,
    Sketch_Self_Intersection,
    Selector_Empty,
    Selector_Ambiguous,
    Boolean_Non_Manifold,
    Fillet_Radius_Exceeded,
    Topology_Invalid,
    Export_Failed,
}

Eval_Error :: struct {
    kind:       Error_Kind,
    feature_id: Feature_Id,
    entity_id:  Entity_Id,
    measured:   f64,
    limit:      f64,
    message:    string, // Actionable summary naming the feature and concrete fix
}
```

## 9. Wire & Storage Format (Deferred to Phase 1 Lock)

- Canonical text authoring format (`.hwcad` — pure native IR/DSL, zero Python) + binary snapshot (`.hwcb` — flat arena dump with magic/version header and checksum) for instant cold loads and IPC with the Metal viewer and MCP server.
- Zero Python runtime or authoring dependency anywhere in `hw_cad`.
