package brep

import "core:math"
import "core:mem"
import "core:strings"
import "core:testing"
import ir "hwcad:ir"
import "hwcad:hwcad_text"
import "hwcad:mesh"

// Role: Close the loop on the corner-fillet reverse path. reverse_corners_test.odin pins the
//       *detector* analytically and reverse_hwcad_test.odin pins a sharp-stock round trip, but
//       neither proves that a detected corner radius survives the whole pipeline: mesh ->
//       recognition -> `.hwcad` text -> hwcad_text.parse -> evaluate_document -> merged mesh.
//       These three tests assert exactly that, geometrically (volume + sampled vertex-to-surface
//       distance), not by string matching alone.
// Wiring: pattern_holes.odin (make_bolt_circle_plate_mesh, Bolt_Circle_Plate_Spec),
//         feature_rec.odin (recognize_mesh_features), reverse_corners.odin
//         (detect_vertical_corner_radius via reverse_features_to_hwcad), reverse_hwcad.odin,
//         hwcad_text.parse, eval_doc.odin (evaluate_document, eval_result_merge_mesh),
//         mesh.mesh_destroy. hwcad_text imports only `hwcad:ir`, so no cycle.
//
// The surface check is a one-way sampled Hausdorff estimate: every stride-th source vertex is
// projected onto its closest point on the reversed mesh, and the worst distance must stay under
// RCR_SURFACE_TOL_MM. A rounded NEMA-17 plate re-emitted with a re-tessellated arc at a slightly
// different segment count moves the arc apex by a chord sagitta of ~0.03 mm at R=3, so 0.1 mm is
// a real geometric bound rather than a fudge factor.

// Max allowed source-vertex -> reversed-surface distance (mm).
RCR_SURFACE_TOL_MM :: f64(0.1)

// Volume parity band for a round trip through the boolean evaluator.
RCR_VOLUME_REL_TOL :: f64(0.01)

// Z bounds parity band for the translated (transform) case.
RCR_Z_TOL_MM :: f64(0.05)

// Source vertices sampled by the surface check: enough to cover every face, hole wall and corner
// arc of the plates under test while keeping the O(samples * tris) scan well under a millisecond.
RCR_DEVIATION_SAMPLES :: 512

// Everything one round trip measured. The helper fills it in and frees every allocation it made
// (recognition, emitted text, parsed document, eval result, merged mesh) before returning, so the
// caller can assert both geometry and a zero-leak tracking allocator afterwards.
Rcr_Roundtrip :: struct {
	ok:             bool,
	vol_src:        f64,
	vol_rev:        f64,
	watertight:     bool,
	holes_emitted:  int,
	text_len:       int,
	has_corner_r:   bool,
	has_extrude:    bool,
	has_box:        bool,
	has_transform:  bool,
	max_surface_dev: f64,
	z_lo:           f64,
	z_hi:           f64,
}

rcr_sub3 :: proc(a, b: [3]f64) -> [3]f64 {
	return [3]f64{a[0] - b[0], a[1] - b[1], a[2] - b[2]}
}

rcr_add3 :: proc(a, b: [3]f64) -> [3]f64 {
	return [3]f64{a[0] + b[0], a[1] + b[1], a[2] + b[2]}
}

rcr_scale3 :: proc(a: [3]f64, s: f64) -> [3]f64 {
	return [3]f64{a[0] * s, a[1] * s, a[2] * s}
}

rcr_dot3 :: proc(a, b: [3]f64) -> f64 {
	return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

// Closest point on triangle (a, b, c) to `p`: Ericson's region-clamped barycentric projection.
// Degenerate triangles (zero area) collapse to their first vertex instead of dividing by zero.
rcr_closest_point_on_tri :: proc(p, a, b, c: [3]f64) -> [3]f64 {
	ab := rcr_sub3(b, a)
	ac := rcr_sub3(c, a)
	ap := rcr_sub3(p, a)
	d1 := rcr_dot3(ab, ap)
	d2 := rcr_dot3(ac, ap)
	if d1 <= 0 && d2 <= 0 {
		return a
	}
	bp := rcr_sub3(p, b)
	d3 := rcr_dot3(ab, bp)
	d4 := rcr_dot3(ac, bp)
	if d3 >= 0 && d4 <= d3 {
		return b
	}
	vc := d1 * d4 - d3 * d2
	if vc <= 0 && d1 >= 0 && d3 <= 0 {
		return rcr_add3(a, rcr_scale3(ab, d1 / (d1 - d3)))
	}
	cp := rcr_sub3(p, c)
	d5 := rcr_dot3(ab, cp)
	d6 := rcr_dot3(ac, cp)
	if d6 >= 0 && d5 <= d6 {
		return c
	}
	vb := d5 * d2 - d1 * d6
	if vb <= 0 && d2 >= 0 && d6 <= 0 {
		return rcr_add3(a, rcr_scale3(ac, d2 / (d2 - d6)))
	}
	va := d3 * d6 - d5 * d4
	if va <= 0 && (d4 - d3) >= 0 && (d5 - d6) >= 0 {
		return rcr_add3(b, rcr_scale3(rcr_sub3(c, b), (d4 - d3) / ((d4 - d3) + (d5 - d6))))
	}
	denom := va + vb + vc
	if !(denom > 0) {
		return a
	}
	inv := 1.0 / denom
	return rcr_add3(a, rcr_add3(rcr_scale3(ab, vb * inv), rcr_scale3(ac, vc * inv)))
}

// Worst distance from a sampled `src` vertex to the `dst` surface. Returns +inf when either mesh is
// unusable, so a broken reversal fails the tolerance assert instead of silently passing at 0.
rcr_max_surface_deviation :: proc(src, dst: ^mesh.Tri_Mesh, max_samples: int) -> f64 {
	if src == nil || dst == nil {
		return math.inf_f64(+1)
	}
	if dst.tri_count <= 0 || len(src.vx) == 0 {
		return math.inf_f64(+1)
	}
	vn := min(len(src.vx), min(len(src.vy), len(src.vz)))
	if vn <= 0 {
		return math.inf_f64(+1)
	}
	samples := max(max_samples, 16)
	stride := max(vn / samples, 1)
	worst := 0.0
	for i := 0; i < vn; i += stride {
		p := [3]f64{f64(src.vx[i]), f64(src.vy[i]), f64(src.vz[i])}
		best := math.inf_f64(+1)
		for tri in 0 ..< dst.tri_count {
			i0 := int(dst.idx[tri * 3 + 0])
			i1 := int(dst.idx[tri * 3 + 1])
			i2 := int(dst.idx[tri * 3 + 2])
			if i0 >= len(dst.vx) || i1 >= len(dst.vx) || i2 >= len(dst.vx) {
				continue
			}
			a := [3]f64{f64(dst.vx[i0]), f64(dst.vy[i0]), f64(dst.vz[i0])}
			b := [3]f64{f64(dst.vx[i1]), f64(dst.vy[i1]), f64(dst.vz[i1])}
			c := [3]f64{f64(dst.vx[i2]), f64(dst.vy[i2]), f64(dst.vz[i2])}
			q := rcr_closest_point_on_tri(p, a, b, c)
			dq := rcr_dot3(rcr_sub3(p, q), rcr_sub3(p, q))
			if dq < best {
				best = dq
			}
		}
		if best > worst {
			worst = best
		}
	}
	return math.sqrt(worst)
}

// rcr_spec is the named-field plate spec used by all three cases; `start_deg` is degrees.
rcr_spec :: proc(
	outer_w, outer_h, thickness, corner_r: f64,
	bolt_circle_r, hole_r, bore_r: f64,
	hole_count, segs: int,
	start_deg: f64,
) -> Bolt_Circle_Plate_Spec {
	return Bolt_Circle_Plate_Spec{
		outer_w_mm = outer_w,
		outer_h_mm = outer_h,
		thickness_mm = thickness,
		corner_r_mm = corner_r,
		bolt_circle_r_mm = bolt_circle_r,
		hole_count = hole_count,
		hole_r_mm = hole_r,
		center_bore_r_mm = bore_r,
		start_angle_rad = start_deg * math.PI / 180.0,
		segs = segs,
	}
}

// rcr_nema17_spec: real NEMA-17 face plate, 4x M3 clearance holes on the 31 mm bolt square
// (radius 15.5 * sqrt(2) ~ 21.92, first hole at 45 deg), 22.2 mm pilot bore and R3 corner fillets.
rcr_nema17_spec :: proc() -> Bolt_Circle_Plate_Spec {
	return rcr_spec(
		42.3,
		42.3,
		5.0,
		3.0,
		15.5 * math.sqrt(2.0),
		1.6,
		11.1,
		4,
		48,
		45.0,
	)
}

// rcr_sharp_plate_spec: the same kind of stock with square corners, so the reversal must fall back
// to a `box` and must not invent a `corner_r`.
rcr_sharp_plate_spec :: proc() -> Bolt_Circle_Plate_Spec {
	return rcr_spec(40.0, 30.0, 6.0, 0.0, 12.0, 2.0, 0.0, 2, 32, 0.0)
}

// rcr_asymmetric_spec: a wide rounded plate (only the 30 mm side bounds the corner arc), used for
// the Z-transform case; hole-free so the rounding is the only feature under test.
rcr_asymmetric_spec :: proc() -> Bolt_Circle_Plate_Spec {
	return rcr_spec(50.0, 30.0, 4.0, 4.0, 0.0, 0.0, 0.0, 0, 48, 0.0)
}

rcr_build_plate :: proc(t: ^testing.T, spec: Bolt_Circle_Plate_Spec, alloc: mem.Allocator) -> (m: mesh.Tri_Mesh, ok: bool) {
	plate, msg, built := make_bolt_circle_plate_mesh(spec, alloc)
	if !built {
		testing.expectf(
			t,
			built,
			"make_bolt_circle_plate_mesh(%v x %v x %v, corner %v) must build a watertight plate: %s",
			spec.outer_w_mm,
			spec.outer_h_mm,
			spec.thickness_mm,
			spec.corner_r_mm,
			msg,
		)
		return {}, false
	}
	return plate, true
}

// rcr_translate_z rigidly shifts the mesh by `dz` in Z. Vertex normals and triangle areas are
// translation-invariant, so only the vertices, the cached triangle centroids and the cached bounds
// need to move (a full mesh_compute_derived would leak the existing derived arrays).
rcr_translate_z :: proc(m: ^mesh.Tri_Mesh, dz: f32) {
	if m == nil {
		return
	}
	for i in 0 ..< len(m.vz) {
		m.vz[i] += dz
	}
	for i in 0 ..< len(m.cz) {
		m.cz[i] += dz
	}
	vn := min(len(m.vx), min(len(m.vy), len(m.vz)))
	if vn <= 0 {
		return
	}
	lo := [3]f32{math.inf_f32(+1), math.inf_f32(+1), math.inf_f32(+1)}
	hi := [3]f32{math.inf_f32(-1), math.inf_f32(-1), math.inf_f32(-1)}
	for i in 0 ..< vn {
		p := [3]f32{m.vx[i], m.vy[i], m.vz[i]}
		for k in 0 ..< 3 {
			if p[k] < lo[k] {
				lo[k] = p[k]
			}
			if p[k] > hi[k] {
				hi[k] = p[k]
			}
		}
	}
	m.bounds_min = lo
	m.bounds_max = hi
}

// rcr_roundtrip runs recognition -> .hwcad text -> parse -> evaluate -> merge on `m` and reports
// what it measured. Every allocation it makes is released before it returns.
rcr_roundtrip :: proc(t: ^testing.T, m: ^mesh.Tri_Mesh, alloc: mem.Allocator) -> Rcr_Roundtrip {
	rt := Rcr_Roundtrip{max_surface_dev = math.inf_f64(+1)}
	if m == nil {
		return rt
	}
	rt.vol_src = m.volume_mm3

	fr := recognize_mesh_features(m, allocator = alloc)
	defer feature_recognition_destroy(&fr)

	text, holes_emitted, reversed := reverse_features_to_hwcad(
		m,
		&fr,
		Reverse_HWCAD_Options{doc_name = "rcr_roundtrip", emit_params = true},
		alloc,
	)
	if !reversed {
		testing.expectf(t, reversed, "reverse_features_to_hwcad must accept a watertight plate")
		return rt
	}
	defer delete(text, alloc)

	rt.holes_emitted = holes_emitted
	rt.text_len = len(text)
	rt.has_corner_r = strings.contains(text, "corner_r")
	rt.has_extrude = strings.contains(text, "extrude")
	rt.has_box = strings.contains(text, "box")
	rt.has_transform = strings.contains(text, "transform")

	doc: ir.Document
	parse_err := hwcad_text.parse(text, &doc, alloc)
	if parse_err.kind != .None {
		testing.expectf(t, parse_err.kind == .None, "emitted text must parse, got \"%s\"", parse_err.message)
		return rt
	}
	defer ir.document_destroy(&doc)

	res, eval_err := evaluate_document(&doc, alloc)
	if eval_err.kind != .None {
		testing.expectf(t, eval_err.kind == .None, "emitted document must evaluate, got \"%s\"", eval_err.message)
		eval_result_destroy(&res)
		return rt
	}
	defer eval_result_destroy(&res)

	merged := eval_result_merge_mesh(&res, alloc)
	defer mesh.mesh_destroy(&merged)

	testing.expectf(t, len(res.bodies) == 1, "the reversed document must merge into exactly one body, got %d", len(res.bodies))

	rt.watertight = merged.watertight
	rt.vol_rev = res.total_vol
	rt.z_lo = f64(merged.bounds_min[2])
	rt.z_hi = f64(merged.bounds_max[2])
	rt.max_surface_dev = rcr_max_surface_deviation(m, &merged, RCR_DEVIATION_SAMPLES)
	rt.ok = true
	return rt
}

rcr_volume_rel_err :: proc(vol_src, vol_rev: f64) -> f64 {
	if !(vol_src > 0) {
		return math.inf_f64(+1)
	}
	return math.abs(vol_rev - vol_src) / vol_src
}

@(test)
test_rcr_nema17_roundtrip_recovers_corner_radius :: proc(t: ^testing.T) {
	tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tracker, context.allocator)
	defer mem.tracking_allocator_destroy(&tracker)
	alloc := mem.tracking_allocator(&tracker)

	rt := Rcr_Roundtrip{max_surface_dev = math.inf_f64(+1)}
	plate, built := rcr_build_plate(t, rcr_nema17_spec(), alloc)
	if built {
		rt = rcr_roundtrip(t, &plate, alloc)
		mesh.mesh_destroy(&plate)
	}

	testing.expectf(t, built, "the NEMA-17 plate must be built before it can be reversed")
	testing.expectf(t, rt.ok, "the NEMA-17 plate must reverse, parse and evaluate")
	testing.expectf(t, rt.has_corner_r, "emitted .hwcad text must declare a corner_r parameter")
	testing.expectf(t, rt.has_extrude, "a detected corner radius must be emitted as an extrude feature")
	testing.expect_value(t, rt.holes_emitted, 5)
	testing.expectf(t, rt.watertight, "the reversed NEMA-17 plate must be watertight")
	rel := rcr_volume_rel_err(rt.vol_src, rt.vol_rev)
	testing.expectf(
		t,
		rel < RCR_VOLUME_REL_TOL,
		"reversed volume %.3f mm^3 must match the source %.3f mm^3 within 1%% (off %.4f%%)",
		rt.vol_rev,
		rt.vol_src,
		rel * 100.0,
	)
	testing.expectf(
		t,
		rt.max_surface_dev < RCR_SURFACE_TOL_MM,
		"reversed surface must stay within %v mm of the source vertices, worst sampled distance is %v mm",
		RCR_SURFACE_TOL_MM,
		rt.max_surface_dev,
	)

	testing.expect_value(t, len(tracker.allocation_map), 0)
	testing.expect_value(t, len(tracker.bad_free_array), 0)
}

@(test)
test_rcr_sharp_plate_stays_box :: proc(t: ^testing.T) {
	tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tracker, context.allocator)
	defer mem.tracking_allocator_destroy(&tracker)
	alloc := mem.tracking_allocator(&tracker)

	rt := Rcr_Roundtrip{max_surface_dev = math.inf_f64(+1)}
	plate, built := rcr_build_plate(t, rcr_sharp_plate_spec(), alloc)
	if built {
		rt = rcr_roundtrip(t, &plate, alloc)
		mesh.mesh_destroy(&plate)
	}

	testing.expectf(t, built, "the sharp plate must be built before it can be reversed")
	testing.expectf(t, rt.ok, "the sharp plate must reverse, parse and evaluate")
	testing.expectf(t, rt.has_box, "a sharp-cornered plate must be emitted as a stock box")
	testing.expectf(t, !rt.has_corner_r, "a sharp-cornered plate must not emit a bogus corner_r parameter")
	testing.expectf(t, !rt.has_extrude, "a sharp-cornered plate must not be emitted as a rounded extrude")
	testing.expectf(t, rt.watertight, "the reversed sharp plate must be watertight")
	rel := rcr_volume_rel_err(rt.vol_src, rt.vol_rev)
	testing.expectf(
		t,
		rel < RCR_VOLUME_REL_TOL,
		"reversed box volume %.3f mm^3 must match the source %.3f mm^3 within 1%% (off %.4f%%)",
		rt.vol_rev,
		rt.vol_src,
		rel * 100.0,
	)

	testing.expect_value(t, len(tracker.allocation_map), 0)
	testing.expect_value(t, len(tracker.bad_free_array), 0)
}

@(test)
test_rcr_asymmetric_offset_plate_z_transform :: proc(t: ^testing.T) {
	tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tracker, context.allocator)
	defer mem.tracking_allocator_destroy(&tracker)
	alloc := mem.tracking_allocator(&tracker)

	dz: f32 = 7.5
	rt := Rcr_Roundtrip{max_surface_dev = math.inf_f64(+1)}
	plate, built := rcr_build_plate(t, rcr_asymmetric_spec(), alloc)
	if built {
		// Lift the plate off z = 0 so the reversal must chain a `transform` onto the stock.
		rcr_translate_z(&plate, dz)
		rt = rcr_roundtrip(t, &plate, alloc)
		mesh.mesh_destroy(&plate)
	}

	testing.expectf(t, built, "the offset rounded plate must be built before it can be reversed")
	testing.expectf(t, rt.ok, "the offset rounded plate must reverse, parse and evaluate")
	testing.expectf(t, rt.has_corner_r, "the rounded offset plate must keep its corner_r parameter")
	testing.expectf(t, rt.has_transform, "a plate whose stock starts above z = 0 must emit a transform feature")
	testing.expectf(t, rt.watertight, "the reversed offset rounded plate must be watertight")
	z_lo_want := f64(dz)
	z_hi_want := f64(dz) + 4.0
	testing.expectf(
		t,
		math.abs(rt.z_lo - z_lo_want) < RCR_Z_TOL_MM && math.abs(rt.z_hi - z_hi_want) < RCR_Z_TOL_MM,
		"reversed Z bounds must be [%v, %v] +/- %v mm, got [%v, %v]",
		z_lo_want,
		z_hi_want,
		RCR_Z_TOL_MM,
		rt.z_lo,
		rt.z_hi,
	)

	testing.expect_value(t, len(tracker.allocation_map), 0)
	testing.expect_value(t, len(tracker.bad_free_array), 0)
}
