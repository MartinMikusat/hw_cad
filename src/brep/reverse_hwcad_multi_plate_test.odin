package brep

import "core:math"
import "core:mem"
import "core:strings"
import "core:testing"
import ir "hwcad:ir"
import "hwcad:hwcad_text"
import "hwcad:mesh"

// Role: Multi-plate regression coverage for the reverse-HWCAD corner pipeline: two real NEMA
//       stepper face plates, a sharp rectangular plate that must stay a box, and an asymmetric
//       rounded plate lifted in Z so the emitted document needs a transform. Each round trip goes
//       through reverse_features_to_hwcad -> hwcad_text.parse -> evaluate_document -> merged mesh,
//       and every test checks its tracking allocator for leaks and bad frees.
// Wiring: pattern_holes.odin (make_bolt_circle_plate_mesh, Bolt_Circle_Plate_Spec),
//         reverse_corners.odin (detect_vertical_corner_radius), feature_rec.odin,
//         reverse_hwcad.odin, hwcad_text.parse, eval_doc.odin, mesh.mesh_destroy.

RMP_CORNER_TOL_MM :: f64(0.25)
RMP_VOLUME_REL_TOL :: f64(0.01)
RMP_Z_TOL_MM :: f64(0.05)

Rmp_Roundtrip :: struct {
	ok:            bool,
	vol_src:       f64,
	vol_rev:       f64,
	watertight:    bool,
	holes_emitted: int,
	has_corner_r:  bool,
	has_box:       bool,
	has_transform: bool,
	z_lo:          f64,
	z_hi:          f64,
}

Rmp_Plate_Case :: struct {
	label:       string,
	doc_name:    string,
	spec:        Bolt_Circle_Plate_Spec,
	want_radius: f64,
}

rmp_plate_spec :: proc(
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

rmp_build_plate :: proc(t: ^testing.T, spec: Bolt_Circle_Plate_Spec, alloc: mem.Allocator) -> (m: mesh.Tri_Mesh, ok: bool) {
	plate, msg, built := make_bolt_circle_plate_mesh(spec, alloc)
	if !built {
		testing.expectf(
			t,
			false,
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

// rmp_translate_z shifts the mesh by `dz` in Z. Translation leaves normals, triangle areas and
// volume unchanged, so only the vertices, cached centroids and cached bounds are updated.
rmp_translate_z :: proc(m: ^mesh.Tri_Mesh, dz: f32) {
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

// rmp_roundtrip runs recognition -> .hwcad text -> parse -> evaluate -> merge. All owned
// allocations are released before it returns.
rmp_roundtrip :: proc(t: ^testing.T, m: ^mesh.Tri_Mesh, doc_name: string, alloc: mem.Allocator) -> Rmp_Roundtrip {
	rt := Rmp_Roundtrip{}
	if m == nil {
		return rt
	}
	rt.vol_src = m.volume_mm3

	fr := recognize_mesh_features(m, allocator = alloc)
	defer feature_recognition_destroy(&fr)

	text, holes_emitted, reversed := reverse_features_to_hwcad(
		m,
		&fr,
		Reverse_HWCAD_Options{doc_name = doc_name, emit_params = true},
		alloc,
	)
	if !reversed {
		testing.expectf(t, reversed, "%s: reverse_features_to_hwcad must accept the plate", doc_name)
		return rt
	}
	defer delete(text, alloc)

	rt.holes_emitted = holes_emitted
	rt.has_corner_r = strings.contains(text, "corner_r")
	rt.has_box = strings.contains(text, "box")
	rt.has_transform = strings.contains(text, "transform")

	doc: ir.Document
	parse_err := hwcad_text.parse(text, &doc, alloc)
	if parse_err.kind != .None {
		testing.expectf(
			t,
			parse_err.kind == .None,
			"%s: emitted text must parse, got \"%s\"",
			doc_name,
			parse_err.message,
		)
		return rt
	}
	defer ir.document_destroy(&doc)

	res, eval_err := evaluate_document(&doc, alloc)
	if eval_err.kind != .None {
		testing.expectf(
			t,
			eval_err.kind == .None,
			"%s: emitted document must evaluate, got \"%s\"",
			doc_name,
			eval_err.message,
		)
		eval_result_destroy(&res)
		return rt
	}
	defer eval_result_destroy(&res)

	merged := eval_result_merge_mesh(&res, alloc)
	defer mesh.mesh_destroy(&merged)

	testing.expectf(
		t,
		len(res.bodies) == 1,
		"%s: reversed document must merge into exactly one body, got %d",
		doc_name,
		len(res.bodies),
	)
	rt.watertight = merged.watertight
	rt.vol_rev = res.total_vol
	rt.z_lo = f64(merged.bounds_min[2])
	rt.z_hi = f64(merged.bounds_max[2])
	rt.ok = true
	return rt
}

rmp_volume_rel_err :: proc(vol_src, vol_rev: f64) -> f64 {
	if !(vol_src > 0) {
		return math.inf_f64(+1)
	}
	return math.abs(vol_rev - vol_src) / vol_src
}

rmp_expect_roundtrip :: proc(t: ^testing.T, rt: Rmp_Roundtrip, label: string, want_holes: int) {
	testing.expectf(t, rt.ok, "%s plate must reverse, parse and evaluate", label)
	testing.expectf(t, rt.watertight, "%s round-trip must be watertight", label)
	testing.expectf(
		t,
		rt.holes_emitted == want_holes,
		"%s: reverse_features_to_hwcad must emit %d holes, got %d",
		label,
		want_holes,
		rt.holes_emitted,
	)
	rel := rmp_volume_rel_err(rt.vol_src, rt.vol_rev)
	testing.expectf(
		t,
		rel < RMP_VOLUME_REL_TOL,
		"%s round-trip volume %.3f mm^3 must match source %.3f mm^3 within 1%% (off %.4f%%)",
		label,
		rt.vol_rev,
		rt.vol_src,
		rel * 100.0,
	)
}

rmp_check_leaks :: proc(t: ^testing.T, track: ^mem.Tracking_Allocator) {
	testing.expectf(
		t,
		len(track.allocation_map) == 0,
		"leaked %d allocations",
		len(track.allocation_map),
	)
	testing.expectf(
		t,
		len(track.bad_free_array) == 0,
		"saw %d bad frees",
		len(track.bad_free_array),
	)
	for entry in track.bad_free_array {
		testing.expectf(
			t,
			false,
			"bad free of %p at %s:%d",
			entry.memory,
			entry.location.file_path,
			entry.location.line,
		)
	}
}

@(test)
test_rmp_nema17_and_nema23_plates :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	mem.tracking_allocator_init(&track, context.allocator)
	defer {
		rmp_check_leaks(t, &track)
		mem.tracking_allocator_destroy(&track)
	}
	alloc := mem.tracking_allocator(&track)

	cases := [2]Rmp_Plate_Case{
		{
			label = "NEMA-17",
			doc_name = "rmp_nema17",
			spec = rmp_plate_spec(42.3, 42.3, 5.0, 3.0, 21.92, 1.6, 11.1, 4, 48, 45.0),
			want_radius = 3.0,
		},
		{
			label = "NEMA-23",
			doc_name = "rmp_nema23",
			spec = rmp_plate_spec(56.4, 56.4, 6.0, 4.5, 33.33, 2.5, 19.05, 4, 48, 45.0),
			want_radius = 4.5,
		},
	}
	for tc in cases {
		plate, built := rmp_build_plate(t, tc.spec, alloc)
		if !built {
			continue
		}
		corner := detect_vertical_corner_radius(&plate)
		testing.expectf(
			t,
			corner.detected && math.abs(corner.radius_mm - tc.want_radius) <= RMP_CORNER_TOL_MM,
			"%s: detect_vertical_corner_radius must recover %.2f mm within %.2f mm, got detected=%v radius=%.4f mm",
			tc.label,
			tc.want_radius,
			RMP_CORNER_TOL_MM,
			corner.detected,
			corner.radius_mm,
		)
		rt := rmp_roundtrip(t, &plate, tc.doc_name, alloc)
		mesh.mesh_destroy(&plate)
		rmp_expect_roundtrip(t, rt, tc.label, 5)
		testing.expectf(t, rt.has_corner_r, "%s: emitted .hwcad text must contain \"corner_r\"", tc.label)
	}
}

@(test)
test_rmp_sharp_rectangular_plate_stays_box :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	mem.tracking_allocator_init(&track, context.allocator)
	defer {
		rmp_check_leaks(t, &track)
		mem.tracking_allocator_destroy(&track)
	}
	alloc := mem.tracking_allocator(&track)

	spec := rmp_plate_spec(60.0, 40.0, 8.0, 0.0, 18.0, 3.0, 0.0, 2, 48, 0.0)
	plate, built := rmp_build_plate(t, spec, alloc)
	if !built {
		return
	}
	corner := detect_vertical_corner_radius(&plate)
	testing.expectf(
		t,
		!corner.detected,
		"60x40x8 sharp rectangular plate must report no corner radius, got detected=%v radius=%.4f mm",
		corner.detected,
		corner.radius_mm,
	)
	rt := rmp_roundtrip(t, &plate, "rmp_sharp_rectangular", alloc)
	mesh.mesh_destroy(&plate)
	rmp_expect_roundtrip(t, rt, "sharp rectangular", 2)
	testing.expectf(t, rt.has_box, "sharp rectangular plate: emitted .hwcad text must contain \"box\"")
	testing.expectf(t, !rt.has_corner_r, "sharp rectangular plate: emitted .hwcad text must not contain \"corner_r\"")
}

@(test)
test_rmp_asymmetric_rounded_z_offset_plate :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	mem.tracking_allocator_init(&track, context.allocator)
	defer {
		rmp_check_leaks(t, &track)
		mem.tracking_allocator_destroy(&track)
	}
	alloc := mem.tracking_allocator(&track)

	dz: f32 = 12.0
	spec := rmp_plate_spec(70.0, 35.0, 5.0, 5.0, 15.0, 2.5, 0.0, 2, 48, 0.0)
	plate, built := rmp_build_plate(t, spec, alloc)
	if !built {
		return
	}
	rmp_translate_z(&plate, dz)
	rt := rmp_roundtrip(t, &plate, "rmp_asymmetric_z_offset", alloc)
	mesh.mesh_destroy(&plate)
	rmp_expect_roundtrip(t, rt, "asymmetric rounded Z-offset", 2)
	testing.expectf(t, rt.has_corner_r, "asymmetric rounded plate: emitted .hwcad text must contain \"corner_r\"")
	testing.expectf(t, rt.has_transform, "asymmetric rounded plate: emitted .hwcad text must contain \"transform\"")
	z_lo_want := f64(dz)
	z_hi_want := f64(dz) + 5.0
	testing.expectf(
		t,
		math.abs(rt.z_lo - z_lo_want) <= RMP_Z_TOL_MM && math.abs(rt.z_hi - z_hi_want) <= RMP_Z_TOL_MM,
		"asymmetric rounded plate Z bounds must be [%.2f, %.2f] +/- %.2f mm, got [%.3f, %.3f]",
		z_lo_want,
		z_hi_want,
		RMP_Z_TOL_MM,
		rt.z_lo,
		rt.z_hi,
	)
}
