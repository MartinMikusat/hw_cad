package brep

import "core:fmt"
import "core:math"
import "core:mem"
import "core:testing"
import ir "hwcad:ir"
import "hwcad:mesh"

// Role: Cross-preset ISO 4017 / ISO 4032 / ISO 7089 fastener and ISO 68-1 metric
//       screw thread parity suite: closed-form volume parity, watertightness
//       (zero boundary leaks), exact axial span / across-flats bounds, rejection
//       of invalid, NaN, infinite and zero/negative dimensions, and proof that no
//       build (accepted or rejected) leaks a byte through the mesh allocator.
// Wiring: Drives fasteners.odin + thread.odin through real ir.Document and
//         mesh.Tri_Mesh plumbing. Every case helper owns all of its own
//         make/delete pairs, so the mem.Tracking_Allocator assertions always run
//         in the outer @(test) proc *after* the helper has returned and every
//         `defer mesh.mesh_destroy` has fired.

// ftp_check_allocations asserts the tracking allocator saw a net-zero balance.
// It must only ever be called after the helper that owned the allocations
// returned, otherwise its own scratch allocations would still be live.
ftp_check_allocations :: proc(t: ^testing.T, tracker: ^mem.Tracking_Allocator) {
	testing.expect_value(t, len(tracker.allocation_map), 0)
	testing.expect_value(t, len(tracker.bad_free_array), 0)
	mem.tracking_allocator_destroy(tracker)
}

// ISO 4017 / 4032 / 7089 preset lookup that fails the test when a name is missing.
ftp_named_fastener :: proc(t: ^testing.T, name: string) -> (spec: ISO_Hex_Spec, ok: bool) {
	spec, ok = find_iso_fastener(name)
	if !ok {
		testing.expectf(t, false, "ISO fastener preset %s must exist in ISO_METRIC_FASTENERS", name)
	}
	return
}

// ISO 261 coarse thread preset lookup by name.
ftp_named_thread :: proc(t: ^testing.T, name: string) -> (spec: Metric_Thread_Spec, ok: bool) {
	for candidate in ISO_COARSE_THREADS {
		if candidate.name == name {
			return candidate, true
		}
	}
	testing.expectf(t, false, "ISO 261 coarse preset %s must exist in ISO_COARSE_THREADS", name)
	return {}, false
}

// Exact ISO 7089 washer volume: pi / 4 * (d2^2 - d1^2) * h.
ftp_washer_volume_exact :: proc(spec: ISO_Hex_Spec) -> f64 {
	od := spec.washer_od_mm
	id := spec.washer_id_mm
	return 0.25 * math.PI * (od * od - id * id) * spec.washer_t_mm
}

// Inscribed regular n-gon area fraction of its circumscribed circle:
// (n / 2pi) * sin(2pi / n). The extruded loops place every chord vertex exactly
// on the analytic circle, so this is the polygonization scale the mesh volume
// must reproduce on top of the analytic volume.
ftp_inscribed_fraction :: proc(segs: int) -> f64 {
	n := f64(segs)
	if n < 3 {
		return 0
	}
	return (n / (2.0 * math.PI)) * math.sin(2.0 * math.PI / n)
}

// Radial span of the mesh vertices, used to pin the washer bore and the nut tap
// bore without depending on the cap triangulation.
ftp_radial_span :: proc(m: ^mesh.Tri_Mesh) -> (min_r, max_r: f64) {
	min_r = math.inf_f64(+1)
	for i in 0 ..< len(m.vx) {
		x := f64(m.vx[i])
		y := f64(m.vy[i])
		r := math.sqrt(x * x + y * y)
		min_r = min(min_r, r)
		max_r = max(max_r, r)
	}
	return
}

// ftp_expect_solid checks the invariants every accepted fastener/thread solid must
// hold: a published feature id, a watertight (zero leak) closed surface, a finite
// positive enclosed volume, and a consistent index buffer.
ftp_expect_solid :: proc(t: ^testing.T, what: string, m: ^mesh.Tri_Mesh, fid: ir.Feature_Id, err: ir.Eval_Error) -> bool {
	if err.kind != .None {
		testing.expectf(t, false, "%s must build a solid, rejected with %v: %s", what, err.kind, err.message)
		return false
	}
	ok := true
	if fid == 0 {
		testing.expectf(t, false, "%s must publish a feature id", what)
		ok = false
	}
	if !m.watertight {
		testing.expectf(t, false, "%s must be watertight (zero boundary leaks)", what)
		ok = false
	}
	if math.is_nan(m.volume_mm3) || !(m.volume_mm3 > 0) {
		testing.expectf(t, false, "%s must enclose a finite positive volume, got %.9f mm3", what, m.volume_mm3)
		ok = false
	}
	if m.tri_count <= 0 || len(m.idx) != 3 * m.tri_count {
		testing.expectf(t, false, "%s index buffer (%d) must hold exactly 3 indices per triangle (%d tris)", what, len(m.idx), m.tri_count)
		ok = false
	}
	return ok
}

// ftp_expect_rejected proves a rejected build is clean: typed error, actionable
// message, no published feature, no handed-back mesh, untouched document.
ftp_expect_rejected :: proc(
	t: ^testing.T,
	what, why: string,
	m: ^mesh.Tri_Mesh,
	fid: ir.Feature_Id,
	err: ir.Eval_Error,
	doc: ^ir.Document,
	features_before: int,
) {
	testing.expectf(t, err.kind == .Param_Out_Of_Range,
		"%s (%s) must be rejected with Param_Out_Of_Range, got %v", what, why, err.kind)
	testing.expectf(t, err.message != "",
		"%s (%s) rejection must name the failing field and the concrete fix", what, why)
	testing.expectf(t, fid == 0, "%s (%s) must not publish a feature", what, why)
	testing.expectf(t, len(m.vx) == 0 && len(m.idx) == 0,
		"%s (%s) must not hand back a mesh, got %d verts / %d indices", what, why, len(m.vx), len(m.idx))
	if doc != nil {
		testing.expectf(t, len(doc.features) == features_before,
			"%s (%s) must leave the document features untouched (%d -> %d)", what, why, features_before, len(doc.features))
	}
	mesh.mesh_destroy(m)
}

// ---------------------------------------------------------------------------
// Rejection drivers: one per builder, so each invalid case goes through the exact
// public entry point and its own defer-free cleanup path.
// ---------------------------------------------------------------------------

ftp_reject_nut :: proc(t: ^testing.T, doc: ^ir.Document, spec: ISO_Hex_Spec, origin: [3]f64, bore_segs: int, why: string, alloc: mem.Allocator) {
	before := 0
	if doc != nil {
		before = len(doc.features)
	}
	m, fid, err := make_hex_nut_mesh(doc, "reject nut", spec, origin, bore_segs, alloc)
	ftp_expect_rejected(t, "hex nut", why, &m, fid, err, doc, before)
}

ftp_reject_washer :: proc(t: ^testing.T, doc: ^ir.Document, spec: ISO_Hex_Spec, origin: [3]f64, segs: int, why: string, alloc: mem.Allocator) {
	before := 0
	if doc != nil {
		before = len(doc.features)
	}
	m, fid, err := make_washer_mesh(doc, "reject washer", spec, origin, segs, alloc)
	ftp_expect_rejected(t, "washer", why, &m, fid, err, doc, before)
}

ftp_reject_head :: proc(t: ^testing.T, doc: ^ir.Document, across_flats_mm, height_mm: f64, origin: [3]f64, why: string, alloc: mem.Allocator) {
	before := 0
	if doc != nil {
		before = len(doc.features)
	}
	m, fid, err := make_hex_head_prism_mesh(doc, "reject head", across_flats_mm, height_mm, origin, alloc)
	ftp_expect_rejected(t, "hex head prism", why, &m, fid, err, doc, before)
}

ftp_reject_thread :: proc(t: ^testing.T, doc: ^ir.Document, major_d_mm, pitch_mm, length_mm: f64, segs_per_turn: int, why: string, alloc: mem.Allocator) {
	before := 0
	if doc != nil {
		before = len(doc.features)
	}
	m, fid, err := make_threaded_shaft_mesh(doc, "reject thread", major_d_mm, pitch_mm, length_mm, segs_per_turn, alloc)
	ftp_expect_rejected(t, "threaded shaft", why, &m, fid, err, doc, before)
}

// ---------------------------------------------------------------------------
// Case bodies (own every allocation they make; the caller asserts the balance).
// ---------------------------------------------------------------------------

ftp_washer_case :: proc(t: ^testing.T, doc: ^ir.Document, spec: ISO_Hex_Spec, alloc: mem.Allocator) {
	segs := 48
	what := fmt.tprintf("%s ISO 7089 washer", spec.name)
	m, fid, err := make_washer_mesh(doc, what, spec, {}, segs, alloc)
	defer mesh.mesh_destroy(&m)
	if !ftp_expect_solid(t, what, &m, fid, err) {
		return
	}

	od_r := spec.washer_od_mm * 0.5
	id_r := spec.washer_id_mm * 0.5

	// Height is exactly the ISO 7089 thickness h, sitting on the origin plane.
	thickness := f64(m.bounds_max[2]) - f64(m.bounds_min[2])
	testing.expectf(t, math.abs(thickness - spec.washer_t_mm) <= 1e-3,
		"%s height %.9f mm must equal the ISO 7089 h = %.4f mm", what, thickness, spec.washer_t_mm)
	testing.expectf(t, math.abs(f64(m.bounds_min[2])) <= 1e-6,
		"%s bottom %.9f mm must sit on the origin plane", what, f64(m.bounds_min[2]))

	// Outer diameter d2 is exact in the bbox on both sides of the hole.
	testing.expectf(t, math.abs(f64(m.bounds_max[0]) - od_r) <= 1e-4,
		"%s +X reach %.9f mm must equal d2 / 2 = %.4f mm", what, f64(m.bounds_max[0]), od_r)
	testing.expectf(t, math.abs(f64(m.bounds_min[0]) + od_r) <= 1e-4,
		"%s -X reach %.9f mm must equal -d2 / 2 = %.4f mm", what, f64(m.bounds_min[0]), -od_r)
	testing.expectf(t, math.abs(f64(m.bounds_max[1]) - od_r) <= 1e-4,
		"%s +Y reach %.9f mm must equal d2 / 2 = %.4f mm", what, f64(m.bounds_max[1]), od_r)

	// Inner diameter d1 is exact in the radial span: no vertex intrudes the bore.
	min_r, max_r := ftp_radial_span(&m)
	testing.expectf(t, math.abs(max_r - od_r) <= 1e-3,
		"%s max radius %.9f mm must equal d2 / 2 = %.4f mm", what, max_r, od_r)
	testing.expectf(t, math.abs(min_r - id_r) <= 1e-3,
		"%s bore radius %.9f mm must equal d1 / 2 = %.4f mm", what, min_r, id_r)

	// Exact closed form pi / 4 * (d2^2 - d1^2) * h within 1%.
	exact := ftp_washer_volume_exact(spec)
	rel := math.abs(m.volume_mm3 - exact) / exact
	testing.expectf(t, rel < 0.01,
		"%s volume %.9f mm3 vs exact pi/4*(d2^2-d1^2)*h = %.9f mm3 is %.4f%% off (budget 1%%)",
		what, m.volume_mm3, exact, rel * 100)

	// The residual must be exactly the inscribed-chord polygonization, no more.
	chord := ftp_inscribed_fraction(segs)
	poly := chord * exact
	testing.expectf(t, math.abs(m.volume_mm3 - poly) <= 0.005 * exact,
		"%s volume %.9f mm3 must match the %d-chord annulus %.9f mm3 within 0.5%%",
		what, m.volume_mm3, segs, poly)
}

ftp_washer_parity_cases :: proc(t: ^testing.T, doc: ^ir.Document, alloc: mem.Allocator) {
	names := [4]string{"M3", "M6", "M10", "M16"}
	for name in names {
		spec, ok := ftp_named_fastener(t, name)
		if !ok {
			continue
		}
		ftp_washer_case(t, doc, spec, alloc)
	}
}

ftp_nut_case :: proc(t: ^testing.T, doc: ^ir.Document, spec: ISO_Hex_Spec, bore_segs: int, alloc: mem.Allocator) {
	what := fmt.tprintf("%s ISO 4032 hex nut", spec.name)
	m, fid, err := make_hex_nut_mesh(doc, what, spec, {}, bore_segs, alloc)
	defer mesh.mesh_destroy(&m)
	if !ftp_expect_solid(t, what, &m, fid, err) {
		return
	}

	s := spec.across_flats_mm
	apothem := s * 0.5
	circumradius := s / math.sqrt(3.0)

	// Axial span is exactly the ISO 4032 nut height m on the origin plane.
	height := f64(m.bounds_max[2]) - f64(m.bounds_min[2])
	testing.expectf(t, math.abs(height - spec.nut_h_mm) <= 1e-4,
		"%s height %.9f mm must equal m = %.4f mm", what, height, spec.nut_h_mm)
	testing.expectf(t, math.abs(f64(m.bounds_min[2])) <= 1e-6,
		"%s bottom %.9f mm must sit on the origin plane", what, f64(m.bounds_min[2]))

	// The across-flats bbox: Y spans exactly s (two opposed flats), X spans the
	// circumradius on the corner directions.
	testing.expectf(t, math.abs((f64(m.bounds_max[1]) - f64(m.bounds_min[1])) - s) <= 1e-4,
		"%s across-flats span %.9f mm must equal s = %.4f mm", what,
		f64(m.bounds_max[1]) - f64(m.bounds_min[1]), s)
	testing.expectf(t, math.abs(f64(m.bounds_max[1]) - apothem) <= 1e-4,
		"%s apothem reach %.9f mm must equal s / 2 = %.4f mm", what, f64(m.bounds_max[1]), apothem)
	testing.expectf(t, math.abs(f64(m.bounds_max[0]) - circumradius) <= 1e-4,
		"%s corner reach %.9f mm must equal the circumradius s / sqrt(3) = %.6f mm",
		what, f64(m.bounds_max[0]), circumradius)

	// The tap bore must be the clamped 6H minor radius and no vertex may cross it.
	bore := fastener_nut_bore_radius(spec)
	min_r, _ := ftp_radial_span(&m)
	testing.expectf(t, math.abs(min_r - bore) <= 1e-3,
		"%s tap bore radius %.9f mm must equal the clamped 6H minor radius %.6f mm", what, min_r, bore)

	// Exact (sqrt(3)/2 * s^2 - pi/4 * d_bore^2) * m within 1.5%.
	hex_area := 0.5 * math.sqrt(3.0) * s * s
	exact := (hex_area - math.PI * bore * bore) * spec.nut_h_mm
	rel := math.abs(m.volume_mm3 - exact) / exact
	testing.expectf(t, rel < 0.015,
		"%s volume %.9f mm3 vs exact (sqrt(3)/2*s^2 - pi/4*d_bore^2)*m = %.9f mm3 is %.4f%% off (budget 1.5%%)",
		what, m.volume_mm3, exact, rel * 100)

	// The 1.5% budget exists only for the bore polygonization: after accounting
	// for the inscribed bore chords the residual must collapse to < 0.5%.
	chord := ftp_inscribed_fraction(bore_segs)
	poly := (hex_area - chord * math.PI * bore * bore) * spec.nut_h_mm
	testing.expectf(t, math.abs(m.volume_mm3 - poly) <= 0.005 * poly,
		"%s volume %.9f mm3 must match the %d-chord tap bore model %.9f mm3 within 0.5%%",
		what, m.volume_mm3, bore_segs, poly)
}

ftp_head_case :: proc(t: ^testing.T, doc: ^ir.Document, spec: ISO_Hex_Spec, alloc: mem.Allocator) {
	what := fmt.tprintf("%s ISO 4017 hex head", spec.name)
	m, fid, err := make_hex_head_prism_mesh(doc, what, spec.across_flats_mm, spec.head_h_mm, {}, alloc)
	defer mesh.mesh_destroy(&m)
	if !ftp_expect_solid(t, what, &m, fid, err) {
		return
	}

	s := spec.across_flats_mm
	apothem := s * 0.5
	circumradius := s / math.sqrt(3.0)

	height := f64(m.bounds_max[2]) - f64(m.bounds_min[2])
	testing.expectf(t, math.abs(height - spec.head_h_mm) <= 1e-4,
		"%s height %.9f mm must equal k = %.4f mm", what, height, spec.head_h_mm)
	testing.expectf(t, math.abs(f64(m.bounds_max[1]) - apothem) <= 1e-4,
		"%s apothem reach %.9f mm must equal s / 2 = %.4f mm", what, f64(m.bounds_max[1]), apothem)
	testing.expectf(t, math.abs((f64(m.bounds_max[1]) - f64(m.bounds_min[1])) - s) <= 1e-4,
		"%s across-flats span %.9f mm must equal s = %.4f mm", what,
		f64(m.bounds_max[1]) - f64(m.bounds_min[1]), s)
	testing.expectf(t, math.abs(f64(m.bounds_max[0]) - circumradius) <= 1e-4,
		"%s corner reach %.9f mm must equal the circumradius s / sqrt(3) = %.6f mm",
		what, f64(m.bounds_max[0]), circumradius)

	// The head is a pure hex prism: its volume must hit the closed form to 0.1%.
	exact := 0.5 * math.sqrt(3.0) * s * s * spec.head_h_mm
	rel := math.abs(m.volume_mm3 - exact) / exact
	testing.expectf(t, rel < 0.001,
		"%s volume %.9f mm3 vs exact sqrt(3)/2*s^2*k = %.9f mm3 is %.5f%% off (budget 0.1%%)",
		what, m.volume_mm3, exact, rel * 100)
}

ftp_nut_head_parity_cases :: proc(t: ^testing.T, doc: ^ir.Document, alloc: mem.Allocator) {
	names := [4]string{"M3", "M6", "M8", "M12"}
	for name in names {
		spec, ok := ftp_named_fastener(t, name)
		if !ok {
			continue
		}
		ftp_nut_case(t, doc, spec, 32, alloc)
		ftp_head_case(t, doc, spec, alloc)
	}
}

ftp_thread_case :: proc(t: ^testing.T, doc: ^ir.Document, spec: Metric_Thread_Spec, alloc: mem.Allocator) {
	segs_per_turn := 32
	// A shaft long enough for real threads (>= 4 pitches) and a real grip (>= 2 d).
	length := max(spec.pitch_mm * 4.0, spec.major_mm * 2.0)
	what := fmt.tprintf("%s ISO 68-1 shaft", spec.name)
	m, fid, err := make_threaded_shaft_mesh(doc, what, spec.major_mm, spec.pitch_mm, length, segs_per_turn, alloc)
	defer mesh.mesh_destroy(&m)
	if !ftp_expect_solid(t, what, &m, fid, err) {
		return
	}

	r_major := spec.major_mm * 0.5
	r_minor := thread_minor_radius(spec.major_mm, spec.pitch_mm)
	minor_cylinder := math.PI * r_minor * r_minor * length
	major_cylinder := math.PI * r_major * r_major * length

	// Strictly between the two bounding cylinders: the thread relief must both
	// remove material from the major cylinder and keep it above the minor one.
	testing.expectf(t, m.volume_mm3 > minor_cylinder,
		"%s volume %.9f mm3 must exceed the minor cylinder %.9f mm3", what, m.volume_mm3, minor_cylinder)
	testing.expectf(t, m.volume_mm3 < major_cylinder,
		"%s volume %.9f mm3 must stay below the major cylinder %.9f mm3", what, m.volume_mm3, major_cylinder)

	// And it must be a real thread, not a plain cylinder: within 15% of the
	// mean-radius cylinder (the analytic centroid of the trapezoidal tooth).
	mean_r := 0.5 * (r_major + r_minor)
	mean_cylinder := math.PI * mean_r * mean_r * length
	rel := math.abs(m.volume_mm3 - mean_cylinder) / mean_cylinder
	testing.expectf(t, rel < 0.15,
		"%s volume %.9f mm3 vs mean-radius cylinder %.9f mm3 is %.4f%% off (budget 15%%)",
		what, m.volume_mm3, mean_cylinder, rel * 100)

	// Total Z span is exactly the shaft length, both ends flat and closed.
	span := f64(m.bounds_max[2]) - f64(m.bounds_min[2])
	testing.expectf(t, math.abs(span - length) <= 1e-2,
		"%s Z span %.9f mm must equal the shaft length %.4f mm", what, span, length)
	testing.expectf(t, math.abs(f64(m.bounds_min[2])) <= 1e-2,
		"%s bottom %.9f mm must sit on the origin plane", what, f64(m.bounds_min[2]))

	// The crest is the major radius with no overshoot, and the flat root must be
	// reached somewhere along the helix (ignoring the r=0 end-cap center poles).
	min_r := math.inf_f64(+1)
	max_r := 0.0
	for i in 0 ..< len(m.vx) {
		r := math.sqrt(f64(m.vx[i]) * f64(m.vx[i]) + f64(m.vy[i]) * f64(m.vy[i]))
		if r > 1e-4 {
			min_r = min(min_r, r)
		}
		max_r = max(max_r, r)
	}
	testing.expectf(t, math.abs(max_r - r_major) <= 1e-2,
		"%s crest radius %.9f mm must reach the major radius %.6f mm", what, max_r, r_major)
	testing.expectf(t, min_r >= r_minor - 1e-2,
		"%s root radius %.9f mm must not cut below the ISO 68-1 minor radius %.6f mm", what, min_r, r_minor)
	testing.expectf(t, min_r <= r_minor + 0.02 * (r_major - r_minor),
		"%s root radius %.9f mm must reach the ISO 68-1 minor radius %.6f mm (2%% of the flank depth)",
		what, min_r, r_minor)
}

ftp_thread_parity_cases :: proc(t: ^testing.T, doc: ^ir.Document, alloc: mem.Allocator) {
	names := [4]string{"M4", "M6", "M8", "M12"}
	for name in names {
		spec, ok := ftp_named_thread(t, name)
		if !ok {
			continue
		}
		ftp_thread_case(t, doc, spec, alloc)
	}
}

// ftp_invalid_case_suite drives every rejection path on the tracking allocator.
ftp_invalid_case_suite :: proc(t: ^testing.T, doc: ^ir.Document, alloc: mem.Allocator) {
	m8, ok := find_iso_fastener("M8")
	if !ok {
		testing.expect(t, false, "M8 must exist in ISO_METRIC_FASTENERS")
		return
	}

	// --- nil document is rejected before anything else ------------------------
	ftp_reject_nut(t, nil, m8, {}, 32, "nil document", alloc)
	ftp_reject_washer(t, nil, m8, {}, 48, "nil document", alloc)
	ftp_reject_head(t, nil, m8.across_flats_mm, m8.head_h_mm, {}, "nil document", alloc)
	ftp_reject_thread(t, nil, 8.0, 1.25, 16.0, 32, "nil document", alloc)

	// --- ISO 4032 hex nut: NaN / zero / negative / collapsed bore -------------
	bad := m8
	bad.across_flats_mm = 0
	ftp_reject_nut(t, doc, bad, {}, 32, "zero across-flats", alloc)

	bad = m8
	bad.nut_h_mm = -6.8
	ftp_reject_nut(t, doc, bad, {}, 32, "negative nut height", alloc)

	bad = m8
	bad.major_d_mm = math.nan_f64()
	ftp_reject_nut(t, doc, bad, {}, 32, "NaN major diameter", alloc)

	bad = m8
	bad.pitch_mm = math.inf_f64(+1)
	ftp_reject_nut(t, doc, bad, {}, 32, "infinite pitch", alloc)

	bad = m8
	bad.pitch_mm = 9.0
	ftp_reject_nut(t, doc, bad, {}, 32, "pitch above the major diameter", alloc)

	bad = m8
	bad.across_flats_mm = 1e-3
	ftp_reject_nut(t, doc, bad, {}, 32, "tap bore at or beyond the across-flats wall", alloc)

	ftp_reject_nut(t, doc, m8, {}, 4, "bore segments below the round-hole minimum", alloc)
	ftp_reject_nut(t, doc, m8, {}, FASTENER_MAX_SEGS + 1, "bore segments above the tessellation cap", alloc)
	ftp_reject_nut(t, doc, m8, {1.0e9, 0, 0}, 32, "origin beyond the representable range", alloc)
	ftp_reject_nut(t, doc, m8, {math.nan_f64(), 0, 0}, 32, "NaN origin axis", alloc)

	// --- ISO 7089 washer: od/id ordering, thickness, finiteness, segments -----
	bad = m8
	bad.washer_id_mm = bad.washer_od_mm
	ftp_reject_washer(t, doc, bad, {}, 48, "bore as large as the outer diameter", alloc)

	bad = m8
	bad.washer_id_mm = bad.washer_od_mm + 1.0
	ftp_reject_washer(t, doc, bad, {}, 48, "bore larger than the outer diameter", alloc)

	bad = m8
	bad.washer_id_mm = bad.washer_od_mm - 1e-6
	ftp_reject_washer(t, doc, bad, {}, 48, "annulus thinner than the snap-grid wall", alloc)

	bad = m8
	bad.washer_t_mm = 0
	ftp_reject_washer(t, doc, bad, {}, 48, "zero thickness", alloc)

	bad = m8
	bad.washer_t_mm = -1.6
	ftp_reject_washer(t, doc, bad, {}, 48, "negative thickness", alloc)

	bad = m8
	bad.washer_od_mm = math.inf_f64(+1)
	ftp_reject_washer(t, doc, bad, {}, 48, "infinite outer diameter", alloc)

	bad = m8
	bad.washer_id_mm = math.nan_f64()
	ftp_reject_washer(t, doc, bad, {}, 48, "NaN inner diameter", alloc)

	ftp_reject_washer(t, doc, m8, {}, 4, "segments below the round-annulus minimum", alloc)
	ftp_reject_washer(t, doc, m8, {}, FASTENER_MAX_SEGS + 1, "segments above the tessellation cap", alloc)
	ftp_reject_washer(t, doc, m8, {0, -1.0e9, 0}, 48, "origin beyond the representable range", alloc)

	// --- ISO 4017 hex head prism: simple dimension guards ---------------------
	ftp_reject_head(t, doc, -13.0, 5.3, {}, "negative across-flats", alloc)
	ftp_reject_head(t, doc, 13.0, 0.0, {}, "zero head height", alloc)
	ftp_reject_head(t, doc, 13.0, -5.3, {}, "negative head height", alloc)
	ftp_reject_head(t, doc, math.nan_f64(), 5.3, {}, "NaN across-flats", alloc)
	ftp_reject_head(t, doc, 13.0, -math.inf_f64(+1), {}, "negative infinite height", alloc)
	ftp_reject_head(t, doc, 13.0, 5.3, {0, 0, math.nan_f64()}, "NaN origin axis", alloc)

	// --- ISO 68-1 threaded shaft: generic / pitch / length / budget -----------
	m4, thread_ok := ftp_named_thread(t, "M4")
	if thread_ok {
		ftp_reject_thread(t, doc, math.nan_f64(), m4.pitch_mm, 8.0, 32, "NaN major diameter", alloc)
		ftp_reject_thread(t, doc, m4.major_mm, math.inf_f64(+1), 8.0, 32, "infinite pitch", alloc)
		ftp_reject_thread(t, doc, m4.major_mm, m4.pitch_mm, math.nan_f64(), 32, "NaN length", alloc)
		ftp_reject_thread(t, doc, 0.0, m4.pitch_mm, 8.0, 32, "zero major diameter", alloc)
		ftp_reject_thread(t, doc, -4.0, m4.pitch_mm, 8.0, 32, "negative major diameter", alloc)
		ftp_reject_thread(t, doc, m4.major_mm, 0.0, 8.0, 32, "zero pitch", alloc)
		ftp_reject_thread(t, doc, m4.major_mm, -0.7, 8.0, 32, "negative pitch", alloc)
		ftp_reject_thread(t, doc, m4.major_mm, 2.5, 8.0, 32, "pitch at or above half the major diameter", alloc)
		ftp_reject_thread(t, doc, m4.major_mm, m4.pitch_mm, 0.0, 32, "zero length", alloc)
		ftp_reject_thread(t, doc, m4.major_mm, m4.pitch_mm, -8.0, 32, "negative length", alloc)
		ftp_reject_thread(t, doc, m4.major_mm, m4.pitch_mm, 0.5, 32, "length shorter than one full pitch", alloc)
		ftp_reject_thread(t, doc, m4.major_mm, m4.pitch_mm, 8.0, 8, "segments per turn below the helix minimum", alloc)
		ftp_reject_thread(t, doc, m4.major_mm, m4.pitch_mm, 8.0, THREAD_MAX_SEGS_PER_TURN + 1, "segments per turn above the tessellation cap", alloc)
		ftp_reject_thread(t, doc, 8.0, 1.25, 2000.0, 32, "turns above the tessellation budget", alloc)
	}
}

// ---------------------------------------------------------------------------
// @(test) entry points. Each opens the tracking allocator, hands it to a helper
// that owns every allocation/cleanup pair, and only then asserts the balance.
// ---------------------------------------------------------------------------

@(test)
test_fastener_washer_closed_form_parity :: proc(t: ^testing.T) {
	tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tracker, context.allocator)
	alloc := mem.tracking_allocator(&tracker)

	doc: ir.Document
	ir.document_init(&doc, "ISO 7089 washer parity", allocator = alloc)

	ftp_washer_parity_cases(t, &doc, alloc)

	testing.expect_value(t, len(doc.features), 4)
	testing.expectf(t, len(doc.provenance) >= 16,
		"each accepted washer must record its body, both caps and both annulus walls, got %d entries", len(doc.provenance))

	ir.document_destroy(&doc)
	ftp_check_allocations(t, &tracker)
}

@(test)
test_fastener_hex_nut_and_head_parity :: proc(t: ^testing.T) {
	tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tracker, context.allocator)
	alloc := mem.tracking_allocator(&tracker)

	doc: ir.Document
	ir.document_init(&doc, "ISO 4032 / 4017 hex parity", allocator = alloc)

	ftp_nut_head_parity_cases(t, &doc, alloc)

	// Four nut + four head solids, each with exactly one feature record.
	testing.expect_value(t, len(doc.features), 8)
	for feature in doc.features {
		testing.expect_value(t, feature.kind, ir.Feature_Kind.Extrude)
		testing.expect(t, feature.id != 0, "every published hex feature must carry a nonzero id")
	}

	ir.document_destroy(&doc)
	ftp_check_allocations(t, &tracker)
}

@(test)
test_metric_thread_shaft_parity :: proc(t: ^testing.T) {
	tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tracker, context.allocator)
	alloc := mem.tracking_allocator(&tracker)

	doc: ir.Document
	ir.document_init(&doc, "ISO 68-1 thread parity", allocator = alloc)

	ftp_thread_parity_cases(t, &doc, alloc)

	testing.expect_value(t, len(doc.features), 4)
	for feature in doc.features {
		testing.expect_value(t, feature.kind, ir.Feature_Kind.Sweep)
	}

	ir.document_destroy(&doc)
	ftp_check_allocations(t, &tracker)
}

@(test)
test_fastener_and_thread_invalid_input_guards :: proc(t: ^testing.T) {
	tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tracker, context.allocator)
	alloc := mem.tracking_allocator(&tracker)

	doc: ir.Document
	ir.document_init(&doc, "fastener and thread rejects", allocator = alloc)

	ftp_invalid_case_suite(t, &doc, alloc)

	// Every invalid spec is rejected before the document is touched, so a run of
	// ~50 bad requests must leave zero features, provenance or dependencies.
	testing.expect_value(t, len(doc.features), 0)
	testing.expect_value(t, len(doc.provenance), 0)
	testing.expect_value(t, len(doc.prov_in_ids), 0)
	testing.expect_value(t, len(doc.feature_deps), 0)

	// The rejected paths must not have leaked a single byte either: every temp
	// loop, partial mesh and failed buffer allocation is released before return.
	ir.document_destroy(&doc)
	ftp_check_allocations(t, &tracker)
}
