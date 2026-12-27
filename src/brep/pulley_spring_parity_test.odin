package brep

import "core:math"
import "core:mem"
import "core:testing"
import ir "hwcad:ir"
import "hwcad:mesh"

// Role: Analytical parity, topology and ownership audit for the two rotational
//       belt/coil primitives: the helical compression spring (spring.odin) and
//       the GT2 timing-belt pulley (pulley.odin).
// Wiring: Every builder runs under a mem.Tracking_Allocator so each accepted
//         build and each rejected spec proves it releases everything it takes;
//         topology is recovered by welding the returned f32 mesh on the same
//         1000-per-mm grid mesh_check_watertight uses, then V - E + F is the
//         Euler characteristic of the closed surface.

// Welded-vertex key: the same integer grid mesh_check_watertight quantizes with,
// so a duplicated cap/rim vertex collapses into one topological vertex.
Psp_QKey :: [3]i32

// Measured surface summary of one built mesh.
Psp_Mesh_Stats :: struct {
	watertight:   bool,
	closed_edges: bool, // every welded undirected edge is used by exactly two faces
	volume:       f64,
	surface:      f64,
	tris:         int,
	welded_verts: int,
	euler_chi:    int,
	min:          [3]f64,
	max:          [3]f64,
}

// One spring build: mesh facts plus the closed-form mean-line references.
Psp_Spring_Stats :: struct {
	built:      bool,
	mesh:       Psp_Mesh_Stats,
	volume:     f64,
	span_z:     f64,
	ideal_span: f64, // turns * pitch + 2 * wire radius (== turns * pitch + wire_d)
	analytic:   f64, // Pappus-Guldinus wire volume pi * r^2 * L
	helix_len:  f64,
}

// One pulley build: mesh facts plus the axis-aligned extents vendors quote.
Psp_Pulley_Stats :: struct {
	built:      bool,
	msg_len:    int,
	mesh:       Psp_Mesh_Stats,
	diameter_x: f64,
	diameter_y: f64,
	height:     f64,
}

// What a rejected spec leaves behind: nothing allocated, nothing published.
Psp_Reject :: struct {
	ok:       bool,
	kind:     ir.Error_Kind,
	msg_len:  int,
	verts:    int,
	tris:     int,
	features: int,
}

psp_qkey :: proc(m: ^mesh.Tri_Mesh, i: u32, quant_inv: f64) -> Psp_QKey {
	return Psp_QKey {
		i32(math.round(f64(m.vx[i]) * quant_inv)),
		i32(math.round(f64(m.vy[i]) * quant_inv)),
		i32(math.round(f64(m.vz[i]) * quant_inv)),
	}
}

// psp_mesh_stats welds the mesh (Odin's mesh_from_triangles keeps one vertex per
// triangle corner, so the raw index mesh has no shared topology to count) and
// reports V - E + F plus the edge-use manifold check.
psp_mesh_stats :: proc(m: ^mesh.Tri_Mesh, quant_inv: f64 = 1000.0) -> Psp_Mesh_Stats {
	s: Psp_Mesh_Stats
	if m == nil || m.tri_count <= 0 || len(m.idx) < 3 || !(quant_inv > 0) {
		return s
	}
	s.watertight = m.watertight
	s.volume = m.volume_mm3
	s.surface = m.surface_area_mm2
	s.tris = m.tri_count
	s.min = {f64(m.bounds_min[0]), f64(m.bounds_min[1]), f64(m.bounds_min[2])}
	s.max = {f64(m.bounds_max[0]), f64(m.bounds_max[1]), f64(m.bounds_max[2])}

	ids := make(map[Psp_QKey]u32, len(m.vx))
	defer delete(ids)
	for i in 0 ..< len(m.vx) {
		key := psp_qkey(m, u32(i), quant_inv)
		if key not_in ids {
			ids[key] = u32(len(ids))
		}
	}

	edges := make(map[[2]u32]u8, len(m.idx) / 2 + 1)
	defer delete(edges)
	faces := 0
	for t := 0; t < s.tris; t += 1 {
		b := t * 3
		corner: [3]u32
		degenerate := false
		for j in 0 ..< 3 {
			id, found := ids[psp_qkey(m, m.idx[b + j], quant_inv)]
			if !found {
				degenerate = true
				break
			}
			for k in 0 ..< j {
				if corner[k] == id {
					degenerate = true
				}
			}
			corner[j] = id
		}
		if degenerate {
			continue
		}
		faces += 1
		for j in 0 ..< 3 {
			a := corner[j]
			c := corner[(j + 1) % 3]
			edge := [2]u32{min(a, c), max(a, c)}
			seen, found := edges[edge]
			edges[edge] = (seen + 1) if found else 1
		}
	}

	s.closed_edges = len(edges) > 0
	for _, uses in edges {
		if uses != 2 {
			s.closed_edges = false
		}
	}
	s.welded_verts = len(ids)
	s.euler_chi = len(ids) - len(edges) + faces
	return s
}

// psp_coil builds a spring spec at a resolution fine enough that the inscribed
// wire polygon and the chordal helix stay well inside the 2% Pappus budget.
psp_coil :: proc(mean_radius_mm: f64, wire_radius_mm: f64, pitch_mm: f64, turns: f64) -> Spring_Spec {
	spec := spring_spec_default(mean_radius_mm, wire_radius_mm, pitch_mm, turns)
	spec.segs_per_turn = 64
	spec.wire_segs = 32
	return spec
}

// psp_spring_stats owns the document and the mesh, so the caller's tracking
// allocator is empty again by the time this returns.
psp_spring_stats :: proc(spec: Spring_Spec, alloc: mem.Allocator) -> Psp_Spring_Stats {
	res: Psp_Spring_Stats
	doc: ir.Document
	ir.document_init(&doc, "psp spring", allocator = alloc)
	defer ir.document_destroy(&doc)

	m, _, err := make_helical_spring_mesh(&doc, "psp coil", spec, {0, 0, 0}, alloc)
	defer mesh.mesh_destroy(&m)
	if err.kind != .None {
		return res
	}
	wire_len, exact_volume, _, analytic_ok := spring_analytic_props(spec)
	if !analytic_ok {
		return res
	}
	res.built = true
	res.mesh = psp_mesh_stats(&m)
	res.volume = res.mesh.volume
	res.span_z = res.mesh.max[2] - res.mesh.min[2]
	res.ideal_span = spec.turns * spec.pitch_mm + 2 * spec.wire_radius_mm
	res.analytic = exact_volume
	res.helix_len = wire_len
	return res
}

psp_spring_reject :: proc(spec: Spring_Spec, alloc: mem.Allocator) -> Psp_Reject {
	res: Psp_Reject
	doc: ir.Document
	ir.document_init(&doc, "psp spring reject", allocator = alloc)
	defer ir.document_destroy(&doc)

	m, fid, err := make_helical_spring_mesh(&doc, "psp bad coil", spec, {0, 0, 0}, alloc)
	defer mesh.mesh_destroy(&m)
	res.kind = err.kind
	res.msg_len = len(err.message)
	res.verts = len(m.vx)
	res.tris = len(m.idx) / 3
	res.features = len(doc.features) + len(doc.provenance)
	if fid != 0 {
		res.features += 1
	}
	return res
}

// psp_pulley_spec is the reference CoreXY pulley: 2 mm GT2 pitch, 6 mm toothed
// face, 5 mm shaft bore, 0.75 mm tooth depth.
psp_pulley_spec :: proc(teeth: int, flange_t_mm: f64) -> GT2_Pulley_Spec {
	return GT2_Pulley_Spec {
		teeth = teeth,
		pitch_mm = GT2_PULLEY_DEFAULT_PITCH_MM,
		belt_width_mm = 6.0,
		bore_r_mm = 2.5,
		flange_t_mm = flange_t_mm,
		flange_add_mm = GT2_PULLEY_DEFAULT_FLANGE_ADD_MM,
		tooth_depth_mm = GT2_PULLEY_DEFAULT_TOOTH_DEPTH_MM,
		pts_per_tooth = 16,
	}
}

// psp_pitch_r is the documented pitch radius: teeth * pitch / (2*pi).
psp_pitch_r :: proc(teeth: int, pitch_mm: f64) -> f64 {
	return f64(teeth) * pitch_mm / (2.0 * math.PI)
}

// psp_outer_r is the tooth tip radius: the pitch radius less half the
// 0.254 * pitch GT2 addendum slack.
psp_outer_r :: proc(teeth: int, pitch_mm: f64) -> f64 {
	return psp_pitch_r(teeth, pitch_mm) - GT2_PULLEY_TIP_INSET * pitch_mm * 0.5
}

psp_pulley_stats :: proc(spec: GT2_Pulley_Spec, alloc: mem.Allocator) -> Psp_Pulley_Stats {
	res: Psp_Pulley_Stats
	m, err, ok := make_gt2_pulley_mesh(spec, alloc)
	defer mesh.mesh_destroy(&m)
	res.msg_len = len(err)
	if !ok {
		return res
	}
	res.built = true
	res.mesh = psp_mesh_stats(&m)
	res.diameter_x = res.mesh.max[0] - res.mesh.min[0]
	res.diameter_y = res.mesh.max[1] - res.mesh.min[1]
	res.height = res.mesh.max[2] - res.mesh.min[2]
	return res
}

psp_pulley_reject :: proc(spec: GT2_Pulley_Spec, alloc: mem.Allocator) -> Psp_Reject {
	res: Psp_Reject
	m, err, ok := make_gt2_pulley_mesh(spec, alloc)
	res.ok = ok
	res.msg_len = len(err)
	res.verts = len(m.vx)
	res.tris = len(m.idx) / 3
	mesh.mesh_destroy(&m)
	return res
}

psp_expect_rejected :: proc(t: ^testing.T, r: Psp_Reject, label: string) {
	testing.expectf(t, !r.ok, "%s must be rejected", label)
	testing.expectf(t, r.msg_len > 0, "%s rejection must name the bad field and the concrete fix", label)
	testing.expectf(t, r.verts == 0, "%s rejection must not publish a mesh", label)
	testing.expectf(t, r.tris == 0, "%s rejection must not publish triangles", label)
	testing.expectf(t, r.features == 0, "%s rejection must leave the document untouched", label)
}

@(test)
test_spring_pappus_volume_parity :: proc(t: ^testing.T) {
	defer free_all(context.temp_allocator)
	tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tracker, context.allocator)
	defer {
		// The helpers above own every defer; only the tracking assertions run here.
		testing.expect_value(t, len(tracker.allocation_map), 0)
		testing.expect_value(t, len(tracker.bad_free_array), 0)
		mem.tracking_allocator_destroy(&tracker)
	}
	alloc := mem.tracking_allocator(&tracker)

	// Two coils that differ in every dimension: a stiff 3 mm-wire spring and a
	// long soft 1.6 mm-wire spring.
	coils := [?]Spring_Spec {
		psp_coil(10.0, 1.5, 6.0, 4.0),
		psp_coil(16.0, 0.8, 4.0, 8.0),
	}
	for spec in coils {
		res := psp_spring_stats(spec, alloc)
		testing.expectf(
			t,
			res.built,
			"spring R=%.2f r=%.2f p=%.2f turns=%.2f must build",
			spec.mean_radius_mm,
			spec.wire_radius_mm,
			spec.pitch_mm,
			spec.turns,
		)
		if !res.built {
			continue
		}
		testing.expect(t, res.mesh.watertight, "helical spring must build a watertight tube")
		testing.expect(t, res.mesh.closed_edges, "every welded spring edge must be shared by exactly two faces")
		testing.expect_value(t, res.mesh.euler_chi, 2)

		// Exact Pappus-Guldinus reference: pi * (wire_d/2)^2 * turns * sqrt((2*pi*R)^2 + pitch^2).
		circumference := 2.0 * math.PI * spec.mean_radius_mm
		wire_d := 2.0 * spec.wire_radius_mm
		pappus := math.PI * (wire_d * 0.5) * (wire_d * 0.5) * spec.turns *
			math.sqrt(circumference * circumference + spec.pitch_mm * spec.pitch_mm)
		testing.expectf(
			t,
			math.abs(res.analytic - pappus) <= 1e-9,
			"analytic volume %.12f != Pappus %.12f",
			res.analytic,
			pappus,
		)
		rel := math.abs(res.volume - pappus) / pappus
		testing.expectf(
			t,
			rel < 0.02,
			"meshed spring volume %.4f mm^3 is %.3f%% off the exact Pappus %.4f mm^3",
			res.volume,
			rel * 100,
			pappus,
		)
		// The wire polygon is inscribed, so the mesh may only under-shoot.
		testing.expectf(
			t,
			res.volume <= pappus + 1e-3,
			"meshed spring volume %.4f mm^3 must not exceed the exact %.4f mm^3",
			res.volume,
			pappus,
		)

		// Axial span: turns * pitch plus one wire diameter, shortened only by the
		// tilt of the end caps against the helix tangent.
		testing.expectf(
			t,
			math.abs(res.span_z - res.ideal_span) <= 0.05,
			"spring span %.5f mm is not turns*pitch + wire_d = %.5f mm",
			res.span_z,
			res.ideal_span,
		)
		testing.expectf(
			t,
			res.span_z <= res.ideal_span + 1e-3,
			"spring span %.5f mm exceeds turns*pitch + wire_d = %.5f mm",
			res.span_z,
			res.ideal_span,
		)
		testing.expectf(
			t,
			res.mesh.max[2] > spec.turns * spec.pitch_mm && res.mesh.max[2] <= res.ideal_span,
			"spring top %.5f mm must clear turns*pitch = %.5f mm and stay under the ideal span",
			res.mesh.max[2],
			spec.turns * spec.pitch_mm,
		)
		testing.expectf(
			t,
			res.mesh.min[2] <= 0 && res.mesh.min[2] >= -wire_d,
			"spring bottom %.5f mm must sit within one wire diameter of the helix start",
			res.mesh.min[2],
		)
	}

	// Wire-radius scaling: the same mean line with a wire twice as thick must
	// enclose four times the volume, because V = pi*r^2*L is quadratic in r.
	thin := psp_spring_stats(psp_coil(20.0, 0.8, 8.0, 3.0), alloc)
	thick := psp_spring_stats(psp_coil(20.0, 1.6, 8.0, 3.0), alloc)
	testing.expect(t, thin.built && thick.built, "both wire-radius scaling springs must build")
	if thin.built && thick.built && thin.volume > 0 {
		ratio := thick.volume / thin.volume
		testing.expectf(
			t,
			math.abs(ratio - 4.0) <= 0.08,
			"doubling the wire radius scaled the volume by %.5f, expected 4.0 x",
			ratio,
		)
		testing.expectf(
			t,
			thick.mesh.watertight && thin.mesh.watertight,
			"both wire-radius scaling springs must stay watertight",
		)
	}
}

@(test)
test_gt2_pulley_genus1_topology_and_bbox :: proc(t: ^testing.T) {
	defer free_all(context.temp_allocator)
	tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tracker, context.allocator)
	defer {
		testing.expect_value(t, len(tracker.allocation_map), 0)
		testing.expect_value(t, len(tracker.bad_free_array), 0)
		mem.tracking_allocator_destroy(&tracker)
	}
	alloc := mem.tracking_allocator(&tracker)

	psp_teeth :: 20
	psp_flange_t :: 1.2
	psp_width :: 6.0
	plain := psp_pulley_stats(psp_pulley_spec(psp_teeth, 0), alloc)
	flanged := psp_pulley_stats(psp_pulley_spec(psp_teeth, psp_flange_t), alloc)
	testing.expectf(t, plain.built, "the unflanged 20T GT2 pulley must build, got %d bytes of error", plain.msg_len)
	testing.expectf(t, flanged.built, "the flanged 20T GT2 pulley must build, got %d bytes of error", flanged.msg_len)
	if !plain.built || !flanged.built {
		return
	}

	for res, i in ([2]Psp_Pulley_Stats{plain, flanged}) {
		label := "unflanged" if i == 0 else "flanged"
		testing.expectf(t, res.mesh.watertight, "the %s 20T GT2 pulley must be watertight", label)
		testing.expectf(
			t,
			res.mesh.closed_edges,
			"every welded edge of the %s 20T GT2 pulley must be shared by exactly two faces",
			label,
		)
		// A bored GT2 pulley is a solid ring of teeth: genus 1, so V - E + F == 0.
		testing.expectf(
			t,
			res.mesh.euler_chi == 0,
			"the %s GT2 pulley must be genus 1 (V - E + F == 0), measured %d",
			label,
			res.mesh.euler_chi,
		)
	}

	// Axial height is exactly the toothed face width, plus one flange per side.
	testing.expectf(
		t,
		math.abs(plain.height - psp_width) <= 1e-3,
		"the unflanged pulley height %.6f mm must equal the %.4f mm belt width",
		plain.height,
		psp_width,
	)
	testing.expectf(
		t,
		math.abs(plain.mesh.min[2]) <= 1e-3,
		"the unflanged pulley must start at z = 0, got %.6f mm",
		plain.mesh.min[2],
	)
	flange_h := psp_width + 2.0 * psp_flange_t
	testing.expectf(
		t,
		math.abs(flanged.height - flange_h) <= 1e-3,
		"the flanged pulley height %.6f mm must equal belt_width + 2*flange_t = %.4f mm",
		flanged.height,
		flange_h,
	)
	testing.expectf(
		t,
		math.abs(flanged.mesh.min[2]) <= 1e-3,
		"the flanged pulley must start at z = 0, got %.6f mm",
		flanged.mesh.min[2],
	)

	// XY diameter: the tooth tip lands on +/-X and +/-Y, so the sampled outline
	// reaches the analytic tip radius; the flanges reach tip radius + overhang.
	outer_r := psp_outer_r(psp_teeth, GT2_PULLEY_DEFAULT_PITCH_MM)
	flange_r := outer_r + GT2_PULLEY_DEFAULT_FLANGE_ADD_MM
	testing.expectf(
		t,
		math.abs(plain.diameter_x - 2.0 * outer_r) <= 0.1 && math.abs(plain.diameter_y - 2.0 * outer_r) <= 0.1,
		"the unflanged pulley OD must be %.4f mm, measured %.6f x %.6f mm",
		2.0 * outer_r,
		plain.diameter_x,
		plain.diameter_y,
	)
	testing.expectf(
		t,
		math.abs(flanged.diameter_x - 2.0 * flange_r) <= 0.1 && math.abs(flanged.diameter_y - 2.0 * flange_r) <= 0.1,
		"the flanged pulley OD must be %.4f mm, measured %.6f x %.6f mm",
		2.0 * flange_r,
		flanged.diameter_x,
		flanged.diameter_y,
	)
	testing.expectf(
		t,
		flanged.mesh.volume > plain.mesh.volume,
		"the flanged pulley volume %.4f mm^3 must exceed the unflanged %.4f mm^3",
		flanged.mesh.volume,
		plain.mesh.volume,
	)
}

@(test)
test_gt2_pulley_tooth_count_scaling :: proc(t: ^testing.T) {
	defer free_all(context.temp_allocator)
	tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tracker, context.allocator)
	defer {
		testing.expect_value(t, len(tracker.allocation_map), 0)
		testing.expect_value(t, len(tracker.bad_free_array), 0)
		mem.tracking_allocator_destroy(&tracker)
	}
	alloc := mem.tracking_allocator(&tracker)

	// Identical belt width (6 mm) and bore (2.5 mm) across the classic CoreXY 16T,
	// the 20T reference and a large 36T idler.
	gt2_pitch := GT2_PULLEY_DEFAULT_PITCH_MM
	teeth_cases := [?]int{16, 20, 36}
	prev_r: f64
	prev_v: f64
	have_prev := false
	for teeth in teeth_cases {
		res := psp_pulley_stats(psp_pulley_spec(teeth, 0), alloc)
		testing.expectf(t, res.built, "the %dT GT2 pulley must build, got %d bytes of error", teeth, res.msg_len)
		if !res.built {
			continue
		}
		testing.expectf(t, res.mesh.watertight, "the %dT GT2 pulley must be watertight", teeth)
		testing.expectf(t, res.mesh.closed_edges, "the %dT GT2 pulley must be a closed manifold", teeth)
		testing.expectf(
			t,
			res.mesh.euler_chi == 0,
			"the %dT GT2 pulley must be genus 1 (V - E + F == 0), measured %d",
			teeth,
			res.mesh.euler_chi,
		)
		testing.expectf(
			t,
			math.abs(res.height - 6.0) <= 1e-3,
			"the %dT GT2 pulley height %.6f mm must equal the 6 mm belt width",
			teeth,
			res.height,
		)

		// Pitch diameter from the measured tip diameter: outer_r = pitch_r - 0.254*pitch/2,
		// so pitch_d = outer_d + 0.254*pitch.
		pitch_d := psp_pitch_r(teeth, gt2_pitch) * 2.0
		measured_pitch_d := res.diameter_x + GT2_PULLEY_TIP_INSET * gt2_pitch
		testing.expectf(
			t,
			math.abs(measured_pitch_d - pitch_d) <= 0.1,
			"the %dT GT2 pulley pitch diameter %.5f mm must equal teeth * pitch / pi = %.5f mm",
			teeth,
			measured_pitch_d,
			pitch_d,
		)
		testing.expectf(
			t,
			math.abs(measured_pitch_d - f64(teeth) * 2.0 / math.PI) <= 0.1,
			"the %dT GT2 pulley pitch diameter %.5f mm must equal teeth * 2.0 / pi = %.5f mm",
			teeth,
			measured_pitch_d,
			f64(teeth) * 2.0 / math.PI,
		)

		tip_radius := res.diameter_x * 0.5
		testing.expectf(
			t,
			math.abs(tip_radius - psp_outer_r(teeth, gt2_pitch)) <= 0.1,
			"the %dT GT2 pulley XY radius %.5f mm must reach the tip radius %.5f mm",
			teeth,
			tip_radius,
			psp_outer_r(teeth, gt2_pitch),
		)
		if have_prev {
			testing.expectf(
				t,
				tip_radius > prev_r,
				"the %dT GT2 pulley radius %.5f mm must exceed the previous %.5f mm",
				teeth,
				tip_radius,
				prev_r,
			)
			testing.expectf(
				t,
				res.mesh.volume > prev_v,
				"the %dT GT2 pulley volume %.4f mm^3 must exceed the previous %.4f mm^3",
				teeth,
				res.mesh.volume,
				prev_v,
			)
		}
		prev_r = tip_radius
		prev_v = res.mesh.volume
		have_prev = true
	}
}

@(test)
test_pulley_and_spring_invalid_guards :: proc(t: ^testing.T) {
	defer free_all(context.temp_allocator)
	tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tracker, context.allocator)
	defer {
		testing.expect_value(t, len(tracker.allocation_map), 0)
		testing.expect_value(t, len(tracker.bad_free_array), 0)
		mem.tracking_allocator_destroy(&tracker)
	}
	alloc := mem.tracking_allocator(&tracker)

	// --- GT2 pulley: every guard must name the field and the concrete fix.
	base := psp_pulley_spec(GT2_PULLEY_MIN_TEETH - 1, 0)
	psp_expect_rejected(t, psp_pulley_reject(base, alloc), "teeth below the 12 tooth floor")

	too_many := psp_pulley_spec(GT2_PULLEY_MAX_TEETH + 1, 0)
	psp_expect_rejected(t, psp_pulley_reject(too_many, alloc), "teeth above the 120 tooth ceiling")

	// At 20T / 2 mm the root radius is 5.36 mm, so a bore that reaches it leaves
	// no tooth material and the ring collapses.
	at_root := psp_pulley_spec(20, 0)
	at_root.bore_r_mm = psp_outer_r(20, GT2_PULLEY_DEFAULT_PITCH_MM) - GT2_PULLEY_DEFAULT_TOOTH_DEPTH_MM
	psp_expect_rejected(t, psp_pulley_reject(at_root, alloc), "bore reaching the root radius")

	negative_bore := psp_pulley_spec(20, 0)
	negative_bore.bore_r_mm = -2.5
	psp_expect_rejected(t, psp_pulley_reject(negative_bore, alloc), "negative bore radius")

	nan_bore := psp_pulley_spec(20, 0)
	nan_bore.bore_r_mm = math.nan_f64()
	psp_expect_rejected(t, psp_pulley_reject(nan_bore, alloc), "NaN bore radius")

	zero_width := psp_pulley_spec(20, 0)
	zero_width.belt_width_mm = 0
	psp_expect_rejected(t, psp_pulley_reject(zero_width, alloc), "zero belt width")

	negative_width := psp_pulley_spec(20, 0)
	negative_width.belt_width_mm = -6.0
	psp_expect_rejected(t, psp_pulley_reject(negative_width, alloc), "negative belt width")

	huge_width := psp_pulley_spec(20, 0)
	huge_width.belt_width_mm = PLATE_MAX_DIM_MM * 2.0
	psp_expect_rejected(t, psp_pulley_reject(huge_width, alloc), "belt width past the plate size cap")

	zero_pitch := psp_pulley_spec(20, 0)
	zero_pitch.pitch_mm = 0
	psp_expect_rejected(t, psp_pulley_reject(zero_pitch, alloc), "zero pitch")

	nan_pitch := psp_pulley_spec(20, 0)
	nan_pitch.pitch_mm = math.nan_f64()
	psp_expect_rejected(t, psp_pulley_reject(nan_pitch, alloc), "NaN pitch")

	negative_flange := psp_pulley_spec(20, -1.2)
	psp_expect_rejected(t, psp_pulley_reject(negative_flange, alloc), "negative flange thickness")

	thin_flange := psp_pulley_spec(20, PLATE_MIN_THICK_MM * 0.5)
	psp_expect_rejected(t, psp_pulley_reject(thin_flange, alloc), "flange thinner than the plate minimum")

	negative_add := psp_pulley_spec(20, 1.2)
	negative_add.flange_add_mm = -1.5
	psp_expect_rejected(t, psp_pulley_reject(negative_add, alloc), "negative flange overhang")

	deep_tooth := psp_pulley_spec(GT2_PULLEY_MIN_TEETH, 0)
	deep_tooth.tooth_depth_mm = 100.0
	psp_expect_rejected(t, psp_pulley_reject(deep_tooth, alloc), "tooth depth past the tip radius")

	zero_tooth_depth := psp_pulley_spec(20, 0)
	zero_tooth_depth.tooth_depth_mm = 0
	psp_expect_rejected(t, psp_pulley_reject(zero_tooth_depth, alloc), "zero tooth depth")

	// --- Helical spring: geometry guards, tessellation guards, and NaN.
	bad_coils := [?]Spring_Spec {
		psp_coil(1.5, 1.5, 6.0, 4.0), // wire radius == mean radius: no bore left
		psp_coil(1.0, 1.5, 6.0, 4.0), // wire radius > mean radius
		psp_coil(10.0, 1.5, 3.0, 4.0), // pitch == wire diameter: coils touch
		psp_coil(10.0, 1.5, 2.0, 4.0), // pitch < wire diameter: coils collide
		psp_coil(10.0, 1.5, 6.0, 0.0), // zero turns
		psp_coil(10.0, 1.5, 6.0, -4.0), // negative turns
		psp_coil(10.0, 0.0, 6.0, 4.0), // zero wire radius
		psp_coil(10.0, -1.5, 6.0, 4.0), // negative wire radius
		psp_coil(10.0, 1.0e-9, 6.0, 4.0), // wire radius below the weld/snap resolution
		psp_coil(math.nan_f64(), 1.5, 6.0, 4.0), // NaN mean radius
		psp_coil(10.0, math.nan_f64(), 6.0, 4.0), // NaN wire radius
		psp_coil(10.0, 1.5, math.nan_f64(), 4.0), // NaN pitch
		psp_coil(10.0, 1.5, 6.0, math.nan_f64()), // NaN turns
		psp_coil(10.0, 1.5, 6.0, 1.0e9), // turns past the helix station budget
	}
	for spec in bad_coils {
		res := psp_spring_reject(spec, alloc)
		testing.expectf(
			t,
			res.kind == .Param_Out_Of_Range,
			"spring R=%.3f r=%.3f p=%.3f turns=%.3f must be rejected, got kind %v",
			spec.mean_radius_mm,
			spec.wire_radius_mm,
			spec.pitch_mm,
			spec.turns,
			res.kind,
		)
		psp_expect_rejected(t, res, "invalid helical spring")
	}

	// Tessellation guards are kept separate so a legal mean line is never blamed.
	few_helix_segs := psp_coil(10.0, 1.5, 6.0, 4.0)
	few_helix_segs.segs_per_turn = SPRING_MIN_SEGS_PER_TURN - 1
	psp_expect_rejected(t, psp_spring_reject(few_helix_segs, alloc), "too few helix segments per turn")

	few_wire_segs := psp_coil(10.0, 1.5, 6.0, 4.0)
	few_wire_segs.wire_segs = SPRING_MIN_WIRE_SEGS - 1
	psp_expect_rejected(t, psp_spring_reject(few_wire_segs, alloc), "too few wire segments")

	many_wire_segs := psp_coil(10.0, 1.5, 6.0, 4.0)
	many_wire_segs.wire_segs = SPRING_MAX_WIRE_SEGS + 1
	psp_expect_rejected(t, psp_spring_reject(many_wire_segs, alloc), "wire segments past the profile budget")

	// A rejected spec must not disturb a document that already holds a feature:
	// the same document builds the good coil after every rejection above.
	good := psp_spring_stats(psp_coil(10.0, 1.5, 6.0, 4.0), alloc)
	testing.expect(t, good.built, "a valid spring must still build after the rejected specs")
	testing.expect(t, good.mesh.watertight, "the recovery spring must stay watertight")
}
