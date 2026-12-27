package brep

import "core:math"
import "core:mem"
import "core:testing"

import "hwcad:dfm"
import "hwcad:mesh"
import p21 "hwcad:step_p21"

// Role:   Tests for the exact planar lipped C-channel (14 PLANE faces) and right-triangle
//         angle gusset (5 PLANE faces) builders: exact volume/surface area, validator
//         acceptance, STEP export -> p21.parse -> tessellate_step_file parity (0 skipped,
//         14/5 planes) with welded binary STL watertightness, Euler/genus-zero plus
//         rigid-transform invariance, DFM v2 molding pull-axis preference (zero undercut
//         along the extrusion axis), and invalid-input guards.
// Wiring: tbrep_make_c_channel / tbrep_make_angle_gusset / tbrep_c_channel_volume /
//         tbrep_angle_gusset_volume / tbrep_angle_gusset_area -> tbrep_validate_solid /
//         tbrep_analytic_volume / tbrep_euler_check / tbrep_translate / tbrep_rotate_z, and
//         export_tbrep_solid_step -> p21.parse -> tessellate_step_file -> binary STL weld
//         -> BVH -> DFM v2 report.
// Note:   Every helper owns its `defer`s, so each @(test) only checks one
//         mem.Tracking_Allocator once the work has returned.

// ---------------------------------------------------------------------------------------------
// Helpers
// ---------------------------------------------------------------------------------------------

// Diffs the live allocation map after the test's own defers have run and reports each survivor.
@(private = "file")
tbcc_check_leaks :: proc(t: ^testing.T, track: ^mem.Tracking_Allocator) {
	testing.expectf(
		t,
		len(track.allocation_map) == 0 && len(track.bad_free_array) == 0,
		"tbcc: expected 0 leaks/bad frees, got %v leaks and %v bad frees",
		len(track.allocation_map),
		len(track.bad_free_array),
	)
	for _, entry in track.allocation_map {
		testing.expectf(t, false, "tbcc: leaked %v bytes allocated at %v", entry.size, entry.location)
	}
	for entry in track.bad_free_array {
		testing.expectf(t, false, "tbcc: bad free of %v from %v", entry.memory, entry.location)
	}
}

// Requires a valid closed genus-0 half-edge mesh (Euler characteristic 2).
@(private = "file")
tbcc_expect_euler_genus_zero :: proc(t: ^testing.T, s: ^TBRep_Solid, label: string, alloc: mem.Allocator) {
	summary := tbrep_euler_check(s, 16, 1e-4, alloc)
	testing.expectf(t, summary.valid, "%s: expected a valid half-edge mesh: %s", label, summary.message)
	testing.expectf(
		t,
		summary.euler_chi == 2,
		"%s: Euler characteristic %d, want 2 (V=%d E=%d F=%d; %s)",
		label,
		summary.euler_chi,
		summary.vertices,
		summary.edges,
		summary.faces,
		summary.message,
	)
	testing.expectf(
		t,
		summary.genus == 0,
		"%s: genus %d, want 0 (chi=%d; %s)",
		label,
		summary.genus,
		summary.euler_chi,
		summary.message,
	)
}

// Serializes `s`, parses and tessellates the exported document. The returned mesh is owned by
// the caller (`defer mesh.mesh_destroy`); the p21.File and STEP text are released here.
@(private = "file")
tbcc_roundtrip :: proc(
	t: ^testing.T,
	s: ^TBRep_Solid,
	grid: int,
	tag: string,
	alloc: mem.Allocator,
) -> (
	m: mesh.Tri_Mesh,
	stats: STEP_Tess_Stats,
	ok: bool,
) {
	step, export_ok := export_tbrep_solid_step(s, alloc)
	defer {
		if len(step) > 0 {
			delete(step, alloc)
		}
	}
	testing.expectf(t, export_ok, "%s: export_tbrep_solid_step rejected the solid", tag)
	if !export_ok {
		return {}, {}, false
	}

	f: p21.File
	perr := p21.parse(transmute([]byte)step, &f, alloc)
	defer p21.file_destroy(&f)
	testing.expectf(t, perr.message == "", "%s: STEP parse failed at line %v: %v", tag, perr.line, perr.message)
	if perr.message != "" {
		return {}, {}, false
	}

	tess_ok: bool
	m, stats, tess_ok = tessellate_step_file(&f, grid, alloc)
	testing.expectf(t, tess_ok, "%s: tessellate_step_file rejected the exported document", tag)
	if !tess_ok {
		mesh.mesh_destroy(&m)
		return {}, {}, false
	}
	testing.expectf(t, m.tri_count > 0, "%s: tessellated mesh has no triangles", tag)
	return m, stats, true
}

// Encodes the tessellated mesh as binary STL, reloads it with welding, and checks that the
// welded shell has no open, non-manifold, or inconsistently oriented edges.
@(private = "file")
tbcc_expect_welded_stl_watertight :: proc(
	t: ^testing.T,
	m: ^mesh.Tri_Mesh,
	tag: string,
	alloc: mem.Allocator,
) {
	stl_bytes := mesh.stl_encode_binary(m, tag, alloc)
	defer delete(stl_bytes, alloc)
	welded, wmsg, wok := mesh.stl_load_bytes(stl_bytes, alloc, true)
	testing.expectf(t, wok, "%s: welded STL reload failed: %s", tag, wmsg)
	if !wok {
		return
	}
	defer mesh.mesh_destroy(&welded)
	testing.expectf(t, welded.watertight, "%s: reloaded binary STL must be watertight", tag)
	topo := mesh.mesh_analyze_topology(&welded, 0.01, alloc)
	testing.expectf(
		t,
		topo.boundary_edges == 0 && topo.non_manifold_edges == 0 && topo.inconsistent_edges == 0,
		"%s: STL not manifold at 1e-2 mm (open=%v nonman=%v incon=%v tris=%v vol=%.3f)",
		tag,
		topo.boundary_edges,
		topo.non_manifold_edges,
		topo.inconsistent_edges,
		welded.tri_count,
		welded.volume_mm3,
	)
}

// Runs the full TBRep -> AP242 STEP -> parse -> tessellate -> welded STL -> BVH -> DFM v2
// molding pipeline for one solid. All intermediate geometry is released here; the caller owns
// the returned report and must release it with dfm.v2_report_destroy.
@(private = "file")
tbcc_run_molding_dfm_v2 :: proc(
	t: ^testing.T,
	s: ^TBRep_Solid,
	alloc: mem.Allocator,
) -> (
	rep: dfm.V2_Report,
	stats: STEP_Tess_Stats,
) {
	step, export_ok := export_tbrep_solid_step(s, alloc)
	testing.expectf(t, export_ok, "tbcc: export_tbrep_solid_step rejected the solid")
	if !export_ok {
		if len(step) > 0 {
			delete(step, alloc)
		}
		return
	}
	// p21.File borrows `step` as its source buffer, so the STEP text must outlive file_destroy:
	// the later `defer p21.file_destroy` runs first (LIFO), then this delete releases the text.
	defer delete(step, alloc)

	f: p21.File
	perr := p21.parse(transmute([]byte)step, &f, alloc)
	defer p21.file_destroy(&f)
	testing.expectf(t, perr.message == "", "tbcc: STEP parse failed at line %v: %v", perr.line, perr.message)
	if perr.message != "" {
		return
	}

	tess_m, tess_stats, tess_ok := tessellate_step_file(&f, 16, alloc)
	stats = tess_stats
	testing.expectf(t, tess_ok, "tbcc: tessellate_step_file rejected the exported document")
	if !tess_ok {
		mesh.mesh_destroy(&tess_m)
		return
	}
	defer mesh.mesh_destroy(&tess_m)
	testing.expectf(t, tess_m.tri_count > 0, "tbcc: tessellated mesh has no triangles")
	if tess_m.tri_count <= 0 {
		return
	}

	stl_bytes := mesh.stl_encode_binary(&tess_m, "tbcc", alloc)
	defer delete(stl_bytes, alloc)
	welded, weld_msg, weld_ok := mesh.stl_load_bytes(stl_bytes, alloc, true)
	testing.expectf(t, weld_ok, "tbcc: welded STL reload failed: %s", weld_msg)
	if !weld_ok {
		mesh.mesh_destroy(&welded)
		return
	}
	defer mesh.mesh_destroy(&welded)
	testing.expectf(t, welded.tri_count > 0, "tbcc: welded mesh has no triangles")
	testing.expectf(t, welded.watertight, "tbcc: welded STL must be watertight")
	if welded.tri_count <= 0 {
		return
	}

	bvh := mesh.bvh_build(&welded, alloc)
	defer mesh.bvh_destroy(&bvh)

	thick := dfm.sample_wall_thickness_stats(
		&welded,
		&bvh,
		dfm.DEFAULT_CONFIG.max_thickness_rays,
		alloc,
	)
	defer delete(thick.samples, alloc)

	v1_report, v1_metrics := dfm.check_v1_metrics(
		&welded,
		&bvh,
		.Molding,
		dfm.DEFAULT_CONFIG,
		dfm.DEFAULT_V1_CONFIG,
		alloc,
	)
	defer dfm.destroy_v1_report(&v1_report)

	rep = dfm.check_v2(&welded, &bvh, .Molding, thick, v1_metrics, dfm.DEFAULT_V2_CONFIG, alloc)
	return
}

// ---------------------------------------------------------------------------------------------
// 1. Lipped C-channel: exact closed-form volume, validation, Euler/genus-zero, STEP
//    export/tessellation (0 skipped, 14 planes) and welded binary STL watertightness for
//    length=60, width=40, height=30, lip=8, t=3.
// ---------------------------------------------------------------------------------------------

@(test)
test_tbcc_c_channel_exact_and_export :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	mem.tracking_allocator_init(&track, context.allocator)
	alloc := mem.tracking_allocator(&track)
	defer {
		tbcc_check_leaks(t, &track)
		mem.tracking_allocator_destroy(&track)
	}

	LENGTH :: 60.0
	WIDTH :: 40.0
	HEIGHT :: 30.0
	LIP :: 8.0
	T :: 3.0

	s, made := tbrep_make_c_channel("tbcc_c_channel", {0, 0, 0}, LENGTH, WIDTH, HEIGHT, LIP, T, alloc)
	testing.expect(t, made, "tbcc_c_channel: tbrep_make_c_channel failed")
	if !made {
		return
	}
	defer tbrep_destroy(&s)

	testing.expectf(t, len(s.faces) == 14, "tbcc_c_channel: expected 14 PLANE faces, got %v", len(s.faces))
	report := tbrep_validate_solid(&s)
	testing.expectf(t, report.valid, "tbcc_c_channel: validator rejected the solid: %s", report.message)

	want_vol := tbrep_c_channel_volume(LENGTH, WIDTH, HEIGHT, LIP, T)
	testing.expectf(
		t,
		math.abs(want_vol - 18720.0) <= 1e-9,
		"tbcc_c_channel: closed-form volume %.15f, want 18720 (60 * 312)",
		want_vol,
	)
	got_vol, vol_ok := tbrep_analytic_volume(&s)
	testing.expect(t, vol_ok, "tbcc_c_channel: tbrep_analytic_volume must succeed")
	if vol_ok {
		testing.expectf(
			t,
			math.abs(got_vol - want_vol) <= 1e-9,
			"tbcc_c_channel: analytic volume %.15f, want %.15f (delta %.15f)",
			got_vol,
			want_vol,
			math.abs(got_vol - want_vol),
		)
	}

	tbcc_expect_euler_genus_zero(t, &s, "tbcc_c_channel", alloc)

	m, stats, rt_ok := tbcc_roundtrip(t, &s, 16, "tbcc_c_channel", alloc)
	if !rt_ok {
		return
	}
	defer mesh.mesh_destroy(&m)

	testing.expectf(t, stats.faces_skipped == 0, "tbcc_c_channel: expected 0 skipped faces, got %v", stats.faces_skipped)
	testing.expectf(t, stats.faces_plane == 14, "tbcc_c_channel: expected 14 plane faces, got %v", stats.faces_plane)
	tbcc_expect_welded_stl_watertight(t, &m, "tbcc_c_channel", alloc)
}

// ---------------------------------------------------------------------------------------------
// 2. Right-triangle angle gusset: exact closed-form volume and surface area, validation,
//    Euler/genus-zero, STEP export/tessellation (0 skipped, 5 planes) and welded binary STL
//    watertightness for thickness=5, leg_x=24, leg_z=18.
// ---------------------------------------------------------------------------------------------

@(test)
test_tbcc_angle_gusset_exact_and_export :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	mem.tracking_allocator_init(&track, context.allocator)
	alloc := mem.tracking_allocator(&track)
	defer {
		tbcc_check_leaks(t, &track)
		mem.tracking_allocator_destroy(&track)
	}

	THICKNESS :: 5.0
	LEG_X :: 24.0
	LEG_Z :: 18.0

	s, made := tbrep_make_angle_gusset("tbcc_gusset", {0, 0, 0}, THICKNESS, LEG_X, LEG_Z, alloc)
	testing.expect(t, made, "tbcc_gusset: tbrep_make_angle_gusset failed")
	if !made {
		return
	}
	defer tbrep_destroy(&s)

	testing.expectf(t, len(s.faces) == 5, "tbcc_gusset: expected 5 PLANE faces, got %v", len(s.faces))
	report := tbrep_validate_solid(&s)
	testing.expectf(t, report.valid, "tbcc_gusset: validator rejected the solid: %s", report.message)

	want_vol := tbrep_angle_gusset_volume(THICKNESS, LEG_X, LEG_Z)
	testing.expectf(
		t,
		math.abs(want_vol - 1080.0) <= 1e-9,
		"tbcc_gusset: closed-form volume %.15f, want 1080 (0.5 * 24 * 18 * 5)",
		want_vol,
	)
	got_vol, vol_ok := tbrep_analytic_volume(&s)
	testing.expect(t, vol_ok, "tbcc_gusset: tbrep_analytic_volume must succeed")
	if vol_ok {
		testing.expectf(
			t,
			math.abs(got_vol - want_vol) <= 1e-9,
			"tbcc_gusset: analytic volume %.15f, want %.15f (delta %.15f)",
			got_vol,
			want_vol,
			math.abs(got_vol - want_vol),
		)
	}

	want_area := tbrep_angle_gusset_area(THICKNESS, LEG_X, LEG_Z)
	testing.expectf(
		t,
		math.abs(want_area - 792.0) <= 1e-9,
		"tbcc_gusset: closed-form area %.15f, want 792 (432 caps + 5 * 72 walls)",
		want_area,
	)
	got_area, area_ok := tbrep_analytic_surface_area(&s)
	testing.expect(t, area_ok, "tbcc_gusset: tbrep_analytic_surface_area must succeed")
	if area_ok {
		testing.expectf(
			t,
			math.abs(got_area - want_area) <= 1e-9,
			"tbcc_gusset: analytic area %.15f, want %.15f (delta %.15f)",
			got_area,
			want_area,
			math.abs(got_area - want_area),
		)
	}

	tbcc_expect_euler_genus_zero(t, &s, "tbcc_gusset", alloc)

	m, stats, rt_ok := tbcc_roundtrip(t, &s, 16, "tbcc_gusset", alloc)
	if !rt_ok {
		return
	}
	defer mesh.mesh_destroy(&m)

	testing.expectf(t, stats.faces_skipped == 0, "tbcc_gusset: expected 0 skipped faces, got %v", stats.faces_skipped)
	testing.expectf(t, stats.faces_plane == 5, "tbcc_gusset: expected 5 plane faces, got %v", stats.faces_plane)
	tbcc_expect_welded_stl_watertight(t, &m, "tbcc_gusset", alloc)
}

// ---------------------------------------------------------------------------------------------
// 3. C-channel translation + rotation Z by pi/4 preserves validation, Euler/genus-zero and
//    volume within 1e-8; and an unrotated C-channel (prismatic along X) passes the DFM v2
//    molding pipeline with zero undercut area for a +X/-X pull.
// ---------------------------------------------------------------------------------------------

@(test)
test_tbcc_c_channel_xform_and_dfm_pull :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	mem.tracking_allocator_init(&track, context.allocator)
	alloc := mem.tracking_allocator(&track)
	defer {
		tbcc_check_leaks(t, &track)
		mem.tracking_allocator_destroy(&track)
	}

	angle := math.PI / 4.0
	delta := [3]f64{7.5, -3.25, 1.5}

	cc, cc_ok := tbrep_make_c_channel("tbcc_c_channel_xform", {-10, 5, 2}, 60, 40, 30, 8, 3, alloc)
	testing.expect(t, cc_ok, "tbcc_c_channel_xform: tbrep_make_c_channel failed")
	if cc_ok {
		defer tbrep_destroy(&cc)
		base_vol, base_vol_ok := tbrep_analytic_volume(&cc)
		testing.expect(t, base_vol_ok, "tbcc_c_channel_xform: baseline tbrep_analytic_volume must succeed")
		testing.expect(t, tbrep_translate(&cc, delta), "tbcc_c_channel_xform: tbrep_translate must accept the channel")
		testing.expect(t, tbrep_rotate_z(&cc, angle), "tbcc_c_channel_xform: tbrep_rotate_z must accept the channel")
		testing.expectf(t, len(cc.faces) == 14, "tbcc_c_channel_xform: expected 14 faces, got %v", len(cc.faces))
		report := tbrep_validate_solid(&cc)
		testing.expectf(t, report.valid, "tbcc_c_channel_xform: transformed channel must validate: %s", report.message)
		tbcc_expect_euler_genus_zero(t, &cc, "tbcc_c_channel_xform_rotated", alloc)
		if base_vol_ok {
			got_vol, vol_ok := tbrep_analytic_volume(&cc)
			testing.expect(t, vol_ok, "tbcc_c_channel_xform: tbrep_analytic_volume must accept the transformed channel")
			if vol_ok {
				testing.expectf(
					t,
					math.abs(got_vol - base_vol) <= 1e-8,
					"tbcc_c_channel_xform: volume %.15f, want %.15f (+-1e-8)",
					got_vol,
					base_vol,
				)
			}
		}
	}

	// Unrotated channel keeps its extrusion axis on X, so the minimal-undercut pull must be
	// along +X/-X (index 0 or 1) with zero undercut area.
	pull_solid, pull_ok := tbrep_make_c_channel("tbcc_c_channel_pull", {0, 0, 0}, 60, 40, 30, 8, 3, alloc)
	testing.expect(t, pull_ok, "tbcc_c_channel_pull: tbrep_make_c_channel failed")
	if pull_ok {
		defer tbrep_destroy(&pull_solid)
		rep, stats := tbcc_run_molding_dfm_v2(t, &pull_solid, alloc)
		defer dfm.v2_report_destroy(&rep)
		testing.expectf(t, stats.faces_skipped == 0,
			"tbcc_c_channel_pull: expected 0 skipped faces, got %d", stats.faces_skipped)
		testing.expectf(t, rep.pull.best_undercut_area_mm2 == 0,
			"tbcc_c_channel_pull: best_undercut_area_mm2 = %v, want 0", rep.pull.best_undercut_area_mm2)
		testing.expectf(t, rep.pull.best_axis_index == 0 || rep.pull.best_axis_index == 1,
			"tbcc_c_channel_pull: best_axis_index = %d, want 0 or 1", rep.pull.best_axis_index)
		testing.expectf(t, rep.est_clamp_tons > 0,
			"tbcc_c_channel_pull: est_clamp_tons = %v, want > 0", rep.est_clamp_tons)
	}
}

// ---------------------------------------------------------------------------------------------
// 4. Invalid-input guards: C-channel lip/width, thickness/height and lip/thickness relations,
//    angle gusset non-positive extents, and non-finite origins/parameters must all be
//    rejected by both builders.
// ---------------------------------------------------------------------------------------------

@(test)
test_tbcc_invalid_guards :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	mem.tracking_allocator_init(&track, context.allocator)
	alloc := mem.tracking_allocator(&track)
	defer {
		tbcc_check_leaks(t, &track)
		mem.tracking_allocator_destroy(&track)
	}

	nan := math.nan_f64()
	inf := math.inf_f64(1)

	CCase :: struct {
		tag:    string,
		origin: [3]f64,
		length: f64,
		width:  f64,
		height: f64,
		lip:    f64,
		t:      f64,
	}
	cc_cases := [?]CCase{
		{"cc_2lip_eq_width", {0, 0, 0}, 60, 40, 30, 20, 3},
		{"cc_2lip_gt_width", {0, 0, 0}, 60, 40, 30, 21, 3},
		{"cc_2t_eq_height", {0, 0, 0}, 60, 40, 6, 8, 3},
		{"cc_2t_gt_height", {0, 0, 0}, 60, 40, 4, 8, 3},
		{"cc_lip_eq_t", {0, 0, 0}, 60, 40, 30, 3, 3},
		{"cc_lip_lt_t", {0, 0, 0}, 60, 40, 30, 2, 3},
		{"cc_length_zero", {0, 0, 0}, 0, 40, 30, 8, 3},
		{"cc_length_negative", {0, 0, 0}, -60, 40, 30, 8, 3},
		{"cc_width_zero", {0, 0, 0}, 60, 0, 30, 8, 3},
		{"cc_width_negative", {0, 0, 0}, 60, -40, 30, 8, 3},
		{"cc_height_zero", {0, 0, 0}, 60, 40, 0, 8, 3},
		{"cc_height_negative", {0, 0, 0}, 60, 40, -30, 8, 3},
		{"cc_lip_zero", {0, 0, 0}, 60, 40, 30, 0, 3},
		{"cc_lip_negative", {0, 0, 0}, 60, 40, 30, -8, 3},
		{"cc_t_zero", {0, 0, 0}, 60, 40, 30, 8, 0},
		{"cc_t_negative", {0, 0, 0}, 60, 40, 30, 8, -3},
		{"cc_origin_nan", {nan, 0, 0}, 60, 40, 30, 8, 3},
		{"cc_origin_inf", {0, 0, inf}, 60, 40, 30, 8, 3},
		{"cc_length_nan", {0, 0, 0}, nan, 40, 30, 8, 3},
		{"cc_width_inf", {0, 0, 0}, 60, inf, 30, 8, 3},
		{"cc_height_nan", {0, 0, 0}, 60, 40, nan, 8, 3},
		{"cc_lip_nan", {0, 0, 0}, 60, 40, 30, nan, 3},
		{"cc_t_inf", {0, 0, 0}, 60, 40, 30, 8, inf},
	}
	for c in cc_cases {
		s, ok := tbrep_make_c_channel(c.tag, c.origin, c.length, c.width, c.height, c.lip, c.t, alloc)
		testing.expectf(t, !ok, "%s: expected rejection but builder accepted the C-channel", c.tag)
		if ok {
			tbrep_destroy(&s)
		}
	}

	GCase :: struct {
		tag:       string,
		origin:    [3]f64,
		thickness: f64,
		leg_x:     f64,
		leg_z:     f64,
	}
	g_cases := [?]GCase{
		{"gs_thickness_zero", {0, 0, 0}, 0, 24, 18},
		{"gs_thickness_negative", {0, 0, 0}, -5, 24, 18},
		{"gs_leg_x_zero", {0, 0, 0}, 5, 0, 18},
		{"gs_leg_x_negative", {0, 0, 0}, 5, -24, 18},
		{"gs_leg_z_zero", {0, 0, 0}, 5, 24, 0},
		{"gs_leg_z_negative", {0, 0, 0}, 5, 24, -18},
		{"gs_origin_nan", {0, nan, 0}, 5, 24, 18},
		{"gs_origin_inf", {inf, 0, 0}, 5, 24, 18},
		{"gs_thickness_nan", {0, 0, 0}, nan, 24, 18},
		{"gs_leg_x_inf", {0, 0, 0}, 5, inf, 18},
		{"gs_leg_z_nan", {0, 0, 0}, 5, 24, nan},
	}
	for c in g_cases {
		s, ok := tbrep_make_angle_gusset(c.tag, c.origin, c.thickness, c.leg_x, c.leg_z, alloc)
		testing.expectf(t, !ok, "%s: expected rejection but builder accepted the angle gusset", c.tag)
		if ok {
			tbrep_destroy(&s)
		}
	}
}
