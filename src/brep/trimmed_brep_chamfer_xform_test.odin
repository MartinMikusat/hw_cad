// Role:   Tests that analytic rigid-body transforms (translate, rotate about Z, uniform scale)
//         and axis mirrors act as isometries / exact similitudes on the chamfered plate with
//         four circular through-holes (60x40x8, chamfer 5, 14 faces), preserving face count,
//         solid validity, analytic volume / surface area and STEP export round-trip parity.
// Wiring: tbrep_make_chamfered_plate_with_holes -> tbrep_translate / tbrep_rotate_z /
//         tbrep_scale_uniform / tbrep_mirror_x / tbrep_mirror_y / tbrep_mirror_z ->
//         tbrep_validate_solid / tbrep_analytic_volume / tbrep_analytic_surface_area /
//         tbrep_analytic_bounds, and export_tbrep_solid_step -> p21.parse ->
//         tessellate_step_file -> binary STL weld round trip.
// Note:   Every helper owns its `defer`s, so each @(test) only checks one
//         mem.Tracking_Allocator once the work has returned.
package brep

import "core:math"
import "core:mem"
import "core:testing"

import "hwcad:mesh"
import p21 "hwcad:step_p21"

// ---------------------------------------------------------------------------------------------
// Helpers
// ---------------------------------------------------------------------------------------------

// Diffs the live allocation map after the test's own defers have run and reports each survivor.
@(private = "file")
tbchx_check_leaks :: proc(t: ^testing.T, track: ^mem.Tracking_Allocator) {
	for _, entry in track.allocation_map {
		testing.expectf(t, false, "tbchx: leaked %v bytes allocated at %v", entry.size, entry.location)
	}
	for entry in track.bad_free_array {
		testing.expectf(t, false, "tbchx: bad free of %v from %v", entry.memory, entry.location)
	}
}

@(private = "file")
tbchx_near :: proc(a, b, tol: f64) -> bool {
	return math.abs(a - b) <= tol
}

@(private = "file")
tbchx_expect_bounds :: proc(
	t: ^testing.T,
	lo: [3]f64,
	hi: [3]f64,
	want_lo: [3]f64,
	want_hi: [3]f64,
	tol: f64,
	tag: string,
) {
	for i in 0 ..< 3 {
		testing.expectf(
			t,
			tbchx_near(lo[i], want_lo[i], tol),
			"%s: bounds_min[%d] = %.12f, want %.12f (+-%v)",
			tag,
			i,
			lo[i],
			want_lo[i],
			tol,
		)
		testing.expectf(
			t,
			tbchx_near(hi[i], want_hi[i], tol),
			"%s: bounds_max[%d] = %.12f, want %.12f (+-%v)",
			tag,
			i,
			hi[i],
			want_hi[i],
			tol,
		)
	}
}

@(private = "file")
tbchx_holes :: proc() -> [4]TBRep_Hole {
	return [4]TBRep_Hole{
		{center = {10, 10}, radius = 3.0},
		{center = {50, 10}, radius = 3.0},
		{center = {50, 30}, radius = 3.0},
		{center = {10, 30}, radius = 3.0},
	}
}

@(private = "file")
tbchx_make_plate :: proc(name: string, alloc: mem.Allocator) -> (s: TBRep_Solid, ok: bool) {
	holes := tbchx_holes()
	made: bool
	s, _, made = tbrep_make_chamfered_plate_with_holes(name, {0, 0, 0}, 60.0, 40.0, 8.0, 5.0, holes[:], 32, alloc)
	return s, made
}

// Serializes `s`, parses and tessellates the exported document. The returned mesh is owned by
// the caller (`defer mesh.mesh_destroy`); the p21.File is released here.
@(private = "file")
tbchx_roundtrip :: proc(
	t: ^testing.T,
	s: ^TBRep_Solid,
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
	m, stats, tess_ok = tessellate_step_file(&f, 16, alloc)
	testing.expectf(t, tess_ok, "%s: tessellate_step_file rejected the exported document", tag)
	if !tess_ok {
		mesh.mesh_destroy(&m)
		return {}, {}, false
	}
	testing.expectf(t, m.tri_count > 0, "%s: tessellated mesh has no triangles", tag)
	return m, stats, true
}

// ---------------------------------------------------------------------------------------------
// 1. Translate + rotate about Z: face count, validity, volume, surface area and STEP export
//    parity (0 skipped, 4 cylindrical bores, 10 planes) plus a welded binary STL round trip.
// ---------------------------------------------------------------------------------------------

@(test)
test_tbchx_translate_and_rotate_preserve_props_and_export :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	mem.tracking_allocator_init(&track, context.allocator)
	alloc := mem.tracking_allocator(&track)
	defer {
		tbchx_check_leaks(t, &track)
		mem.tracking_allocator_destroy(&track)
	}

	s, made := tbchx_make_plate("tbchx_tx_rot", alloc)
	testing.expect(t, made, "tbchx_tx_rot: builder rejected the chamfered plate with 4 holes")
	if !made {
		return
	}
	defer tbrep_destroy(&s)

	base_vol, base_vol_ok := tbrep_analytic_volume(&s)
	base_area, base_area_ok := tbrep_analytic_surface_area(&s)
	testing.expect(t, base_vol_ok, "tbchx_tx_rot: tbrep_analytic_volume must accept the base plate")
	testing.expect(t, base_area_ok, "tbchx_tx_rot: tbrep_analytic_surface_area must accept the base plate")

	testing.expect(t, tbrep_translate(&s, {7.5, -4.25, 12.0}), "tbchx_tx_rot: tbrep_translate must accept the plate")
	testing.expect(t, tbrep_rotate_z(&s, math.PI / 3.0), "tbchx_tx_rot: tbrep_rotate_z must accept the plate")

	testing.expectf(t, len(s.faces) == 14, "tbchx_tx_rot: expected 14 faces, got %v", len(s.faces))
	report := tbrep_validate_solid(&s)
	testing.expectf(t, report.valid, "tbchx_tx_rot: transformed plate must validate: %s", report.message)

	if base_vol_ok {
		got_vol, vol_ok := tbrep_analytic_volume(&s)
		testing.expect(t, vol_ok, "tbchx_tx_rot: tbrep_analytic_volume must accept the transformed plate")
		if vol_ok {
			testing.expectf(
				t,
				tbchx_near(got_vol, base_vol, 1e-7),
				"tbchx_tx_rot: volume %.12f, want %.12f (+-1e-7)",
				got_vol,
				base_vol,
			)
		}
	}
	if base_area_ok {
		got_area, area_ok := tbrep_analytic_surface_area(&s)
		testing.expect(t, area_ok, "tbchx_tx_rot: tbrep_analytic_surface_area must accept the transformed plate")
		if area_ok {
			testing.expectf(
				t,
				tbchx_near(got_area, base_area, 1e-7),
				"tbchx_tx_rot: surface area %.12f, want %.12f (+-1e-7)",
				got_area,
				base_area,
			)
		}
	}

	m, stats, rt_ok := tbchx_roundtrip(t, &s, "tbchx_tx_rot", alloc)
	if !rt_ok {
		return
	}
	defer mesh.mesh_destroy(&m)

	testing.expectf(t, stats.faces_skipped == 0, "tbchx_tx_rot: expected 0 skipped faces, got %v", stats.faces_skipped)
	testing.expectf(t, stats.faces_cyl == 4, "tbchx_tx_rot: expected 4 cylindrical faces, got %v", stats.faces_cyl)
	testing.expectf(t, stats.faces_plane == 10, "tbchx_tx_rot: expected 10 plane faces, got %v", stats.faces_plane)

	stl_bytes := mesh.stl_encode_binary(&m, "tbchx_tx_rot", alloc)
	defer delete(stl_bytes, alloc)
	welded, wmsg, wok := mesh.stl_load_bytes(stl_bytes, alloc, true)
	testing.expectf(t, wok, "tbchx_tx_rot: welded STL reload failed: %s", wmsg)
	if wok {
		defer mesh.mesh_destroy(&welded)
		// Binary STL rounds rotated f32 coordinates across 1e-3 hash boundaries; verify
		// closure at 1e-2 mm with 0 open / non-manifold / inconsistent edges.
		topo := mesh.mesh_analyze_topology(&welded, 0.01, alloc)
		testing.expectf(
			t,
			topo.boundary_edges == 0 && topo.non_manifold_edges == 0 && topo.inconsistent_edges == 0,
			"tbchx_tx_rot: transformed plate STL not manifold at 1e-2 mm (open=%v nonman=%v incon=%v tris=%v vol=%.3f)",
			topo.boundary_edges,
			topo.non_manifold_edges,
			topo.inconsistent_edges,
			welded.tri_count,
			welded.volume_mm3,
		)
	}
}

// ---------------------------------------------------------------------------------------------
// 2. Mirror across X, Y and Z: each mirrored plate keeps 14 faces, validates, preserves volume
//    and surface area, and exports with 0 skipped faces.
// ---------------------------------------------------------------------------------------------

@(test)
test_tbchx_mirror_xyz_preserves_validity_and_volume :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	mem.tracking_allocator_init(&track, context.allocator)
	alloc := mem.tracking_allocator(&track)
	defer {
		tbchx_check_leaks(t, &track)
		mem.tracking_allocator_destroy(&track)
	}

	base_s, base_made := tbchx_make_plate("tbchx_mirror_base", alloc)
	testing.expect(t, base_made, "tbchx_mirror_base: builder rejected the reference plate")
	if !base_made {
		return
	}
	defer tbrep_destroy(&base_s)

	base_vol, base_vol_ok := tbrep_analytic_volume(&base_s)
	base_area, base_area_ok := tbrep_analytic_surface_area(&base_s)
	testing.expect(t, base_vol_ok, "tbchx_mirror_base: tbrep_analytic_volume must accept the reference plate")
	testing.expect(t, base_area_ok, "tbchx_mirror_base: tbrep_analytic_surface_area must accept the reference plate")

	names := [3]string{"tbchx_mirror_x", "tbchx_mirror_y", "tbchx_mirror_z"}
	for name, axis in names {
		s, made := tbchx_make_plate(name, alloc)
		testing.expectf(t, made, "%s: builder rejected the plate", name)
		if !made {
			continue
		}
		defer tbrep_destroy(&s)

		applied: bool
		switch axis {
		case 0:
			applied = tbrep_mirror_x(&s)
		case 1:
			applied = tbrep_mirror_y(&s)
		case 2:
			applied = tbrep_mirror_z(&s)
		}
		testing.expectf(t, applied, "%s: mirror must accept the plate", name)

		testing.expectf(t, len(s.faces) == 14, "%s: expected 14 faces, got %v", name, len(s.faces))
		report := tbrep_validate_solid(&s)
		testing.expectf(t, report.valid, "%s: mirrored plate must validate: %s", name, report.message)

		if base_vol_ok {
			got_vol, vol_ok := tbrep_analytic_volume(&s)
			testing.expectf(t, vol_ok, "%s: tbrep_analytic_volume must accept the mirrored plate", name)
			if vol_ok {
				testing.expectf(
					t,
					tbchx_near(got_vol, base_vol, 1e-7),
					"%s: volume %.12f, want %.12f (+-1e-7)",
					name,
					got_vol,
					base_vol,
				)
			}
		}
		if base_area_ok {
			got_area, area_ok := tbrep_analytic_surface_area(&s)
			testing.expectf(t, area_ok, "%s: tbrep_analytic_surface_area must accept the mirrored plate", name)
			if area_ok {
				testing.expectf(
					t,
					tbchx_near(got_area, base_area, 1e-7),
					"%s: surface area %.12f, want %.12f (+-1e-7)",
					name,
					got_area,
					base_area,
				)
			}
		}

		m, stats, rt_ok := tbchx_roundtrip(t, &s, name, alloc)
		if !rt_ok {
			continue
		}
		testing.expectf(t, stats.faces_skipped == 0, "%s: expected 0 skipped faces, got %v", name, stats.faces_skipped)
		mesh.mesh_destroy(&m)
	}
}

// ---------------------------------------------------------------------------------------------
// 3. Uniform scale by k = 2: 14 faces, valid, volume scales by k^3, area scales by k^2, and the
//    scaled solid exports with 0 skipped faces.
// ---------------------------------------------------------------------------------------------

@(test)
test_tbchx_scale_uniform_scales_volume_and_area :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	mem.tracking_allocator_init(&track, context.allocator)
	alloc := mem.tracking_allocator(&track)
	defer {
		tbchx_check_leaks(t, &track)
		mem.tracking_allocator_destroy(&track)
	}

	s, made := tbchx_make_plate("tbchx_scale", alloc)
	testing.expect(t, made, "tbchx_scale: builder rejected the chamfered plate with 4 holes")
	if !made {
		return
	}
	defer tbrep_destroy(&s)

	base_vol, base_vol_ok := tbrep_analytic_volume(&s)
	base_area, base_area_ok := tbrep_analytic_surface_area(&s)
	testing.expect(t, base_vol_ok, "tbchx_scale: tbrep_analytic_volume must accept the base plate")
	testing.expect(t, base_area_ok, "tbchx_scale: tbrep_analytic_surface_area must accept the base plate")

	K :: 2.0
	testing.expect(t, tbrep_scale_uniform(&s, K), "tbchx_scale: tbrep_scale_uniform must accept the plate")
	testing.expectf(t, len(s.faces) == 14, "tbchx_scale: expected 14 faces, got %v", len(s.faces))

	report := tbrep_validate_solid(&s)
	testing.expectf(t, report.valid, "tbchx_scale: scaled plate must validate: %s", report.message)

	if base_vol_ok {
		got_vol, vol_ok := tbrep_analytic_volume(&s)
		testing.expect(t, vol_ok, "tbchx_scale: tbrep_analytic_volume must accept the scaled plate")
		if vol_ok {
			want_vol := base_vol * K * K * K
			testing.expectf(
				t,
				tbchx_near(got_vol, want_vol, 1e-6),
				"tbchx_scale: volume %.12f, want %.12f (+-1e-6)",
				got_vol,
				want_vol,
			)
		}
	}
	if base_area_ok {
		got_area, area_ok := tbrep_analytic_surface_area(&s)
		testing.expect(t, area_ok, "tbchx_scale: tbrep_analytic_surface_area must accept the scaled plate")
		if area_ok {
			want_area := base_area * K * K
			testing.expectf(
				t,
				tbchx_near(got_area, want_area, 1e-6),
				"tbchx_scale: surface area %.12f, want %.12f (+-1e-6)",
				got_area,
				want_area,
			)
		}
	}

	m, stats, rt_ok := tbchx_roundtrip(t, &s, "tbchx_scale", alloc)
	if !rt_ok {
		return
	}
	defer mesh.mesh_destroy(&m)

	testing.expectf(t, stats.faces_skipped == 0, "tbchx_scale: expected 0 skipped faces, got %v", stats.faces_skipped)
}

// ---------------------------------------------------------------------------------------------
// 4. Double mirror across the same plane: an involution that restores the original bounds,
//    volume, surface area and validity exactly.
// ---------------------------------------------------------------------------------------------

@(test)
test_tbchx_double_mirror_restores_roundtrip_and_bbox :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	mem.tracking_allocator_init(&track, context.allocator)
	alloc := mem.tracking_allocator(&track)
	defer {
		tbchx_check_leaks(t, &track)
		mem.tracking_allocator_destroy(&track)
	}

	s, made := tbchx_make_plate("tbchx_double_mirror", alloc)
	testing.expect(t, made, "tbchx_double_mirror: builder rejected the chamfered plate with 4 holes")
	if !made {
		return
	}
	defer tbrep_destroy(&s)

	orig_lo, orig_hi, bounds_ok := tbrep_analytic_bounds(&s)
	testing.expect(t, bounds_ok, "tbchx_double_mirror: tbrep_analytic_bounds must accept the original plate")
	orig_vol, vol_ok := tbrep_analytic_volume(&s)
	testing.expect(t, vol_ok, "tbchx_double_mirror: tbrep_analytic_volume must accept the original plate")
	orig_area, area_ok := tbrep_analytic_surface_area(&s)
	testing.expect(t, area_ok, "tbchx_double_mirror: tbrep_analytic_surface_area must accept the original plate")

	names := [3]string{"tbchx_double_x", "tbchx_double_y", "tbchx_double_z"}
	for name, axis in names {
		first: bool
		second: bool
		switch axis {
		case 0:
			first = tbrep_mirror_x(&s)
			second = tbrep_mirror_x(&s)
		case 1:
			first = tbrep_mirror_y(&s)
			second = tbrep_mirror_y(&s)
		case 2:
			first = tbrep_mirror_z(&s)
			second = tbrep_mirror_z(&s)
		}
		testing.expectf(t, first, "%s: first mirror must accept the plate", name)
		testing.expectf(t, second, "%s: second mirror must accept the plate", name)

		report := tbrep_validate_solid(&s)
		testing.expectf(t, report.valid, "%s: double-mirrored plate must validate: %s", name, report.message)

		if bounds_ok {
			lo, hi, lo_hi_ok := tbrep_analytic_bounds(&s)
			testing.expectf(t, lo_hi_ok, "%s: tbrep_analytic_bounds must accept the double-mirrored plate", name)
			if lo_hi_ok {
				tbchx_expect_bounds(t, lo, hi, orig_lo, orig_hi, 1e-8, name)
			}
		}
		if vol_ok {
			got_vol, got_vol_ok := tbrep_analytic_volume(&s)
			testing.expectf(t, got_vol_ok, "%s: tbrep_analytic_volume must accept the double-mirrored plate", name)
			if got_vol_ok {
				testing.expectf(
					t,
					tbchx_near(got_vol, orig_vol, 1e-8),
					"%s: volume %.12f, want %.12f (+-1e-8)",
					name,
					got_vol,
					orig_vol,
				)
			}
		}
		if area_ok {
			got_area, got_area_ok := tbrep_analytic_surface_area(&s)
			testing.expectf(t, got_area_ok, "%s: tbrep_analytic_surface_area must accept the double-mirrored plate", name)
			if got_area_ok {
				testing.expectf(
					t,
					tbchx_near(got_area, orig_area, 1e-8),
					"%s: surface area %.12f, want %.12f (+-1e-8)",
					name,
					got_area,
					orig_area,
				)
			}
		}
	}
}
