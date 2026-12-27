package dfm

import "core:math"
import "core:mem"
import "core:testing"
import "hwcad:mesh"

// Role: Pull-axis and clamp-scaling tests for DFM v2 using exact extruded prisms.
// Wiring: Local ear-clipped `dfmp_extrude_xz` / `dfmp_extrude_yz` builders ->
//         mesh.mesh_from_triangles + mesh.bvh_build -> dfm_optimal_pull_axis / check_v2
//         under mem.Tracking_Allocator; each test owns one leak-checking defer.

@(private = "file")
dfmp_finite :: proc(v: f64) -> bool {
	return !math.is_nan(v) && !math.is_inf(v, 0)
}

// Reports leaks and bad frees with allocation memory/location while the tracking
// allocator is still alive; invoked from the test's first `defer`.
@(private = "file")
dfmp_check_leaks :: proc(t: ^testing.T, track: ^mem.Tracking_Allocator) {
	testing.expectf(t, len(track.allocation_map) == 0, "leaked %d allocations", len(track.allocation_map))
	for _, entry in track.allocation_map {
		testing.expectf(t, false, "leaked allocation at %s:%d (memory %p)",
			entry.location.file_path, entry.location.line, entry.memory)
	}
	testing.expectf(t, len(track.bad_free_array) == 0, "saw %d bad frees", len(track.bad_free_array))
	for e in track.bad_free_array {
		testing.expectf(t, false, "bad free at %s:%d (memory %p)",
			e.location.file_path, e.location.line, e.memory)
	}
}

@(private = "file")
Dfmp_Cap :: struct {
	tris:  [64][3]int,
	count: int,
}

@(private = "file")
Dfmp_Extrude_Mode :: enum {
	XZ_Along_Y,
	YZ_Along_X,
}

@(private = "file")
dfmp_signed_area2 :: proc(profile: [][2]f32) -> f32 {
	area2: f32 = 0
	n := len(profile)
	for i in 0 ..< n {
		j := (i + 1) % n
		area2 += profile[i][0] * profile[j][1] - profile[j][0] * profile[i][1]
	}
	return area2 * 0.5
}

@(private = "file")
dfmp_ccw_order :: proc(profile: [][2]f32) -> ([64]int, int) {
	n := len(profile)
	order: [64]int
	for i in 0 ..< n {
		order[i] = i
	}
	if dfmp_signed_area2(profile) < 0 {
		for i in 0 ..< n / 2 {
			j := n - 1 - i
			tmp := order[i]
			order[i] = order[j]
			order[j] = tmp
		}
	}
	return order, n
}

// Simple ear clipping for one simple polygon. `order` must list the profile
// indices in CCW order; output triangles preserve that CCW orientation.
@(private = "file")
dfmp_ear_clip :: proc(profile: [][2]f32, order: []int) -> Dfmp_Cap {
	cap: Dfmp_Cap
	count := len(order)
	if count < 3 || count > 64 {
		return cap
	}
	idx: [64]int
	for i in 0 ..< count {
		idx[i] = order[i]
	}

	guard := 0
	for count > 3 && guard < 4096 {
		guard += 1
		ear_found := false
		for i in 0 ..< count {
			ia := idx[(i + count - 1) % count]
			ib := idx[i]
			ic := idx[(i + 1) % count]
			a := profile[ia]
			b := profile[ib]
			c := profile[ic]
			cross := (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])
			if cross <= 1e-7 {
				continue
			}
			contains := false
			for j in 0 ..< count {
				ij := idx[j]
				if ij == ia || ij == ib || ij == ic {
					continue
				}
				p := profile[ij]
				c1 := (b[0] - a[0]) * (p[1] - a[1]) - (b[1] - a[1]) * (p[0] - a[0])
				c2 := (c[0] - b[0]) * (p[1] - b[1]) - (c[1] - b[1]) * (p[0] - b[0])
				c3 := (a[0] - c[0]) * (p[1] - c[1]) - (a[1] - c[1]) * (p[0] - c[0])
				if c1 >= -1e-7 && c2 >= -1e-7 && c3 >= -1e-7 {
					contains = true
					break
				}
			}
			if contains {
				continue
			}
			cap.tris[cap.count] = {ia, ib, ic}
			cap.count += 1
			for k in i ..< count - 1 {
				idx[k] = idx[k + 1]
			}
			count -= 1
			ear_found = true
			break
		}
		if !ear_found {
			break
		}
	}
	if count == 3 {
		cap.tris[cap.count] = {idx[0], idx[1], idx[2]}
		cap.count += 1
	}
	return cap
}

@(private = "file")
dfmp_extrude_point :: proc(u, v, w: f32, mode: Dfmp_Extrude_Mode) -> [3]f32 {
	if mode == .XZ_Along_Y {
		return [3]f32{u, w, v}
	}
	return [3]f32{w, u, v}
}

// Builds cap triangles plus outward side quads for a simple CCW profile.
// XZ mode maps (u,v,w) -> (x,y,z) = (u,w,v); YZ mode maps (u,v,w) -> (x,y,z) = (w,u,v).
@(private = "file")
dfmp_extrude_tris :: proc(profile: [][2]f32, extrude_len: f32, mode: Dfmp_Extrude_Mode) -> ([256][3][3]f32, int) {
	tris: [256][3][3]f32
	tri_n := 0
	n := len(profile)
	if n < 3 || n > 64 {
		return tris, 0
	}

	order_arr, order_n := dfmp_ccw_order(profile)
	order := order_arr[:order_n]
	cap := dfmp_ear_clip(profile, order)

	for ci in 0 ..< cap.count {
		ia := cap.tris[ci][0]
		ib := cap.tris[ci][1]
		ic := cap.tris[ci][2]
		a0 := dfmp_extrude_point(profile[ia][0], profile[ia][1], 0, mode)
		b0 := dfmp_extrude_point(profile[ib][0], profile[ib][1], 0, mode)
		c0 := dfmp_extrude_point(profile[ic][0], profile[ic][1], 0, mode)
		a1 := dfmp_extrude_point(profile[ia][0], profile[ia][1], extrude_len, mode)
		b1 := dfmp_extrude_point(profile[ib][0], profile[ib][1], extrude_len, mode)
		c1 := dfmp_extrude_point(profile[ic][0], profile[ic][1], extrude_len, mode)
		if mode == .XZ_Along_Y {
			// CCW in (x,z) faces -Y, so the start cap is as-is and the end cap reversed.
			tris[tri_n] = {a0, b0, c0}
			tri_n += 1
			tris[tri_n] = {a1, c1, b1}
			tri_n += 1
		} else {
			// CCW in (y,z) faces +X, so the start cap is reversed and the end cap as-is.
			tris[tri_n] = {a0, c0, b0}
			tri_n += 1
			tris[tri_n] = {a1, b1, c1}
			tri_n += 1
		}
	}

	for i in 0 ..< order_n {
		ia := order[i]
		ib := order[(i + 1) % order_n]
		u0 := profile[ia][0]
		v0 := profile[ia][1]
		u1 := profile[ib][0]
		v1 := profile[ib][1]
		a := dfmp_extrude_point(u0, v0, 0, mode)
		b := dfmp_extrude_point(u1, v1, 0, mode)
		c := dfmp_extrude_point(u1, v1, extrude_len, mode)
		d := dfmp_extrude_point(u0, v0, extrude_len, mode)
		if mode == .XZ_Along_Y {
			tris[tri_n] = {a, c, b}
			tri_n += 1
			tris[tri_n] = {a, d, c}
			tri_n += 1
		} else {
			tris[tri_n] = {a, b, c}
			tri_n += 1
			tris[tri_n] = {a, c, d}
			tri_n += 1
		}
	}
	return tris, tri_n
}

// Extrudes an XZ profile from y=0 to y=width_y.
@(private = "file")
dfmp_extrude_xz :: proc(profile: [][2]f32, width_y: f32, alloc: mem.Allocator) -> mesh.Tri_Mesh {
	tris, tri_n := dfmp_extrude_tris(profile, width_y, .XZ_Along_Y)
	return mesh.mesh_from_triangles(tris[:tri_n], alloc, true)
}

// Extrudes a YZ profile from x=0 to x=len_x.
@(private = "file")
dfmp_extrude_yz :: proc(profile: [][2]f32, len_x: f32, alloc: mem.Allocator) -> mesh.Tri_Mesh {
	tris, tri_n := dfmp_extrude_tris(profile, len_x, .YZ_Along_X)
	return mesh.mesh_from_triangles(tris[:tri_n], alloc, true)
}

// 1. An L-bracket extruded along Y has a valid zero-undercut pull axis along Y,
//    a positive projected area, and a legal CNC setup count.
@(test)
test_dfmp_l_bracket_zero_undercut_and_setups :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	mem.tracking_allocator_init(&track, context.allocator)
	defer {
		dfmp_check_leaks(t, &track)
		mem.tracking_allocator_destroy(&track)
	}
	alloc := mem.tracking_allocator(&track)

	profile := [6][2]f32{
		{0, 0}, {40, 0}, {40, 8}, {8, 8}, {8, 30}, {0, 30},
	}
	m := dfmp_extrude_xz(profile[:], 20, alloc)
	defer mesh.mesh_destroy(&m)
	b := mesh.bvh_build(&m, alloc)
	defer mesh.bvh_destroy(&b)

	pull := dfm_optimal_pull_axis(&m, &b)
	testing.expect_value(t, pull.best_undercut_area_mm2, 0.0)
	testing.expect(t, dfmp_finite(pull.best_projected_area_mm2),
		"L-bracket projected area must be finite")
	testing.expect(t, pull.best_projected_area_mm2 > 0,
		"L-bracket projected area must be positive")

	rep := check_v2(&m, &b, .CNC, Thickness_Stats{}, V1_Metrics{}, DEFAULT_V2_CONFIG, alloc)
	defer v2_report_destroy(&rep)
	testing.expect(t, rep.cnc_setups_needed >= 1 && rep.cnc_setups_needed <= 6,
		"CNC setup count must be within 1..6")
}

// 2. A YZ U-channel opening along +Z is undercut in the +/-Y pull directions,
//    while extrusion along +/-X gives a zero-undercut pull axis.
@(test)
test_dfmp_u_channel_undercut_on_y_only :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	mem.tracking_allocator_init(&track, context.allocator)
	defer {
		dfmp_check_leaks(t, &track)
		mem.tracking_allocator_destroy(&track)
	}
	alloc := mem.tracking_allocator(&track)

	profile := [8][2]f32{
		{0, 0}, {40, 0}, {40, 25}, {36, 25},
		{36, 4}, {4, 4}, {4, 25}, {0, 25},
	}
	m := dfmp_extrude_yz(profile[:], 50, alloc)
	defer mesh.mesh_destroy(&m)
	b := mesh.bvh_build(&m, alloc)
	defer mesh.bvh_destroy(&b)

	pull := dfm_optimal_pull_axis(&m, &b)
	testing.expect_value(t, pull.best_undercut_area_mm2, 0.0)
	testing.expect(t, pull.undercut_area_mm2[2] > 0, "+Y pull should see U-channel undercut")
	testing.expect(t, pull.undercut_area_mm2[3] > 0, "-Y pull should see U-channel undercut")
}

// 3. A YZ T-slot has undercut area when pulled along +Z because the wide slot is
//    hidden behind the narrow mouth, but pulling along +/-X remains undercut-free.
@(test)
test_dfmp_tslot_blocks_z_prefers_x :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	mem.tracking_allocator_init(&track, context.allocator)
	defer {
		dfmp_check_leaks(t, &track)
		mem.tracking_allocator_destroy(&track)
	}
	alloc := mem.tracking_allocator(&track)

	profile := [12][2]f32{
		{0, 0}, {40, 0}, {40, 20},
		{24, 20}, {24, 16}, {28, 16}, {28, 10}, {12, 10},
		{12, 16}, {16, 16}, {16, 20}, {0, 20},
	}
	m := dfmp_extrude_yz(profile[:], 50, alloc)
	defer mesh.mesh_destroy(&m)
	b := mesh.bvh_build(&m, alloc)
	defer mesh.bvh_destroy(&b)

	pull := dfm_optimal_pull_axis(&m, &b)
	testing.expectf(t, pull.undercut_area_mm2[4] > 0, "+Z pull should see T-slot undercut (got %v)", pull.undercut_area_mm2)
	testing.expect_value(t, pull.best_undercut_area_mm2, 0.0)
	testing.expect(t, pull.best_axis_index == 0 || pull.best_axis_index == 1,
		"T-slot best pull axis should be +X or -X")
}

// 4. Increasing molding cavities scales both clamp-force estimates linearly.
@(test)
test_dfmp_clamp_tonnage_scales_with_cavities :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	mem.tracking_allocator_init(&track, context.allocator)
	defer {
		dfmp_check_leaks(t, &track)
		mem.tracking_allocator_destroy(&track)
	}
	alloc := mem.tracking_allocator(&track)

	profile := [4][2]f32{
		{0, 0}, {100, 0}, {100, 5}, {0, 5},
	}
	m := dfmp_extrude_xz(profile[:], 80, alloc)
	defer mesh.mesh_destroy(&m)
	b := mesh.bvh_build(&m, alloc)
	defer mesh.bvh_destroy(&b)

	cfg_one := DEFAULT_V2_CONFIG
	cfg_one.cavities = 1
	rep_one := check_v2(&m, &b, .Molding, Thickness_Stats{}, V1_Metrics{}, cfg_one, alloc)
	defer v2_report_destroy(&rep_one)

	cfg_four := DEFAULT_V2_CONFIG
	cfg_four.cavities = 4
	rep_four := check_v2(&m, &b, .Molding, Thickness_Stats{}, V1_Metrics{}, cfg_four, alloc)
	defer v2_report_destroy(&rep_four)

	testing.expect(t, rep_one.est_clamp_tons > 0, "one-cavity clamp tons must be positive")
	testing.expect(t, rep_one.est_clamp_kn > 0, "one-cavity clamp kn must be positive")
	tons_ratio := rep_four.est_clamp_tons / rep_one.est_clamp_tons
	kn_ratio := rep_four.est_clamp_kn / rep_one.est_clamp_kn
	testing.expect(t, math.abs(tons_ratio - 4.0) <= 1e-9,
		"four cavities must scale est_clamp_tons by exactly 4x")
	testing.expect(t, math.abs(kn_ratio - 4.0) <= 1e-9,
		"four cavities must scale est_clamp_kn by exactly 4x")
}
