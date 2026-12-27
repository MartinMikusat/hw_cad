package nurbs

import "core:math"
import "core:mem"
import "core:testing"

@(test)
test_trim_loop_area :: proc(t: ^testing.T) {
	points := [4][2]f64{{-1, 2}, {2, 2}, {2, 4}, {-1, 4}}
	ccw := trim_loop_make(points[:], false)
	defer trim_loop_destroy(&ccw)
	points[0] = {7, 7}
	cw := trim_loop_make({{-1, 2}, {-1, 4}, {2, 4}, {2, 2}, {-1, 2}}, true)
	defer trim_loop_destroy(&cw)
	testing.expect(t, ccw.pts[0] == [2]f64{-1, 2})
	testing.expect(t, ccw.bmin == [2]f64{-1, 2} && ccw.bmax == [2]f64{2, 4})
	testing.expect(t, ccw.signed_area == 6 && cw.signed_area == -6)
	testing.expect(t, len(cw.pts) == 4 && cw.is_hole)
	testing.expect(t, trim_loop_classify(&cw, {0, 3}, 0) == .Inside)
	testing.expect(t, trim_point_to_segment_dist_sq({3, 4}, {}, {}) == 25)
}

@(test)
test_trim_concave_loop :: proc(t: ^testing.T) {
	loop := trim_loop_make({{0, 0}, {3, 0}, {3, 1}, {1, 1}, {1, 3}, {0, 3}}, false)
	defer trim_loop_destroy(&loop)
	testing.expect(t, trim_loop_classify(&loop, {0.5, 1}, 0) == .Inside)
	testing.expect(t, trim_loop_classify(&loop, {2, 2}, 0) == .Outside)
	testing.expect(t, trim_loop_classify(&loop, {1, 1}, 0) == .On_Boundary)
	testing.expect(t, trim_loop_classify(&loop, {2, 1.005}, 0.01) == .On_Boundary)
	testing.expect(t, trim_loop_classify(&loop, {-0.005, 2}, 0.01) == .On_Boundary)
	testing.expect(t, trim_loop_classify(&loop, {-0.02, 2}, 0.01) == .Outside)
}

@(test)
test_trim_nested_island :: proc(t: ^testing.T) {
	circle: [32][2]f64
	for &p, i in circle {
		angle := 2 * math.PI * f64(i) / f64(len(circle))
		p = {2 * math.cos(angle), 2 * math.sin(angle)}
	}
	loops := [3]Trim_Loop_2D{
		trim_loop_make({{-3, -3}, {3, -3}, {3, 3}, {-3, 3}}, false),
		trim_loop_make(circle[:], true),
		trim_loop_make({{-0.5, -0.5}, {0.5, -0.5}, {0.5, 0.5}, {-0.5, 0.5}}, false),
	}
	defer {
		for &loop in loops { trim_loop_destroy(&loop) }
	}
	ts := Trimmed_Surface{loops = loops[:], tol = 1e-10}
	for marked in ([2]bool{true, false}) {
		loops[1].is_hole = marked
		testing.expect(t, trimmed_surface_classify(&ts, {0, 0}) == .Inside)
		testing.expect(t, trimmed_surface_classify(&ts, {1, 0}) == .Outside)
		testing.expect(t, trimmed_surface_classify(&ts, {2, 0}) == .On_Boundary)
		testing.expect(t, trimmed_surface_classify(&ts, {2.5, 0}) == .Inside)
		testing.expect(t, trimmed_surface_classify(&ts, {4, 0}) == .Outside)
	}
}

@(test)
test_trim_periodic_u :: proc(t: ^testing.T) {
	loops := [1]Trim_Loop_2D{trim_loop_make({{0.8, 0}, {1.2, 0}, {1.2, 1}, {0.8, 1}}, false)}
	defer trim_loop_destroy(&loops[0])
	ts := Trimmed_Surface{loops = loops[:], u_max = 1, u_periodic = true, tol = 1e-9}
	testing.expect(t, trimmed_surface_classify(&ts, {0.1, 0.5}) == .Inside)
	testing.expect(t, trimmed_surface_classify(&ts, {1.9, 0.5}) == .Inside)
	testing.expect(t, trimmed_surface_classify(&ts, {0.2, 0.5}) == .On_Boundary)
	testing.expect(t, trimmed_surface_classify(&ts, {0.5, 0.5}) == .Outside)
	ts.u_periodic = false
	testing.expect(t, trimmed_surface_classify(&ts, {0.1, 0.5}) == .Outside)
}

@(test)
test_trim_grid :: proc(t: ^testing.T) {
	tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tracker, context.allocator)
	defer {
		testing.expect(t, len(tracker.allocation_map) == 0)
		mem.tracking_allocator_destroy(&tracker)
	}
	alloc := mem.tracking_allocator(&tracker)
	s := Surface{
		deg_u = 1, deg_v = 1, nu = 2, nv = 2,
		knots_u = {0, 0, 1, 1}, knots_v = {0, 0, 1, 1},
		ctrl = {{0, 0, 0}, {0, 1, 0}, {1, 0, 0}, {1, 1, 0}},
	}
	loops := [2]Trim_Loop_2D{
		trim_loop_make({{0, 0}, {1, 0}, {1, 1}, {0, 1}}, false, alloc),
		trim_loop_make({{0.25, 0.25}, {0.75, 0.25}, {0.75, 0.75}, {0.25, 0.75}}, true, alloc),
	}
	defer {
		for &loop in loops { trim_loop_destroy(&loop, alloc) }
	}
	ts := Trimmed_Surface{surf = &s, loops = loops[:], u_max = 1, v_max = 1, tol = 1e-10}
	verts, norms, tris, ok := trimmed_surface_tessellate(&ts, 8, 8, alloc)
	defer delete(verts, alloc)
	defer delete(norms, alloc)
	defer delete(tris, alloc)
	testing.expect(t, ok)
	if !ok { return }
	testing.expect(t, len(tris) == 96 && len(tris) < 2 * 8 * 8)
	testing.expect(t, len(verts) == 81 - 9 && len(norms) == len(verts))
	used := make([]bool, len(verts), alloc)
	defer delete(used, alloc)
	for tri in tris {
		for idx in tri {
			used[idx] = true
			testing.expect(t, norms[idx] == [3]f64{0, 0, 1})
		}
		a, b, c := verts[tri[0]], verts[tri[1]], verts[tri[2]]
		ab, ac := b - a, c - a
		testing.expect(t, ab[0] * ac[1] > ab[1] * ac[0])
		center := (a + b + c) / 3.0
		uv := [2]f64{center[0], center[1]}
		testing.expect(t, trim_loop_classify(&loops[0], uv, 0) == .Inside)
		testing.expect(t, trim_loop_classify(&loops[1], uv, 0) == .Outside)
	}
	for referenced in used { testing.expect(t, referenced) }

	// Exercise cleanup after allocation when the surface has no usable normal.
	s.ctrl[2], s.ctrl[3] = s.ctrl[0], s.ctrl[1]
	_, _, _, collapsed := trimmed_surface_tessellate(&ts, 4, 4, alloc)
	testing.expect(t, !collapsed)
}

@(test)
test_trim_invalid_grid :: proc(t: ^testing.T) {
	s := Surface{
		deg_u = 1, deg_v = 1, nu = 2, nv = 2,
		knots_u = {0, 0, 1, 1}, knots_v = {0, 0, 1, 1},
		ctrl = {{0, 0, 0}, {0, 1, 0}, {1, 0, 0}, {1, 1, 0}},
	}
	ts := Trimmed_Surface{u_max = 1, v_max = 1}
	_, _, _, nil_face := trimmed_surface_tessellate(nil, 1, 1)
	_, _, _, nil_surface := trimmed_surface_tessellate(&ts, 1, 1)
	ts.surf = &s
	_, _, _, zero_u := trimmed_surface_tessellate(&ts, 0, 1)
	_, _, _, negative_v := trimmed_surface_tessellate(&ts, 1, -1)
	ts.u_max = 0
	_, _, _, flat_u := trimmed_surface_tessellate(&ts, 1, 1)
	ts.u_max, ts.v_max = 1, 0
	_, _, _, flat_v := trimmed_surface_tessellate(&ts, 1, 1)
	testing.expect(t, !nil_face && !nil_surface && !zero_u && !negative_v && !flat_u && !flat_v)
}
