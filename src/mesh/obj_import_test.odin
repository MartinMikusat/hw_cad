package mesh

import "core:fmt"
import "core:math"
import "core:mem"
import "core:strings"
import "core:testing"

// Role: Verifies the Wavefront ASCII OBJ importer round-trips obj_encode output and rejects
//       malformed/empty input with descriptive errors and zero leaked allocations.
// Wiring: Exercises obj_load_bytes against boxes built by mesh_from_triangles/make_box_mesh.

OBJ_IMPORT_EPS :: 1e-3

obj_import_expect_same_mesh :: proc(t: ^testing.T, got, src: ^Tri_Mesh, label: string) {
	testing.expect_value(t, got.tri_count, src.tri_count)
	testing.expect_value(t, len(got.idx), len(src.idx))
	testing.expect_value(t, len(got.vx), len(src.vx))
	testing.expect(t, got.watertight, fmt.tprintf("%s: imported mesh must stay watertight", label))
	testing.expect(
		t,
		math.abs(got.volume_mm3 - src.volume_mm3) < OBJ_IMPORT_EPS,
		fmt.tprintf("%s: volume %.6f != source %.6f", label, got.volume_mm3, src.volume_mm3),
	)
	testing.expect(
		t,
		math.abs(got.surface_area_mm2 - src.surface_area_mm2) < OBJ_IMPORT_EPS,
		fmt.tprintf("%s: area %.6f != source %.6f", label, got.surface_area_mm2, src.surface_area_mm2),
	)
	for axis in 0 ..< 3 {
		testing.expect(
			t,
			math.abs(f64(got.bounds_min[axis]) - f64(src.bounds_min[axis])) < 1e-4,
			fmt.tprintf("%s: bounds_min[%d] mismatch", label, axis),
		)
		testing.expect(
			t,
			math.abs(f64(got.bounds_max[axis]) - f64(src.bounds_max[axis])) < 1e-4,
			fmt.tprintf("%s: bounds_max[%d] mismatch", label, axis),
		)
	}
}

@(test)
test_obj_import_roundtrip_box_smooth :: proc(t: ^testing.T) {
	src := make_box_mesh(f32(10), f32(20), f32(30))
	defer mesh_destroy(&src)

	txt := obj_encode(&src, true)
	defer delete(txt)

	m, err_msg, ok := obj_load_bytes(transmute([]byte)txt, context.allocator, true)
	defer mesh_destroy(&m)
	testing.expect(t, ok, fmt.tprintf("smooth round-trip import failed: %s", err_msg))
	if !ok {
		return
	}
	obj_import_expect_same_mesh(t, &m, &src, "smooth")
	// 12 outward-wound box triangles must survive unchanged (no extra welding or splits).
	testing.expect_value(t, m.tri_count, 12)
	testing.expect(t, math.abs(m.volume_mm3 - 6000.0) < OBJ_IMPORT_EPS, "box volume must be 6000")
}

@(test)
test_obj_import_roundtrip_box_flat :: proc(t: ^testing.T) {
	src := make_box_mesh(f32(10), f32(20), f32(30))
	defer mesh_destroy(&src)

	txt := obj_encode(&src, false)
	defer delete(txt)

	m, err_msg, ok := obj_load_bytes(transmute([]byte)txt, context.allocator, true)
	defer mesh_destroy(&m)
	testing.expect(t, ok, fmt.tprintf("flat round-trip import failed: %s", err_msg))
	if !ok {
		return
	}
	obj_import_expect_same_mesh(t, &m, &src, "flat")
	testing.expect_value(t, m.tri_count, 12)
}

@(test)
test_obj_import_quad_and_negative_indices :: proc(t: ^testing.T) {
	quad := "v 0 0 0\nv 1 0 0\nv 1 1 0\nv 0 1 0\nf 1 2 3 4\n"
	mq, err_q, ok_q := obj_load_bytes(transmute([]byte)quad, context.allocator, false)
	defer mesh_destroy(&mq)
	testing.expect(t, ok_q, fmt.tprintf("quad import failed: %s", err_q))
	if !ok_q {
		return
	}
	testing.expect_value(t, mq.tri_count, 2)
	testing.expect_value(t, len(mq.vx), 6)
	testing.expect(t, math.abs(f64(mq.bounds_max[0]) - 1.0) < 1e-6, "quad x extent must be 1")
	testing.expect(t, math.abs(f64(mq.bounds_max[1]) - 1.0) < 1e-6, "quad y extent must be 1")
	expected := [6][3]f32{{0, 0, 0}, {1, 0, 0}, {1, 1, 0}, {0, 0, 0}, {1, 1, 0}, {0, 1, 0}}
	for p, i in expected {
		vi := mq.idx[i]
		testing.expect_value(t, mq.vx[vi], p[0])
		testing.expect_value(t, mq.vy[vi], p[1])
		testing.expect_value(t, mq.vz[vi], p[2])
	}

	neg := "v 0 0 0\nv 1 0 0\nv 1 1 0\nv 0 1 0\nf -4 -3 -2 -1\n"
	mn, err_n, ok_n := obj_load_bytes(transmute([]byte)neg, context.allocator, false)
	defer mesh_destroy(&mn)
	testing.expect(t, ok_n, fmt.tprintf("negative-index import failed: %s", err_n))
	if !ok_n {
		return
	}
	testing.expect_value(t, mn.tri_count, 2)
	// Relative negative indices must resolve to exactly the same corners as positive ones.
	for i := 0; i < mn.tri_count * 3; i += 1 {
		testing.expect_value(t, mn.idx[i], mq.idx[i])
		testing.expect(
			t,
			math.abs(f64(mn.vx[i]) - f64(mq.vx[i])) < 1e-6,
			fmt.tprintf("negative index x[%d] mismatch", i),
		)
		testing.expect(
			t,
			math.abs(f64(mn.vy[i]) - f64(mq.vy[i])) < 1e-6,
			fmt.tprintf("negative index y[%d] mismatch", i),
		)
	}
}

@(test)
test_obj_import_comments_crlf_and_vt_vn_tokens :: proc(t: ^testing.T) {
	// Comment-only and non-geometry lines (vt/vn/g/o/s/usemtl/mtllib) must be skipped, CRLF
	// endings stripped, and every `v/vt/vn` corner form must resolve to its position.
	crlf := "# hw_cad crlf triangle\r\n# second comment\r\n\r\nv 0 0 0\r\nv 1 0 0\r\nv 0 1 0\r\nvt 0 0\r\nvn 0 0 1\r\n# tail\r\ng g1\r\no obj1\r\nusemtl steel\r\nmtllib m.mtl\r\ns off\r\nf 1/1/1 2/2/2 3/3/3\r\n"
	m, err_msg, ok := obj_load_bytes(transmute([]byte)crlf, context.allocator, false)
	defer mesh_destroy(&m)
	testing.expect(t, ok, fmt.tprintf("CRLF/vt/vn import failed: %s", err_msg))
	if !ok {
		return
	}
	testing.expect_value(t, m.tri_count, 1)
	testing.expect_value(t, len(m.vx), 3)
	testing.expect(t, math.abs(f64(m.vx[1]) - 1.0) < 1e-6, "vertex 1 x must be 1")
	testing.expect(t, math.abs(f64(m.vy[2]) - 1.0) < 1e-6, "vertex 2 y must be 1")

	// `f v//vn` (position + normal only) form.
	pos_nrm := "v 0 0 0\nv 2 0 0\nv 0 2 0\nvn 0 0 1\nf 1//1 2//2 3//3\n"
	mn, err_n, ok_n := obj_load_bytes(transmute([]byte)pos_nrm, context.allocator, false)
	defer mesh_destroy(&mn)
	testing.expect(t, ok_n, fmt.tprintf("`v//vn` import failed: %s", err_n))
	if ok_n {
		testing.expect_value(t, mn.tri_count, 1)
		testing.expect(t, math.abs(f64(mn.vx[1]) - 2.0) < 1e-6, "`v//vn` vertex 1 x must be 2")
	}

	// `f v/vt` (position + texcoord only) form.
	pos_uv := "\nv 0 0 0\n\nv 3 0 0\nv 0 3 0\nvt 0 0\nf 1/1 2/1 3/1\n"
	mt, err_t, ok_t := obj_load_bytes(transmute([]byte)pos_uv, context.allocator, false)
	defer mesh_destroy(&mt)
	testing.expect(t, ok_t, fmt.tprintf("`v/vt` import failed: %s", err_t))
	if ok_t {
		testing.expect_value(t, mt.tri_count, 1)
		testing.expect(t, math.abs(f64(mt.vx[1]) - 3.0) < 1e-6, "`v/vt` vertex 1 x must be 3")
	}
}

@(test)
test_obj_import_rejects_bad_index :: proc(t: ^testing.T) {
	oob := "v 0 0 0\nv 1 0 0\nv 0 1 0\nf 1 2 99\n"
	m1, err1, ok1 := obj_load_bytes(transmute([]byte)oob, context.allocator, false)
	defer mesh_destroy(&m1)
	testing.expect(t, !ok1, "out-of-range positive index must be rejected")
	testing.expect(t, len(err1) > 0, "rejection must carry a descriptive err_msg")

	neg_oob := "v 0 0 0\nv 1 0 0\nv 0 1 0\nf -9 -3 -2\n"
	m2, err2, ok2 := obj_load_bytes(transmute([]byte)neg_oob, context.allocator, false)
	defer mesh_destroy(&m2)
	testing.expect(t, !ok2, "out-of-range negative index must be rejected")
	testing.expect(t, len(err2) > 0, "rejection must carry a descriptive err_msg")

	zero_idx := "v 0 0 0\nv 1 0 0\nv 0 1 0\nf 0 1 2\n"
	m3, err3, ok3 := obj_load_bytes(transmute([]byte)zero_idx, context.allocator, false)
	defer mesh_destroy(&m3)
	testing.expect(t, !ok3, "1-based OBJ index 0 must be rejected")
	testing.expect(t, len(err3) > 0, "rejection must carry a descriptive err_msg")

	short_face := "v 0 0 0\nv 1 0 0\nv 0 1 0\nf 1 2\n"
	m4, err4, ok4 := obj_load_bytes(transmute([]byte)short_face, context.allocator, false)
	defer mesh_destroy(&m4)
	testing.expect(t, !ok4, "a face with fewer than 3 vertices must be rejected")
	testing.expect(t, len(err4) > 0, "rejection must carry a descriptive err_msg")
}

@(test)
test_obj_import_rejects_empty :: proc(t: ^testing.T) {
	empty := ""
	m1, err1, ok1 := obj_load_bytes(transmute([]byte)empty, context.allocator, false)
	defer mesh_destroy(&m1)
	testing.expect(t, !ok1, "empty input must be rejected")
	testing.expect(t, len(err1) > 0, "empty input rejection must carry an err_msg")

	comments_only := "# nothing but comments\n\nvt 0 0\nvn 0 0 1\ng only\n"
	m2, err2, ok2 := obj_load_bytes(transmute([]byte)comments_only, context.allocator, false)
	defer mesh_destroy(&m2)
	testing.expect(t, !ok2, "OBJ with 0 faces must be rejected")
	testing.expect(t, len(err2) > 0, "0-face rejection must carry an err_msg")

	verts_only := "v 0 0 0\nv 1 0 0\nv 0 1 0\n"
	m3, err3, ok3 := obj_load_bytes(transmute([]byte)verts_only, context.allocator, false)
	defer mesh_destroy(&m3)
	testing.expect(t, !ok3, "vertices without faces must be rejected")
	testing.expect(t, len(err3) > 0, "vertex-only rejection must carry an err_msg")
}

@(test)
test_obj_import_no_leaks :: proc(t: ^testing.T) {
	src := make_box_mesh(f32(4), f32(4), f32(4))
	defer mesh_destroy(&src)

	txt := obj_encode(&src, true)
	defer delete(txt)

	tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tracker, context.allocator)
	defer mem.tracking_allocator_destroy(&tracker)
	alloc := mem.tracking_allocator(&tracker)

	m, err_msg, ok := obj_load_bytes(transmute([]byte)txt, alloc, true)
	testing.expect(t, ok, fmt.tprintf("tracked import failed: %s", err_msg))
	testing.expect_value(t, m.tri_count, src.tri_count)
	if !ok {
		return
	}
	mesh_destroy(&m)

	testing.expect_value(t, len(tracker.allocation_map), 0)
	testing.expect_value(t, len(tracker.bad_free_array), 0)
}

@(test)
test_obj_import_rejects_non_finite_coordinates :: proc(t: ^testing.T) {
	// `nan`, `inf` and `-inf` all parse as f32 but would poison bounds/volume/repair downstream,
	// so each must be rejected with a line-numbered error naming the offending token.
	nan_x := "v nan 0 0\nv 1 0 0\nv 0 1 0\nf 1 2 3\n"
	m1, err1, ok1 := obj_load_bytes(transmute([]byte)nan_x, context.allocator, false)
	defer mesh_destroy(&m1)
	testing.expect(t, !ok1, "`v nan` must be rejected")
	testing.expect(t, len(err1) > 0, "NaN rejection must carry a descriptive err_msg")
	testing.expect(
		t,
		strings.contains(err1, "line 1"),
		fmt.tprintf("NaN rejection must name the offending line, got %q", err1),
	)

	inf_y := "v 0 0 0\nv 1 inf 0\nv 0 1 0\nf 1 2 3\n"
	m2, err2, ok2 := obj_load_bytes(transmute([]byte)inf_y, context.allocator, false)
	defer mesh_destroy(&m2)
	testing.expect(t, !ok2, "`v inf` must be rejected")
	testing.expect(t, len(err2) > 0, "Inf rejection must carry a descriptive err_msg")

	neg_inf_z := "v 0 0 0\nv 1 0 0\nv 0 1 -inf\nf 1 2 3\n"
	m3, err3, ok3 := obj_load_bytes(transmute([]byte)neg_inf_z, context.allocator, false)
	defer mesh_destroy(&m3)
	testing.expect(t, !ok3, "`v -inf` must be rejected")
	testing.expect(t, len(err3) > 0, "negative Inf rejection must carry a descriptive err_msg")

	// Finite extremes must still load: the guard rejects only non-finite values.
	finite := "v -1e30 0 0\nv 1e30 0 0\nv 0 1 0\nf 1 2 3\n"
	m4, err4, ok4 := obj_load_bytes(transmute([]byte)finite, context.allocator, false)
	defer mesh_destroy(&m4)
	testing.expect(t, ok4, fmt.tprintf("finite extreme coordinates must load: %s", err4))
	if ok4 {
		testing.expect_value(t, m4.tri_count, 1)
	}
}

@(test)
test_obj_import_inline_face_comment :: proc(t: ^testing.T) {
	// A trailing `# comment` on an `f` line must terminate the corner list, not be parsed as an
	// index (which used to fail the whole import).
	txt := "v 0 0 0\nv 1 0 0\nv 0 1 0\nf 1 2 3 # up facing triangle\n"
	m, err_msg, ok := obj_load_bytes(transmute([]byte)txt, context.allocator, false)
	defer mesh_destroy(&m)
	testing.expect(t, ok, fmt.tprintf("inline `#` comment on `f` failed: %s", err_msg))
	if !ok {
		return
	}
	testing.expect_value(t, m.tri_count, 1)
	testing.expect_value(t, len(m.vx), 3)

	// The comment must also truncate after an n-gon, keeping the full fan below it.
	quad := "v 0 0 0\nv 1 0 0\nv 1 1 0\nv 0 1 0\nf 1 2 3 4 #quad steel\n"
	mq, err_q, ok_q := obj_load_bytes(transmute([]byte)quad, context.allocator, false)
	defer mesh_destroy(&mq)
	testing.expect(t, ok_q, fmt.tprintf("inline `#` comment on quad `f` failed: %s", err_q))
	if ok_q {
		testing.expect_value(t, mq.tri_count, 2)
	}
}

@(test)
test_obj_import_skips_degenerate_face_corners :: proc(t: ^testing.T) {
	// Repeated indices produce zero-area slivers that break winding/repair; they must be skipped
	// while the non-degenerate fan triangles of the same face are still emitted.
	txt := "v 0 0 0\nv 1 0 0\nv 1 1 0\nv 0 1 0\nf 1 2 2 3\n"
	m, err_msg, ok := obj_load_bytes(transmute([]byte)txt, context.allocator, false)
	defer mesh_destroy(&m)
	testing.expect(t, ok, fmt.tprintf("duplicate-corner quad import failed: %s", err_msg))
	if !ok {
		return
	}
	testing.expect_value(t, m.tri_count, 1)

	// A leading duplicate (`f 1 1 2 3`) is equally degenerate for the first fan triangle.
	lead := "v 0 0 0\nv 1 0 0\nv 1 1 0\nv 0 1 0\nf 1 1 2 3\n"
	ml, err_l, ok_l := obj_load_bytes(transmute([]byte)lead, context.allocator, false)
	defer mesh_destroy(&ml)
	testing.expect(t, ok_l, fmt.tprintf("leading duplicate quad import failed: %s", err_l))
	if ok_l {
		testing.expect_value(t, ml.tri_count, 1)
	}

	// A face that is entirely degenerate carries no geometry and must be reported, not emitted.
	all_dup := "v 0 0 0\nv 1 0 0\nv 0 1 0\nf 1 2 2\n"
	md, err_d, ok_d := obj_load_bytes(transmute([]byte)all_dup, context.allocator, false)
	defer mesh_destroy(&md)
	testing.expect(t, !ok_d, "an all-degenerate face must not produce an empty-but-ok mesh")
	testing.expect(t, len(err_d) > 0, "all-degenerate rejection must carry an err_msg")

	// Sanity: a clean quad still fans into exactly two triangles.
	clean := "v 0 0 0\nv 1 0 0\nv 1 1 0\nv 0 1 0\nf 1 2 3 4\n"
	mc, err_c, ok_c := obj_load_bytes(transmute([]byte)clean, context.allocator, false)
	defer mesh_destroy(&mc)
	testing.expect(t, ok_c, fmt.tprintf("clean quad import failed: %s", err_c))
	if ok_c {
		testing.expect_value(t, mc.tri_count, 2)
	}
}

@(test)
test_obj_import_loop_no_growth :: proc(t: ^testing.T) {
	// Scratch buffers must come from `context.allocator` (freed by `defer delete`) rather than the
	// temp allocator, so loading many OBJ files in one loop cannot grow memory without bound.
	src := make_box_mesh(f32(6), f32(5), f32(4))
	defer mesh_destroy(&src)

	txt := obj_encode(&src, true)
	defer delete(txt)

	tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tracker, context.allocator)
	defer mem.tracking_allocator_destroy(&tracker)

	prev_allocator := context.allocator
	context.allocator = mem.tracking_allocator(&tracker)
	defer context.allocator = prev_allocator

	for i := 0; i < 32; i += 1 {
		m, err_msg, ok := obj_load_bytes(transmute([]byte)txt, context.allocator, true)
		testing.expect(t, ok, fmt.tprintf("loop import %d failed: %s", i, err_msg))
		if ok {
			testing.expect_value(t, m.tri_count, src.tri_count)
			mesh_destroy(&m)
		}
		// Nothing may stay live between iterations: every scratch buffer is released per call.
		testing.expect_value(t, len(tracker.allocation_map), 0)
	}

	testing.expect_value(t, len(tracker.bad_free_array), 0)
}
