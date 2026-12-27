package mesh

import "core:fmt"
import "core:math"
import "core:mem"
import "core:testing"

// Role: Cross-format mesh I/O round-trip fidelity tests: Binary STL <-> ASCII Wavefront OBJ
//       <-> 3MF (ZIP STORED) archive, encoding each format's output into the next loader.
// Wiring: Exercises stl.odin, obj_export.odin, obj_import.odin, threemf_export.odin and
//         threemf_import.odin against a single truth mesh through a Tracking_Allocator, so a
//         parity drift or an allocator mismatch surfaces as a test failure, not silent rot.

MRT_EPS :: 1e-4

// Composite probe solid: a 10 mm box at the origin plus a disjoint 2 mm-leg tetrahedron offset to
// (20, 20, 20). Two closed shells keep the mesh watertight while giving it a non-zero centroid and
// a volume that is not a round number (1000 + 8/6 mm^3).
MRT_BOX_EDGE :: f32(10)
MRT_BOX_ORIGIN :: [3]f32{0, 0, 0}
MRT_BOX_SIZE :: [3]f32{MRT_BOX_EDGE, MRT_BOX_EDGE, MRT_BOX_EDGE}
MRT_TETRA_EDGE :: f32(2)
MRT_TETRA_ORIGIN :: [3]f32{20, 20, 20}
MRT_COMPOSITE_VOLUME :: 1000.0 + 8.0 / 6.0

// Two disjoint boxes (10 mm at the origin, 5 mm at (20, 20, 20)) with exact analytic volume/area.
MRT_SECOND_ORIGIN :: [3]f32{20, 20, 20}
MRT_SECOND_EDGE :: f32(5)
MRT_SECOND_SIZE :: [3]f32{MRT_SECOND_EDGE, MRT_SECOND_EDGE, MRT_SECOND_EDGE}
MRT_TWO_BOX_VOLUME :: 1000.0 + 125.0
MRT_TWO_BOX_AREA :: 600.0 + 150.0
MRT_TWO_BOX_MAX :: [3]f32{25, 25, 25}

// A unit cube written as six planar quads addressing vertices with negative relative indices.
MRT_QUAD_CUBE_OBJ :: `# mrt unit cube: 6 quads, negative relative vertex indices
v 0 0 0
v 1 0 0
v 1 1 0
v 0 1 0
v 0 0 1
v 1 0 1
v 1 1 1
v 0 1 1
f -8 -5 -6 -7
f -4 -3 -2 -1
f -8 -7 -3 -4
f -5 -1 -2 -6
f -8 -4 -1 -5
f -7 -6 -2 -3
`

// One pentagon plus one quad (positive indices) to pin the fan-triangulation corner count.
MRT_NGON_OBJ :: `# mrt pentagon + quad (fan triangulated: 3 + 2 = 5 triangles)
v 0 0 0
v 4 0 0
v 5 3 0
v 2 6 0
v 0 4 0
v 0 0 5
v 4 0 5
v 4 4 5
v 0 4 5
f 1 2 3 4 5
f 6 7 8 9
`

// Outward-wound triangles of the axis-aligned box [origin, origin + size].
@(private = "file")
mrt_box_triangles :: proc(origin: [3]f32, size: [3]f32) -> [12][3][3]f32 {
	ox, oy, oz := origin[0], origin[1], origin[2]
	ex := origin[0] + size[0]
	ey := origin[1] + size[1]
	ez := origin[2] + size[2]
	p000 := [3]f32{ox, oy, oz}
	p100 := [3]f32{ex, oy, oz}
	p110 := [3]f32{ex, ey, oz}
	p010 := [3]f32{ox, ey, oz}
	p001 := [3]f32{ox, oy, ez}
	p101 := [3]f32{ex, oy, ez}
	p111 := [3]f32{ex, ey, ez}
	p011 := [3]f32{ox, ey, ez}
	return [12][3][3]f32{
		// -Z
		{p000, p010, p110}, {p000, p110, p100},
		// +Z
		{p001, p101, p111}, {p001, p111, p011},
		// -Y
		{p000, p100, p101}, {p000, p101, p001},
		// +Y
		{p010, p011, p111}, {p010, p111, p110},
		// -X
		{p000, p001, p011}, {p000, p011, p010},
		// +X
		{p100, p110, p111}, {p100, p111, p101},
	}
}

// Outward-wound triangles of the right tetrahedron spanned by `edge` at `origin`.
@(private = "file")
mrt_tetra_triangles :: proc(origin: [3]f32, edge: f32) -> [4][3][3]f32 {
	ox, oy, oz := origin[0], origin[1], origin[2]
	p0 := [3]f32{ox, oy, oz}
	p1 := [3]f32{ox + edge, oy, oz}
	p2 := [3]f32{ox, oy + edge, oz}
	p3 := [3]f32{ox, oy, oz + edge}
	return [4][3][3]f32{
		{p0, p2, p1},
		{p0, p1, p3},
		{p0, p3, p2},
		{p1, p2, p3},
	}
}

// Box + offset tetrahedron: two closed shells, non-zero centroid, watertight.
@(private = "file")
mrt_composite_mesh :: proc(alloc: mem.Allocator) -> Tri_Mesh {
	tris: [16][3][3]f32
	box := mrt_box_triangles(MRT_BOX_ORIGIN, MRT_BOX_SIZE)
	tetra := mrt_tetra_triangles(MRT_TETRA_ORIGIN, MRT_TETRA_EDGE)
	copy(tris[:12], box[:])
	copy(tris[12:], tetra[:])
	return mesh_from_triangles(tris[:], alloc, true)
}

// Two geometrically disjoint closed boxes (volume/area are exactly additive).
@(private = "file")
mrt_two_boxes_mesh :: proc(alloc: mem.Allocator) -> Tri_Mesh {
	tris: [24][3][3]f32
	first := mrt_box_triangles(MRT_BOX_ORIGIN, MRT_BOX_SIZE)
	second := mrt_box_triangles(MRT_SECOND_ORIGIN, MRT_SECOND_SIZE)
	copy(tris[:12], first[:])
	copy(tris[12:], second[:])
	return mesh_from_triangles(tris[:], alloc, true)
}

// Every observable property of `got` must match `want` to MRT_EPS: triangle count, watertightness,
// signed volume, surface area and both bounding-box corners (the "zero leaks" geometry contract).
@(private = "file")
mrt_expect_parity :: proc(t: ^testing.T, got, want: ^Tri_Mesh, label: string) {
	testing.expect_value(t, got.tri_count, want.tri_count)
	testing.expect_value(t, len(got.idx), len(want.idx))
	testing.expect(t, got.watertight, fmt.tprintf("%s: round-tripped mesh must stay watertight", label))
	testing.expect(
		t,
		math.abs(got.volume_mm3 - want.volume_mm3) < MRT_EPS,
		fmt.tprintf("%s: volume %.9f != %.9f", label, got.volume_mm3, want.volume_mm3),
	)
	testing.expect(
		t,
		math.abs(got.surface_area_mm2 - want.surface_area_mm2) < MRT_EPS,
		fmt.tprintf("%s: area %.9f != %.9f", label, got.surface_area_mm2, want.surface_area_mm2),
	)
	for axis in 0 ..< 3 {
		testing.expect(
			t,
			math.abs(f64(got.bounds_min[axis]) - f64(want.bounds_min[axis])) < MRT_EPS,
			fmt.tprintf(
				"%s: bounds_min[%d] %.9f != %.9f",
				label,
				axis,
				got.bounds_min[axis],
				want.bounds_min[axis],
			),
		)
		testing.expect(
			t,
			math.abs(f64(got.bounds_max[axis]) - f64(want.bounds_max[axis])) < MRT_EPS,
			fmt.tprintf(
				"%s: bounds_max[%d] %.9f != %.9f",
				label,
				axis,
				got.bounds_max[axis],
				want.bounds_max[axis],
			),
		)
	}
}

// All leak reporting happens here, after the owning helper proc has run every `defer` cleanup.
@(private = "file")
mrt_expect_no_leaks :: proc(t: ^testing.T, tracker: ^mem.Tracking_Allocator, label: string) {
	for _, leak in tracker.allocation_map {
		testing.expect(
			t,
			false,
			fmt.tprintf("%s: leaked %v bytes at %v", label, leak.size, leak.location),
		)
	}
	for bad in tracker.bad_free_array {
		testing.expect(
			t,
			false,
			fmt.tprintf("%s: unmatched free of %v at %v", label, bad.memory, bad.location),
		)
	}
	testing.expect_value(t, len(tracker.allocation_map), 0)
	testing.expect_value(t, len(tracker.bad_free_array), 0)
}

// STL (binary) -> load -> OBJ (ASCII) -> load -> STL (binary) -> load, asserting full parity with
// the analytic source at every hop. Every buffer is freed through the allocator that produced it.
@(private = "file")
mrt_roundtrip_stl_obj_stl :: proc(t: ^testing.T, alloc: mem.Allocator) {
	src := mrt_composite_mesh(alloc)
	defer mesh_destroy(&src)
	testing.expect(t, src.watertight, "source composite mesh must be watertight")
	testing.expect(
		t,
		math.abs(src.volume_mm3 - MRT_COMPOSITE_VOLUME) < MRT_EPS,
		fmt.tprintf("source volume %.9f != analytic %.9f", src.volume_mm3, MRT_COMPOSITE_VOLUME),
	)
	testing.expect_value(t, src.tri_count, 16)

	stl_0 := stl_encode_binary(&src, "mrt stl->obj->stl", alloc)
	defer delete(stl_0, alloc)
	testing.expect(t, len(stl_0) == 84 + src.tri_count * 50, "binary STL must be exactly sized")

	m0, err0, ok0 := stl_load_bytes(stl_0, alloc, true)
	defer mesh_destroy(&m0)
	testing.expect(t, ok0, fmt.tprintf("binary STL load failed: %s", err0))
	if !ok0 {
		return
	}
	mrt_expect_parity(t, &m0, &src, "stl")

	obj_txt := obj_encode(&m0, true, 45.0, alloc, "mrt_part")
	defer delete(obj_txt, alloc)
	testing.expect(t, len(obj_txt) > 0, "OBJ encode of the STL mesh must produce text")
	testing.expect(t, len(obj_txt) < len(stl_0) * 12, "OBJ text must stay in a sane size class")

	m1, err1, ok1 := obj_load_bytes(transmute([]byte)obj_txt, alloc, true)
	defer mesh_destroy(&m1)
	testing.expect(t, ok1, fmt.tprintf("ASCII OBJ load failed: %s", err1))
	if !ok1 {
		return
	}
	mrt_expect_parity(t, &m1, &src, "stl->obj")

	stl_1 := stl_encode_binary(&m1, "mrt stl->obj->stl", alloc)
	defer delete(stl_1, alloc)
	m2, err2, ok2 := stl_load_bytes(stl_1, alloc, true)
	defer mesh_destroy(&m2)
	testing.expect(t, ok2, fmt.tprintf("re-encoded binary STL load failed: %s", err2))
	if !ok2 {
		return
	}
	mrt_expect_parity(t, &m2, &src, "stl->obj->stl")
	// Two independent closed shells must stay two closed shells (no welded-off triangles).
	testing.expect_value(t, m2.tri_count, 16)
}

// STL (binary) -> load -> 3MF archive -> load -> STL (binary) -> load, asserting full parity.
@(private = "file")
mrt_roundtrip_stl_3mf_stl :: proc(t: ^testing.T, alloc: mem.Allocator) {
	src := mrt_composite_mesh(alloc)
	defer mesh_destroy(&src)

	stl_0 := stl_encode_binary(&src, "mrt stl->3mf->stl", alloc)
	defer delete(stl_0, alloc)
	m0, err0, ok0 := stl_load_bytes(stl_0, alloc, true)
	defer mesh_destroy(&m0)
	testing.expect(t, ok0, fmt.tprintf("binary STL load failed: %s", err0))
	if !ok0 {
		return
	}

	archive := threemf_encode(&m0, "mrt_part", alloc)
	defer delete(archive, alloc)
	testing.expect(t, len(archive) > 0, "3MF encode must produce a ZIP archive")
	testing.expect(
		t,
		len(archive) >= 22 && archive[0] == 'P' && archive[1] == 'K',
		"3MF output must start with the PK local file header signature",
	)

	m1, err1, ok1 := threemf_load_bytes(archive, alloc, true)
	defer mesh_destroy(&m1)
	testing.expect(t, ok1, fmt.tprintf("3MF load failed: %s", err1))
	if !ok1 {
		return
	}
	mrt_expect_parity(t, &m1, &src, "stl->3mf")
	testing.expect_value(t, m1.tri_count, 16)

	stl_1 := stl_encode_binary(&m1, "mrt stl->3mf->stl", alloc)
	defer delete(stl_1, alloc)
	m2, err2, ok2 := stl_load_bytes(stl_1, alloc, true)
	defer mesh_destroy(&m2)
	testing.expect(t, ok2, fmt.tprintf("re-encoded binary STL load failed: %s", err2))
	if !ok2 {
		return
	}
	mrt_expect_parity(t, &m2, &src, "stl->3mf->stl")
}

// Negative relative indices + n-gon fan triangulation: a quad cube must yield exactly 12 outward
// triangles with volume 1 and watertight topology; a pentagon + quad must yield sum(k - 2) = 5.
@(private = "file")
mrt_obj_negative_indices_and_ngon :: proc(t: ^testing.T, alloc: mem.Allocator) {
	cube_txt := MRT_QUAD_CUBE_OBJ
	cube, cube_err, cube_ok := obj_load_bytes(transmute([]byte)cube_txt, alloc, true)
	defer mesh_destroy(&cube)
	testing.expect(t, cube_ok, fmt.tprintf("negative-index quad cube must load: %s", cube_err))
	if !cube_ok {
		return
	}
	// 6 quads * (4 - 2) = 12 triangles.
	testing.expect_value(t, cube.tri_count, 12)
	testing.expect(t, cube.watertight, "quad cube must be watertight")
	testing.expect(
		t,
		cube.volume_mm3 > 0,
		fmt.tprintf("quad cube must have positive (outward-wound) volume, got %.9f", cube.volume_mm3),
	)
	testing.expect(
		t,
		math.abs(cube.volume_mm3 - 1.0) < MRT_EPS,
		fmt.tprintf("quad cube volume %.9f != 1", cube.volume_mm3),
	)
	testing.expect(
		t,
		math.abs(cube.surface_area_mm2 - 6.0) < MRT_EPS,
		fmt.tprintf("quad cube area %.9f != 6", cube.surface_area_mm2),
	)
	for axis in 0 ..< 3 {
		testing.expect(
			t,
			math.abs(f64(cube.bounds_min[axis])) < MRT_EPS,
			fmt.tprintf("quad cube bounds_min[%d] must be 0", axis),
		)
		testing.expect(
			t,
			math.abs(f64(cube.bounds_max[axis]) - 1.0) < MRT_EPS,
			fmt.tprintf("quad cube bounds_max[%d] must be 1", axis),
		)
	}

	ngon_txt := MRT_NGON_OBJ
	ngon, ngon_err, ngon_ok := obj_load_bytes(transmute([]byte)ngon_txt, alloc, false)
	defer mesh_destroy(&ngon)
	testing.expect(t, ngon_ok, fmt.tprintf("pentagon + quad OBJ must load: %s", ngon_err))
	if !ngon_ok {
		return
	}
	// Pentagon: 5 - 2 = 3, quad: 4 - 2 = 2, so exactly 5 fan triangles.
	testing.expect_value(t, ngon.tri_count, 5)
	testing.expect_value(t, len(ngon.idx), 15)
	testing.expect(t, ngon.surface_area_mm2 > 0, "fan-triangulated n-gons must have positive area")
}

// Volume/area additivity of the two-box fixture, plus a bounding box that encloses both boxes.
@(private = "file")
mrt_expect_two_box_additive :: proc(t: ^testing.T, m: ^Tri_Mesh, label: string) {
	testing.expect(t, m.watertight, fmt.tprintf("%s: must stay watertight", label))
	testing.expect(
		t,
		math.abs(m.volume_mm3 - MRT_TWO_BOX_VOLUME) < MRT_EPS,
		fmt.tprintf("%s: volume %.9f != %.9f", label, m.volume_mm3, MRT_TWO_BOX_VOLUME),
	)
	testing.expect(
		t,
		math.abs(m.surface_area_mm2 - MRT_TWO_BOX_AREA) < MRT_EPS,
		fmt.tprintf("%s: area %.9f != %.9f", label, m.surface_area_mm2, MRT_TWO_BOX_AREA),
	)
	box_max := MRT_TWO_BOX_MAX
	for axis in 0 ..< 3 {
		testing.expect(
			t,
			f64(m.bounds_min[axis]) <= MRT_EPS,
			fmt.tprintf(
				"%s: bounds_min[%d] %.9f must enclose the origin box",
				label,
				axis,
				m.bounds_min[axis],
			),
		)
		testing.expect(
			t,
			f64(m.bounds_max[axis]) >= f64(box_max[axis]) - MRT_EPS,
			fmt.tprintf(
				"%s: bounds_max[%d] %.9f must enclose the offset box",
				label,
				axis,
				m.bounds_max[axis],
			),
		)
		testing.expect(
			t,
			math.abs(f64(m.bounds_max[axis]) - f64(box_max[axis])) < MRT_EPS,
			fmt.tprintf(
				"%s: bounds_max[%d] %.9f != %.9f",
				label,
				axis,
				m.bounds_max[axis],
				box_max[axis],
			),
		)
	}
}

// 2-disjoint-box additivity: volume and area are exactly additive across OBJ and 3MF round-trips,
// and the bounding box must enclose both components.
@(private = "file")
mrt_two_component_additivity :: proc(t: ^testing.T, alloc: mem.Allocator) {
	src := mrt_two_boxes_mesh(alloc)
	defer mesh_destroy(&src)
	testing.expect(t, src.watertight, "two-box source must be watertight")
	testing.expect_value(t, src.tri_count, 24)

	// OBJ hop.
	obj_txt := obj_encode(&src, false, 45.0, alloc, "mrt_two_boxes")
	defer delete(obj_txt, alloc)
	m_obj, obj_err, obj_ok := obj_load_bytes(transmute([]byte)obj_txt, alloc, true)
	defer mesh_destroy(&m_obj)
	testing.expect(t, obj_ok, fmt.tprintf("two-box OBJ load failed: %s", obj_err))
	if obj_ok {
		mrt_expect_two_box_additive(t, &m_obj, "two-box obj")
	}

	// 3MF hop.
	archive := threemf_encode(&src, "mrt_two_boxes", alloc)
	defer delete(archive, alloc)
	testing.expect(t, len(archive) > 0, "two-box 3MF encode must produce an archive")
	m_3mf, mf_err, mf_ok := threemf_load_bytes(archive, alloc, true)
	defer mesh_destroy(&m_3mf)
	testing.expect(t, mf_ok, fmt.tprintf("two-box 3MF load failed: %s", mf_err))
	if mf_ok {
		mrt_expect_two_box_additive(t, &m_3mf, "two-box 3mf")
	}
}

@(test)
test_mesh_roundtrip_stl_obj_stl :: proc(t: ^testing.T) {
	tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tracker, context.allocator)
	defer mem.tracking_allocator_destroy(&tracker)
	alloc := mem.tracking_allocator(&tracker)

	mrt_roundtrip_stl_obj_stl(t, alloc)

	mrt_expect_no_leaks(t, &tracker, "stl->obj->stl")
}

@(test)
test_mesh_roundtrip_stl_3mf_stl :: proc(t: ^testing.T) {
	tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tracker, context.allocator)
	defer mem.tracking_allocator_destroy(&tracker)
	alloc := mem.tracking_allocator(&tracker)

	mrt_roundtrip_stl_3mf_stl(t, alloc)

	mrt_expect_no_leaks(t, &tracker, "stl->3mf->stl")
}

@(test)
test_mesh_roundtrip_obj_negative_indices_and_ngon :: proc(t: ^testing.T) {
	tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tracker, context.allocator)
	defer mem.tracking_allocator_destroy(&tracker)
	alloc := mem.tracking_allocator(&tracker)

	mrt_obj_negative_indices_and_ngon(t, alloc)

	mrt_expect_no_leaks(t, &tracker, "obj negative indices + n-gon")
}

@(test)
test_mesh_roundtrip_multi_component_volume_additivity :: proc(t: ^testing.T) {
	tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tracker, context.allocator)
	defer mem.tracking_allocator_destroy(&tracker)
	alloc := mem.tracking_allocator(&tracker)

	mrt_two_component_additivity(t, alloc)

	mrt_expect_no_leaks(t, &tracker, "two-component additivity")
}
