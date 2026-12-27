package brep

import "core:math"
import "core:testing"
import ir "hwcad:ir"
import "hwcad:mesh"

section_test_circle :: proc(radius: f64, count: int) -> [][2]f64 {
	loop := make([][2]f64, count, context.temp_allocator)
	for i in 0 ..< count {
		a := 2 * math.PI * f64(i) / f64(count)
		loop[i] = {radius * math.cos(a), radius * math.sin(a)}
	}
	return loop
}

section_test_point :: proc(m: mesh.Tri_Mesh, k: int) -> [3]f64 {
	return {f64(m.vx[k]), f64(m.vy[k]), f64(m.vz[k])}
}

@(test)
test_loft_rectangle :: proc(t: ^testing.T) {
	doc: ir.Document
	ir.document_init(&doc, "rectangles")
	defer ir.document_destroy(&doc)
	// Reverse the top winding and move its seam to the opposite corner.
	loops := [][][2]f64{
		{{0, 0}, {20, 0}, {20, 10}, {0, 10}},
		{{20, 10}, {20, 0}, {0, 0}, {0, 10}},
	}
	m, _, err := loft_profiles_mesh(&doc, "block", loops, []f64{0, 15})
	defer mesh.mesh_destroy(&m)
	testing.expect_value(t, err.kind, ir.Error_Kind.None)
	testing.expect(t, m.watertight)
	testing.expect(t, math.abs(m.volume_mm3 - 3000) < 3)
	testing.expect_value(t, len(m.vx), 8)
}

@(test)
test_loft_square_circle :: proc(t: ^testing.T) {
	doc: ir.Document
	ir.document_init(&doc, "transition")
	defer ir.document_destroy(&doc)
	square := [][2]f64{{-10, -10}, {10, -10}, {10, 10}, {-10, 10}}
	loops := [][][2]f64{square, section_test_circle(10, 24)}
	m, fid, err := loft_profiles_mesh(&doc, "transition", loops, []f64{0, 20})
	defer mesh.mesh_destroy(&m)
	testing.expect_value(t, err.kind, ir.Error_Kind.None)
	if err.kind != .None {
		return
	}
	testing.expect(t, m.watertight)
	testing.expect_value(t, len(m.vx), 64)
	expected := 0.5 * (400 + math.PI * 100) * 20
	testing.expect(t, math.abs(m.volume_mm3 - expected) < expected * 0.05)
	// The square extends beyond the top circle. Its circumradius squared is 200.
	testing.expect(t, m.volume_mm3 > math.PI * 100 * 20 / 3)
	testing.expect(t, m.volume_mm3 < math.PI * 200 * 20)
	testing.expect_value(t, doc.features[0].kind, ir.Feature_Kind.Loft)
	testing.expect_value(t, len(doc.provenance), 35)
	for entry in doc.provenance {
		testing.expect_value(t, entry.feature_id, fid)
	}
}

@(test)
test_sweep_straight :: proc(t: ^testing.T) {
	doc: ir.Document
	ir.document_init(&doc, "pipe")
	defer ir.document_destroy(&doc)
	path := [][3]f64{{1, 2, 3}, {19, 26, 3}}
	m, fid, err := sweep_profile_along_path_mesh(&doc, "pipe", section_test_circle(2, 24), path)
	defer mesh.mesh_destroy(&m)
	testing.expect_value(t, err.kind, ir.Error_Kind.None)
	if err.kind != .None {
		return
	}
	testing.expect(t, m.watertight)
	expected := math.PI * 4 * 30
	testing.expect(t, math.abs(m.volume_mm3 - expected) < expected * 0.02)
	testing.expect_value(t, doc.features[0].kind, ir.Feature_Kind.Sweep)
	testing.expect_value(t, doc.features[0].id, fid)
	testing.expect_value(t, len(doc.provenance), 27)
	// The first 22 triangles cap the start, the next 22 cap the end.
	for i in 0 ..< 44 {
		sign := f32(-1) if i < 22 else f32(1)
		testing.expect(t, sign * (0.6*m.nx[i] + 0.8*m.ny[i]) > 0.999)
	}
}

@(test)
test_sweep_closed_torus :: proc(t: ^testing.T) {
	doc: ir.Document
	ir.document_init(&doc, "torus")
	defer ir.document_destroy(&doc)
	path: [48][3]f64
	for p, i in section_test_circle(15, len(path)) {
		path[i] = {p[0], p[1], 0}
	}
	m, _, err := sweep_profile_along_path_mesh(&doc, "torus", section_test_circle(3, 32), path[:], true)
	defer mesh.mesh_destroy(&m)
	testing.expect_value(t, err.kind, ir.Error_Kind.None)
	testing.expect(t, m.watertight)
	expected := 2 * math.PI * math.PI * 15 * 9
	testing.expect(t, math.abs(m.volume_mm3 - expected) < expected * 0.02)
	testing.expect_value(t, len(m.vx), 48 * 32)
	testing.expect_value(t, m.tri_count, 2 * 48 * 32)
	testing.expect_value(t, len(doc.provenance), 33)
}

@(test)
test_sweep_inflection :: proc(t: ^testing.T) {
	doc: ir.Document
	ir.document_init(&doc, "inflection")
	defer ir.document_destroy(&doc)
	path: [33][3]f64
	for i in 0 ..< len(path) {
		x := f64(i) - 16
		path[i] = {x, 4 * math.sin(x * math.PI / 16), 0}
	}
	m, _, err := sweep_profile_along_path_mesh(&doc, "S", section_test_circle(1, 24), path[:])
	defer mesh.mesh_destroy(&m)
	testing.expect_value(t, err.kind, ir.Error_Kind.None)
	if err.kind != .None {
		return
	}
	testing.expect(t, profile_mesh_valid(&m))
	// Follow one material point through the inflection. A frame flip reverses it.
	prev: [3]f64
	for p, i in path {
		j := i * 24
		r := [3]f64{f64(m.vx[j]), f64(m.vy[j]), f64(m.vz[j])} - p
		testing.expect(t, math.abs(csg_dot(r, r) - 1) < 1e-5)
		if i > 0 {
			testing.expect(t, csg_dot(prev, r) > 0.95)
		}
		prev = r
	}
}

@(test)
test_loft_equal_count_uneven_spacing :: proc(t: ^testing.T) {
	doc: ir.Document
	ir.document_init(&doc, "uneven spacing")
	defer ir.document_destroy(&doc)
	// Equal vertex counts with the extra samples at different places on the same
	// edge: both sections must keep their own corners instead of one of them being
	// re-parameterized uniformly, so the walls stay untwisted and the prism holds.
	bottom := [][2]f64{{0, 0}, {4, 0}, {8, 0}, {20, 0}, {20, 10}, {0, 10}}
	top := [][2]f64{{0, 0}, {12, 0}, {16, 0}, {20, 0}, {20, 10}, {0, 10}}
	m, _, err := loft_profiles_mesh(&doc, "uneven spacing", [][][2]f64{bottom, top}, []f64{0, 5})
	defer mesh.mesh_destroy(&m)
	testing.expect_value(t, err.kind, ir.Error_Kind.None)
	if err.kind != .None {
		return
	}
	testing.expect(t, m.watertight)
	testing.expect_value(t, len(m.vx), 12)
	// Both sections enclose the same 20 x 10 rectangle (200 mm^2), height 5 -> 1000 mm^3.
	testing.expect(t, math.abs(m.volume_mm3 - 1000) < 3)
	// Every wall quad must stay planar in one side plane of that square. A twisted
	// vertex correspondence would skew it even though the footprint is identical.
	for j in 0 ..< 6 {
		next := j + 1
		if next == 6 {
			next = 0
		}
		a := section_test_point(m, j)
		b := section_test_point(m, 6+j)
		c := section_test_point(m, 6+next)
		d := section_test_point(m, next)
		nrm := csg_cross(b - a, c - a)
		nl := math.sqrt(csg_dot(nrm, nrm))
		testing.expect(t, nl > 1e-6 && math.abs(csg_dot(nrm, d - a)) / nl < 1e-3)
	}
}

@(test)
test_sweep_closed_sharp_path :: proc(t: ^testing.T) {
	doc: ir.Document
	ir.document_init(&doc, "sharp")
	defer ir.document_destroy(&doc)
	// A square loop chamfered at each corner: two nearby stations per 45 degree
	// turn, which is where the transported frame is closest to degenerate.
	path := [][3]f64{
		{0, 2, 0},
		{2, 0, 0},
		{18, 0, 0},
		{20, 2, 0},
		{20, 18, 0},
		{18, 20, 0},
		{2, 20, 0},
		{0, 18, 0},
	}
	m, fid, err := sweep_profile_along_path_mesh(&doc, "sharp", section_test_circle(2, 16), path, true)
	defer mesh.mesh_destroy(&m)
	testing.expect_value(t, err.kind, ir.Error_Kind.None)
	if err.kind != .None {
		return
	}
	testing.expect(t, m.watertight)
	testing.expect(t, fid != 0)
	testing.expect_value(t, len(m.vx), len(path) * 16)
	// A finite, unit and perpendicular frame keeps every ring at the profile radius.
	for origin, i in path {
		for j in 0 ..< 16 {
			k := i * 16 + j
			d := [3]f64{f64(m.vx[k]), f64(m.vy[k]), f64(m.vz[k])} - origin
			testing.expect(t, math.abs(math.sqrt(csg_dot(d, d)) - 2) < 1e-3)
		}
	}
	perimeter: f64
	for p, i in path {
		q := path[(i+1) % len(path)]
		d := q - p
		perimeter += math.sqrt(csg_dot(d, d))
	}
	// 16-gon area (16*0.5*r^2*sin(pi/8)) tilted by half the 45-degree corner turn (cos(22.5 deg))
	// gives the true swept volume at these mitered stations.
	expected := 16.0 * 0.5 * 4.0 * math.sin(math.PI / 8.0) * math.cos(math.PI / 8.0) * perimeter
	testing.expectf(t, math.abs(m.volume_mm3 - expected) < expected * 0.02, "got volume %.3f, expected %.3f", m.volume_mm3, expected)
}

@(test)
test_section_invalid_inputs :: proc(t: ^testing.T) {
	doc: ir.Document
	ir.document_init(&doc, "invalid")
	defer ir.document_destroy(&doc)
	tri := [][2]f64{{0, 0}, {2, 0}, {0, 2}}
	line := [][2]f64{{0, 0}, {1, 0}, {2, 0}}
	for levels in ([][]f64{{0}, {1, 1}, {2, 1}}) {
		m, fid, err := loft_profiles_mesh(&doc, "bad heights", [][][2]f64{tri, tri}, levels)
		defer mesh.mesh_destroy(&m)
		testing.expect(t, err.kind != .None && fid == 0)
	}
	path := [][3]f64{{0, 0, 0}, {0, 0, 10}}
	for loop in ([][][2]f64{line, tri[:2]}) {
		a, af, ae := loft_profiles_mesh(&doc, "bad section", [][][2]f64{tri, loop}, []f64{0, 1})
		defer mesh.mesh_destroy(&a)
		b, bf, be := sweep_profile_along_path_mesh(&doc, "bad profile", loop, path)
		defer mesh.mesh_destroy(&b)
		testing.expect(t, ae.kind != .None && af == 0)
		testing.expect(t, be.kind != .None && bf == 0)
	}
	short, _, short_err := sweep_profile_along_path_mesh(&doc, "short", tri, path, true)
	defer mesh.mesh_destroy(&short)
	testing.expect(t, short_err.kind != .None)
	path[1] = path[0]
	repeated, _, repeated_err := sweep_profile_along_path_mesh(&doc, "duplicate", tri, path)
	defer mesh.mesh_destroy(&repeated)
	testing.expect(t, repeated_err.kind != .None)
	// Distinct f64 heights collapse in the output f32 mesh after allocation.
	flat, _, flat_err := loft_profiles_mesh(&doc, "flat", [][][2]f64{tri, tri}, []f64{1, 1 + 1e-10})
	defer mesh.mesh_destroy(&flat)
	testing.expect(t, flat_err.kind != .None)
	testing.expect_value(t, len(doc.features), 0)
	testing.expect_value(t, len(doc.provenance), 0)
	testing.expect_value(t, len(doc.prov_in_ids), 0)
}
