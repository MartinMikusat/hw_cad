package dfm

import "core:math"
import "core:testing"
import "hwcad:mesh"

// Role: Unit tests for additive DFM v1 geometry checks (sharp concave corners, sheet thickness, aspect ratio, bed contact).
// Wiring: Uses synthetic watertight Tri_Mesh + BVH fixtures with zero external files and tracking-allocator leak checks.

v1_make_box_tris :: proc(x0, y0, z0, x1, y1, z1: f32, out: ^[dynamic][3][3]f32) {
	p000 := [3]f32{x0, y0, z0}
	p100 := [3]f32{x1, y0, z0}
	p110 := [3]f32{x1, y1, z0}
	p010 := [3]f32{x0, y1, z0}
	p001 := [3]f32{x0, y0, z1}
	p101 := [3]f32{x1, y0, z1}
	p111 := [3]f32{x1, y1, z1}
	p011 := [3]f32{x0, y1, z1}
	// Outward CCW winding
	append(out,
		[3][3]f32{p000, p010, p110}, [3][3]f32{p000, p110, p100}, // bottom -Z
		[3][3]f32{p001, p101, p111}, [3][3]f32{p001, p111, p011}, // top +Z
		[3][3]f32{p000, p100, p101}, [3][3]f32{p000, p101, p001}, // front -Y
		[3][3]f32{p110, p010, p011}, [3][3]f32{p110, p011, p111}, // back +Y
		[3][3]f32{p010, p000, p001}, [3][3]f32{p010, p001, p011}, // left -X
		[3][3]f32{p100, p110, p111}, [3][3]f32{p100, p111, p101}, // right +X
	)
}

@(test)
test_v1_thin_plate_sheet_and_bed :: proc(t: ^testing.T) {
	tris := make([dynamic][3][3]f32, context.temp_allocator)
	v1_make_box_tris(0, 0, 0, 40, 20, 2, &tris)
	m := mesh.mesh_from_triangles(tris[:], context.allocator, true)
	defer mesh.mesh_destroy(&m)
	b := mesh.bvh_build(&m, context.allocator)
	defer mesh.bvh_destroy(&b)

	rep, metrics := check_v1_metrics(&m, &b, .Sheet)
	defer destroy_v1_report(&rep)
	testing.expect(t, math.abs(metrics.sheet_nominal_thickness_mm - 2.0) < 0.05, "nominal thickness should be ~2 mm")
	testing.expect(t, metrics.sheet_planar_area_ratio > 0.99, "box plate should be 100% axis-aligned planar")
	testing.expect(t, math.abs(metrics.bed_contact_area_mm2 - 800.0) < 1.0, "bed contact area should be ~800 mm^2")
	testing.expect_value(t, metrics.sharp_concave_edges, 0)
}

@(test)
test_v1_l_bracket_sharp_concave_corner :: proc(t: ^testing.T) {
	// L-bracket built from a single clean prism extruded along Y in [0, 20].
	// Profile in XZ: (0,0)->(20,0)->(20,4)->(4,4)->(4,20)->(0,20) has a 90° concave edge at (4,4).
	prof := [6][2]f32{{0, 0}, {20, 0}, {20, 4}, {4, 4}, {4, 20}, {0, 20}}
	tris := make([dynamic][3][3]f32, context.temp_allocator)
	y0, y1: f32 = 0, 20
	// Side walls along Y
	for i := 0; i < len(prof); i += 1 {
		a := prof[i]
		bn := prof[(i + 1) % len(prof)]
		p0 := [3]f32{a[0], y0, a[1]}
		p1 := [3]f32{bn[0], y0, bn[1]}
		p2 := [3]f32{bn[0], y1, bn[1]}
		p3 := [3]f32{a[0], y1, a[1]}
		// Outward winding for CCW profile in XZ extruded toward +Y: (a,y0)->(a,y1)->(b,y1)->(b,y0)
		append(&tris, [3][3]f32{p0, p3, p2}, [3][3]f32{p0, p2, p1})
	}
	// Front cap (-Y) and back cap (+Y) decomposed into 2 quads around (0,0)-(4,4)-(20,4)-(20,0) and (0,4)-(4,4)-(4,20)-(0,20)
	add_quad_y :: proc(out: ^[dynamic][3][3]f32, y: f32, x0, z0, x1, z1: f32, neg_y: bool) {
		a := [3]f32{x0, y, z0}
		b := [3]f32{x1, y, z0}
		c := [3]f32{x1, y, z1}
		d := [3]f32{x0, y, z1}
		if neg_y {
			append(out, [3][3]f32{a, b, c}, [3][3]f32{a, c, d})
		} else {
			append(out, [3][3]f32{a, c, b}, [3][3]f32{a, d, c})
		}
	}
	add_quad_y(&tris, y0, 0, 0, 20, 4, true)
	add_quad_y(&tris, y0, 0, 4, 4, 20, true)
	add_quad_y(&tris, y1, 0, 0, 20, 4, false)
	add_quad_y(&tris, y1, 0, 4, 4, 20, false)

	m := mesh.mesh_from_triangles(tris[:], context.allocator, true)
	defer mesh.mesh_destroy(&m)
	b := mesh.bvh_build(&m, context.allocator)
	defer mesh.bvh_destroy(&b)

	rep, metrics := check_v1_metrics(&m, &b, .CNC)
	defer destroy_v1_report(&rep)
	testing.expect(t, metrics.sharp_concave_edges >= 1, "L-bracket inner corner must report sharp concave edge(s)")
	testing.expect(t, len(rep.findings) >= 1, "CNC report should warn on sharp concave internal corner")

	// Sheet metal: the concave inner corner AND the convex outer corners are real bends, so
	// the bend count must not filter on concavity.
	sheet_rep, sheet_metrics := check_v1_metrics(&m, &b, .Sheet)
	defer destroy_v1_report(&sheet_rep)
	testing.expect(t, sheet_metrics.bend_edge_count > 0, "L-bracket folds must count as sheet bends")
}

// v1_box_metrics builds an axis-aligned box from the origin, runs the v1 checks and returns the
// metrics (the temp-allocated triangle scratch and both report/mesh/BVH owners are released here).
v1_box_metrics :: proc(x1, y1, z1: f32, process: Process) -> V1_Metrics {
	tris := make([dynamic][3][3]f32, 0, 12, context.temp_allocator)
	v1_make_box_tris(0, 0, 0, x1, y1, z1, &tris)
	m := mesh.mesh_from_triangles(tris[:], context.allocator, true)
	defer mesh.mesh_destroy(&m)
	b := mesh.bvh_build(&m, context.allocator)
	defer mesh.bvh_destroy(&b)
	rep, metrics := check_v1_metrics(&m, &b, process)
	destroy_v1_report(&rep)
	return metrics
}

@(test)
test_v1_edge_classification_scale_invariant :: proc(t: ^testing.T) {
	// The same 20:10:1 box at 1x and at 1/1000x (40x20x2 mm vs 0.04x0.02x0.002 mm). The
	// quantized shared-edge grid and the concavity epsilon are derived from the bbox diagonal,
	// so a micro-part must classify exactly like the macro part instead of degenerating.
	big := v1_box_metrics(40, 20, 2, .Sheet)
	small := v1_box_metrics(0.04, 0.02, 0.002, .Sheet)
	testing.expect_value(t, big.sharp_concave_edges, 0)
	testing.expect_value(t, small.sharp_concave_edges, 0)
	testing.expect(t, big.bend_edge_count > 0, "box corners are convex bends and must be counted")
	testing.expect_value(t, small.bend_edge_count, big.bend_edge_count)
}

@(test)
test_v1_tall_thin_pillar_aspect :: proc(t: ^testing.T) {
	tris := make([dynamic][3][3]f32, context.temp_allocator)
	v1_make_box_tris(0, 0, 0, 2, 2, 30, &tris)
	m := mesh.mesh_from_triangles(tris[:], context.allocator, true)
	defer mesh.mesh_destroy(&m)
	b := mesh.bvh_build(&m, context.allocator)
	defer mesh.bvh_destroy(&b)

	rep, metrics := check_v1_metrics(&m, &b, .Molding)
	defer destroy_v1_report(&rep)
	testing.expect(t, metrics.bbox_aspect_ratio >= 14.9, "pillar aspect ratio should be 15.0")
	testing.expect(t, len(rep.findings) >= 1, "molding report should flag high aspect ratio")

	prep, pmetrics := check_v1_metrics(&m, &b, .Printing)
	defer destroy_v1_report(&prep)
	testing.expect(t, pmetrics.bed_contact_area_mm2 < 5.0, "tiny pillar bed contact should be ~4 mm^2")
	testing.expect(t, len(prep.findings) >= 1, "printing report should warn on tiny bed contact")
}
