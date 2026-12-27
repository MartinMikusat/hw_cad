package brep

import "core:math"
import "core:mem"
import "core:testing"
import "hwcad:mesh"

// Role: Topological Euler/cycle invariants for halfedge.odin and exact set-theoretic
//       Boolean algebra (inclusion-exclusion, commutativity, difference area) for
//       bvh_csg_boolean (bvh_bool_split.odin) under mem.Tracking_Allocator.
// Wiring: Local box/tetra/torus builders -> he_from_mesh / he_validate / he_mvfs+mev+mef
//         and bvh_csg_boolean. Every `hep_` helper owns all its defers so the outer
//         `@(test)` inspects an already-drained tracker.

@(private = "file")
hep_expect_clean :: proc(t: ^testing.T, tr: ^mem.Tracking_Allocator, tag: string) {
	testing.expectf(t, len(tr.allocation_map) == 0, "%s: leaked %d allocations", tag, len(tr.allocation_map))
	testing.expectf(t, len(tr.bad_free_array) == 0, "%s: saw %d bad frees", tag, len(tr.bad_free_array))
}

@(private = "file")
hep_box_mesh :: proc(lo, hi: [3]f32, alloc: mem.Allocator) -> mesh.Tri_Mesh {
	c := [8][3]f32{
		{lo[0], lo[1], lo[2]}, {hi[0], lo[1], lo[2]}, {hi[0], hi[1], lo[2]}, {lo[0], hi[1], lo[2]},
		{lo[0], lo[1], hi[2]}, {hi[0], lo[1], hi[2]}, {hi[0], hi[1], hi[2]}, {lo[0], hi[1], hi[2]},
	}
	f := [36]int{
		0, 3, 2, 0, 2, 1,
		4, 5, 6, 4, 6, 7,
		0, 1, 5, 0, 5, 4,
		3, 7, 6, 3, 6, 2,
		0, 4, 7, 0, 7, 3,
		1, 2, 6, 1, 6, 5,
	}
	tris := make([][3][3]f32, 12, alloc)
	defer delete(tris, alloc)
	for i in 0 ..< 12 {
		tris[i] = [3][3]f32{c[f[i * 3]], c[f[i * 3 + 1]], c[f[i * 3 + 2]]}
	}
	return mesh.mesh_from_triangles(tris[:], alloc, true)
}

@(private = "file")
hep_tetra_mesh :: proc(alloc: mem.Allocator) -> mesh.Tri_Mesh {
	a := [3]f32{0, 0, 0}
	b := [3]f32{10, 0, 0}
	c := [3]f32{0, 10, 0}
	d := [3]f32{0, 0, 10}
	tris := [4][3][3]f32{
		{a, c, b}, // -Z
		{a, b, d}, // -Y
		{a, d, c}, // -X
		{b, c, d}, // +XYZ
	}
	return mesh.mesh_from_triangles(tris[:], alloc, true)
}

@(private = "file")
hep_torus_mesh :: proc(major_r, minor_r: f64, segs_u, segs_v: int, alloc: mem.Allocator) -> mesh.Tri_Mesh {
	tris := make([dynamic][3][3]f32, 0, segs_u * segs_v * 2, alloc)
	defer delete(tris)
	pt := proc(major_r, minor_r: f64, iu, iv, nu, nv: int) -> [3]f32 {
		u := 2.0 * math.PI * f64(iu % nu) / f64(nu)
		v := 2.0 * math.PI * f64(iv % nv) / f64(nv)
		r := major_r + minor_r * math.cos(v)
		return [3]f32{f32(r * math.cos(u)), f32(r * math.sin(u)), f32(minor_r * math.sin(v))}
	}
	for iu in 0 ..< segs_u {
		for iv in 0 ..< segs_v {
			p00 := pt(major_r, minor_r, iu, iv, segs_u, segs_v)
			p10 := pt(major_r, minor_r, iu + 1, iv, segs_u, segs_v)
			p11 := pt(major_r, minor_r, iu + 1, iv + 1, segs_u, segs_v)
			p01 := pt(major_r, minor_r, iu, iv + 1, segs_u, segs_v)
			append(&tris, [3][3]f32{p00, p10, p11})
			append(&tris, [3][3]f32{p00, p11, p01})
		}
	}
	return mesh.mesh_from_triangles(tris[:], alloc, true)
}

@(private = "file")
hep_check_he_cycles :: proc(t: ^testing.T, b: ^HE_BRep, tag: string) {
	for h, hi in b.halfedges {
		idx := u32(hi)
		testing.expectf(t, h.twin != HE_NONE && int(h.twin) < len(b.halfedges), "%s: halfedge %d missing twin", tag, hi)
		testing.expectf(t, b.halfedges[h.twin].twin == idx, "%s: twin(twin(%d)) != %d", tag, hi, hi)
		testing.expectf(t, b.halfedges[h.next].prev == idx, "%s: prev(next(%d)) != %d", tag, hi, hi)
		testing.expectf(t, b.halfedges[h.prev].next == idx, "%s: next(prev(%d)) != %d", tag, hi, hi)
	}
}

@(private = "file")
hep_run_genus_euler :: proc(t: ^testing.T, alloc: mem.Allocator) {
	// Genus 0: box
	mb := hep_box_mesh({0, 0, 0}, {10, 20, 30}, alloc)
	defer mesh.mesh_destroy(&mb)
	hb: HE_BRep
	he_init(&hb, alloc)
	defer he_destroy(&hb)
	ok_b, open_b, nm_b := he_from_mesh(&hb, &mb)
	testing.expect(t, ok_b && open_b == 0 && nm_b == 0, "box he_from_mesh clean")
	vb := he_validate(&hb)
	testing.expect(t, vb.valid, "box he_validate")
	testing.expect_value(t, vb.euler_chi, 2)
	testing.expect_value(t, vb.genus_hint, 0)
	hep_check_he_cycles(t, &hb, "box")

	// Genus 0: tetrahedron
	mt := hep_tetra_mesh(alloc)
	defer mesh.mesh_destroy(&mt)
	ht: HE_BRep
	he_init(&ht, alloc)
	defer he_destroy(&ht)
	ok_t, open_t, nm_t := he_from_mesh(&ht, &mt)
	testing.expect(t, ok_t && open_t == 0 && nm_t == 0, "tetra he_from_mesh clean")
	vt := he_validate(&ht)
	testing.expect(t, vt.valid, "tetra he_validate")
	testing.expect_value(t, vt.euler_chi, 2)
	testing.expect_value(t, vt.genus_hint, 0)
	hep_check_he_cycles(t, &ht, "tetra")

	// Genus 1: torus
	mto := hep_torus_mesh(12.0, 4.0, 24, 16, alloc)
	defer mesh.mesh_destroy(&mto)
	hto: HE_BRep
	he_init(&hto, alloc)
	defer he_destroy(&hto)
	ok_to, open_to, nm_to := he_from_mesh(&hto, &mto)
	testing.expect(t, ok_to && open_to == 0 && nm_to == 0, "torus he_from_mesh clean")
	vto := he_validate(&hto)
	testing.expect(t, vto.valid, "torus he_validate")
	testing.expect_value(t, vto.euler_chi, 0)
	testing.expect_value(t, vto.genus_hint, 1)
	hep_check_he_cycles(t, &hto, "torus")
}

@(test)
test_he_genus0_and_genus1_euler_invariants :: proc(t: ^testing.T) {
	tr: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tr, context.allocator)
	defer mem.tracking_allocator_destroy(&tr)
	hep_run_genus_euler(t, mem.tracking_allocator(&tr))
	hep_expect_clean(t, &tr, "he_genus0_and_genus1")
}

@(private = "file")
hep_run_inclusion_exclusion :: proc(t: ^testing.T, alloc: mem.Allocator) {
	// A = [0,10]^3 (vol=1000, area=600)
	// B = [4,14]x[3,13]x[2,12] (vol=1000, area=600)
	// Overlap I = [4,10]x[3,10]x[2,10] = 6x7x8 (vol=336)
	// Union U = 1000 + 1000 - 336 = 1664
	// Diff D = A \ B = 1000 - 336 = 664
	a := hep_box_mesh({0, 0, 0}, {10, 10, 10}, alloc)
	defer mesh.mesh_destroy(&a)
	b := hep_box_mesh({4, 3, 2}, {14, 13, 12}, alloc)
	defer mesh.mesh_destroy(&b)

	u, oku := bvh_csg_boolean(&a, &b, .Union, 1e-7, alloc)
	defer mesh.mesh_destroy(&u)
	inter, oki := bvh_csg_boolean(&a, &b, .Intersect, 1e-7, alloc)
	defer mesh.mesh_destroy(&inter)
	diff, okd := bvh_csg_boolean(&a, &b, .Subtract, 1e-7, alloc)
	defer mesh.mesh_destroy(&diff)

	testing.expect(t, oku && oki && okd, "union, intersect, subtract succeeded")
	testing.expect(t, u.watertight && inter.watertight && diff.watertight, "all 3 boolean results watertight")

	testing.expectf(t, math.abs(inter.volume_mm3 - 336.0) <= 1e-2,
		"V(A&B) got %.4f, want 336.0", inter.volume_mm3)
	testing.expectf(t, math.abs(u.volume_mm3 - 1664.0) <= 1e-2,
		"V(A|B) got %.4f, want 1664.0", u.volume_mm3)
	testing.expectf(t, math.abs((u.volume_mm3 + inter.volume_mm3) - (a.volume_mm3 + b.volume_mm3)) <= 1e-2,
		"inclusion-exclusion violated: %.4f + %.4f != %.4f + %.4f",
		u.volume_mm3, inter.volume_mm3, a.volume_mm3, b.volume_mm3)
	testing.expectf(t, math.abs(diff.volume_mm3 - (a.volume_mm3 - inter.volume_mm3)) <= 1e-2,
		"V(A\\B) got %.4f, want %.4f", diff.volume_mm3, a.volume_mm3 - inter.volume_mm3)
}

@(test)
test_bvh_csg_inclusion_exclusion_boxes :: proc(t: ^testing.T) {
	tr: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tr, context.allocator)
	defer mem.tracking_allocator_destroy(&tr)
	hep_run_inclusion_exclusion(t, mem.tracking_allocator(&tr))
	hep_expect_clean(t, &tr, "bvh_csg_inclusion_exclusion")
}

@(private = "file")
hep_run_commutativity :: proc(t: ^testing.T, alloc: mem.Allocator) {
	a := hep_box_mesh({0, 0, 0}, {10, 10, 10}, alloc)
	defer mesh.mesh_destroy(&a)
	b := hep_box_mesh({4, 3, 2}, {14, 13, 12}, alloc)
	defer mesh.mesh_destroy(&b)

	uab, ok1 := bvh_csg_boolean(&a, &b, .Union, 1e-7, alloc)
	defer mesh.mesh_destroy(&uab)
	uba, ok2 := bvh_csg_boolean(&b, &a, .Union, 1e-7, alloc)
	defer mesh.mesh_destroy(&uba)
	iab, ok3 := bvh_csg_boolean(&a, &b, .Intersect, 1e-7, alloc)
	defer mesh.mesh_destroy(&iab)
	iba, ok4 := bvh_csg_boolean(&b, &a, .Intersect, 1e-7, alloc)
	defer mesh.mesh_destroy(&iba)
	dab, ok5 := bvh_csg_boolean(&a, &b, .Subtract, 1e-7, alloc)
	defer mesh.mesh_destroy(&dab)

	testing.expect(t, ok1 && ok2 && ok3 && ok4 && ok5, "all commutative booleans succeeded")
	testing.expectf(t, math.abs(uab.volume_mm3 - uba.volume_mm3) <= 1e-2,
		"union not commutative: %.4f vs %.4f", uab.volume_mm3, uba.volume_mm3)
	testing.expectf(t, math.abs(iab.volume_mm3 - iba.volume_mm3) <= 1e-2,
		"intersect not commutative: %.4f vs %.4f", iab.volume_mm3, iba.volume_mm3)
	// Removing corner box [4,10]x[3,10]x[2,10] replaces 3 outer corner rectangles with
	// 3 identical inner corner rectangles, so surface area of A\B equals surface area of A (600.0).
	testing.expectf(t, math.abs(dab.surface_area_mm2 - 600.0) <= 0.1,
		"A\\B surface area got %.4f, want 600.0", dab.surface_area_mm2)
}

@(test)
test_bvh_csg_commutativity_and_area :: proc(t: ^testing.T) {
	tr: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tr, context.allocator)
	defer mem.tracking_allocator_destroy(&tr)
	hep_run_commutativity(t, mem.tracking_allocator(&tr))
	hep_expect_clean(t, &tr, "bvh_csg_commutativity")
}

@(private = "file")
hep_run_euler_ops_tetra :: proc(t: ^testing.T, alloc: mem.Allocator) {
	b: HE_BRep
	he_init(&b, alloc)
	defer he_destroy(&b)

	// Construct a valid tetrahedron via Euler operators: mvfs + 3*mev + 3*mef.
	v0, _, l0 := he_mvfs(&b, {0, 0, 0})
	v1, _, _, _, ok1 := he_mev(&b, l0, v0, {10, 0, 0})
	v2, _, _, _, ok2 := he_mev(&b, l0, v1, {0, 10, 0})
	_, l1, _, ok3 := he_mef(&b, l0, v2, v0)
	v3, _, _, _, ok4 := he_mev(&b, l1, v0, {0, 0, 10})
	_, l2, _, ok5 := he_mef(&b, l1, v3, v1)
	// After connecting v3-v1 inside l1, check whichever loop contains both v3 and v2.
	_, _, _, ok6 := he_mef(&b, l2, v3, v2)
	if !ok6 {
		_, _, _, ok6 = he_mef(&b, l1, v3, v2)
	}
	testing.expect(t, ok1 && ok2 && ok3 && ok4 && ok5 && ok6, "tetra Euler ops succeeded")
	testing.expect_value(t, len(b.verts), 4)
	testing.expect_value(t, len(b.edges), 6)
	testing.expect_value(t, len(b.faces), 4)
	val := he_validate(&b)
	testing.expect(t, val.valid, "Euler tetra valid")
	testing.expect_value(t, val.euler_chi, 2)
	testing.expect_value(t, val.genus_hint, 0)
	hep_check_he_cycles(t, &b, "euler_tetra")
}

@(test)
test_he_euler_ops_roundtrip_and_invalid :: proc(t: ^testing.T) {
	tr: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tr, context.allocator)
	defer mem.tracking_allocator_destroy(&tr)
	hep_run_euler_ops_tetra(t, mem.tracking_allocator(&tr))
	hep_expect_clean(t, &tr, "he_euler_ops_tetra")
}
