package mesh

import "core:encoding/endian"
import "core:math"
import "core:testing"

@(test)
test_wave55_stl_rejects_empty_and_nonfinite :: proc(t: ^testing.T) {
	// Empty 84-byte binary STL (tri_count == 0) must be rejected.
	empty_bin := [84]byte{}
	_, _, ok_empty := stl_load_bytes(empty_bin[:])
	testing.expect(t, !ok_empty, "0-triangle binary STL rejected")

	// Binary STL with a NaN vertex must be rejected.
	bad_bin := [134]byte{}
	endian.put_u32(bad_bin[80:84], .Little, 1)
	endian.put_u32(bad_bin[96:100], .Little, transmute(u32)f32(math.nan_f32()))
	_, _, ok_nan := stl_load_bytes(bad_bin[:])
	testing.expect(t, !ok_nan, "binary STL with NaN vertex rejected")

	// ASCII STL with +Inf overflow must be rejected.
	bad_ascii := "solid s\nfacet normal 0 0 1\nouter loop\nvertex 1e400 0 0\nvertex 1 0 0\nvertex 0 1 0\nendloop\nendfacet\nendsolid s\n"
	_, _, ok_inf := stl_load_bytes(transmute([]byte)bad_ascii)
	testing.expect(t, !ok_inf, "ASCII STL with +Inf vertex rejected")

	// stl_encode_binary nil / incomplete mesh guards.
	testing.expect(t, stl_encode_binary(nil) == nil, "nil mesh rejected")
	var_m: Tri_Mesh
	testing.expect(t, stl_encode_binary(&var_m) == nil, "empty mesh rejected")
}

@(test)
test_wave55_obj_export_skips_nonfinite_normal_bucketing :: proc(t: ^testing.T) {
	nan := f32(math.nan_f32())
	vx := [?]f32{0, 1, 0, nan}
	vy := [?]f32{0, 0, 1, nan}
	vz := [?]f32{0, 0, 0, nan}
	idx := [?]u32{0, 1, 2, 3, 1, 2}
	nx := [?]f32{0, 0}
	ny := [?]f32{0, 0}
	nz := [?]f32{1, 1}
	area := [?]f32{0.5, 0.5}
	m := Tri_Mesh{
		vx        = vx[:],
		vy        = vy[:],
		vz        = vz[:],
		idx       = idx[:],
		nx        = nx[:],
		ny        = ny[:],
		nz        = nz[:],
		tri_area  = area[:],
		tri_count = 2,
	}
	vnx, vny, vnz := compute_vertex_normals(&m, 45.0)
	defer {
		delete(vnx)
		delete(vny)
		delete(vnz)
	}
	testing.expect_value(t, len(vnx), 6)
	testing.expect(t, !math.is_nan(f64(vnz[0])), "finite vertex normal stays finite")
}
