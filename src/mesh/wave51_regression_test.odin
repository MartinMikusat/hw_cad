package mesh

import "core:mem"
import "core:testing"

@(test)
test_wave51_threemf_encode_nil_allocator :: proc(t: ^testing.T) {
	vx := [?]f32{0, 1, 0}
	vy := [?]f32{0, 0, 1}
	vz := [?]f32{0, 0, 0}
	idx := [?]u32{0, 1, 2}
	m := Tri_Mesh{
		vx        = vx[:],
		vy        = vy[:],
		vz        = vz[:],
		idx       = idx[:],
		tri_count = 1,
	}

	zero_alloc: mem.Allocator
	out := threemf_encode(&m, "test", zero_alloc)
	testing.expect(t, out == nil, "nil allocator returns nil without panicking")
}

@(test)
test_wave51_threemf_encode_roundtrip_smoke :: proc(t: ^testing.T) {
	vx := [?]f32{0, 10, 0}
	vy := [?]f32{0, 0, 10}
	vz := [?]f32{0, 0, 0}
	idx := [?]u32{0, 1, 2}
	m := Tri_Mesh{
		vx        = vx[:],
		vy        = vy[:],
		vz        = vz[:],
		idx       = idx[:],
		tri_count = 1,
	}
	out := threemf_encode(&m, "wave51")
	defer delete(out)
	testing.expect(t, len(out) > 0, "threemf_encode produces non-empty archive")
}
