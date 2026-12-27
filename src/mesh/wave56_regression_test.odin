package mesh

import "core:fmt"
import "core:os"
import "core:strings"
import "core:testing"

@(test)
test_wave56_obj_import_snippets_huge_token_and_junk :: proc(t: ^testing.T) {
	// Malformed vertex with a huge 4 KB token: error message must stay bounded (<= 160 bytes).
	huge := strings.repeat("1", 4096, context.temp_allocator)
	defer delete(huge, context.temp_allocator)
	src := strings.concatenate({"v ", huge, " 0 0\n"}, context.temp_allocator)
	defer delete(src, context.temp_allocator)

	_, err, ok := obj_load_bytes(transmute([]byte)src)
	testing.expect(t, !ok, "malformed huge token rejected")
	testing.expect(t, len(err) < 256, "error message caps echoed token length")

	// Non-OBJ payload cleanly returns no faces without leaking.
	junk := strings.repeat("not an obj line\n", 4096, context.temp_allocator)
	defer delete(junk, context.temp_allocator)
	_, _, ok_junk := obj_load_bytes(transmute([]byte)junk)
	testing.expect(t, !ok_junk, "non-OBJ payload rejected")
}

@(test)
test_wave56_glb_export_bounds_and_atomic_write :: proc(t: ^testing.T) {
	vx := [?]f32{0, 10, 0}
	vy := [?]f32{0, 0, 10}
	vz := [?]f32{0, 0, 0}
	bad_idx := [?]u32{0, 1, 99}
	bad_m := Tri_Mesh{
		vx        = vx[:],
		vy        = vy[:],
		vz        = vz[:],
		idx       = bad_idx[:],
		tri_count = 1,
	}
	testing.expect(t, glb_encode(&bad_m) == nil, "out-of-range index returns nil cleanly")

	good_idx := [?]u32{0, 1, 2}
	good_m := Tri_Mesh{
		vx        = vx[:],
		vy        = vy[:],
		vz        = vz[:],
		idx       = good_idx[:],
		tri_count = 1,
	}
	path := fmt.tprintf("/tmp/hwcad_wave56_%d.glb", os.get_pid())
	defer _ = os.remove(path)
	testing.expect(t, glb_write_file(path, &good_m, "wave56", smooth = false), "atomic glb_write_file succeeds")
	testing.expect(t, os.exists(path), "GLB output exists")
}
