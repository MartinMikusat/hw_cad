package sketch2d

import "core:math"
import "core:testing"
import ir "hwcad:ir"
import poly "polygon:"

@(test)
test_exact_boolean_and_offset :: proc(t: ^testing.T) {
	rect_a := [][][2]f64{{{0, 0}, {40, 0}, {40, 20}, {0, 20}}}
	hole := [][][2]f64{{{10, 5}, {30, 5}, {30, 15}, {10, 15}}}

	diff, ok := boolean_mm(.Difference, rect_a, hole)
	testing.expect(t, ok, "boolean difference failed")
	defer poly.destroy_paths(diff)
	// 40*20 - 20*10 = 800 - 200 = 600 mm^2 exact.
	area := math.abs(paths_area_mm2(diff, ir.DEFAULT_TOLERANCE.polygon_scale_inv))
	testing.expect(t, math.abs(area - 600.0) < 1e-6, "unexpected difference area")

	grown, ok_off := offset_mm(rect_a, 2.0, .Miter)
	testing.expect(t, ok_off, "offset failed")
	defer poly.destroy_paths(grown)
	// Miter offset by +2 mm on 40x20 -> 44x24 = 1056 mm^2.
	grown_area := math.abs(paths_area_mm2(grown, ir.DEFAULT_TOLERANCE.polygon_scale_inv))
	testing.expect(t, math.abs(grown_area - 1056.0) < 1e-3, "unexpected miter offset area")
}
