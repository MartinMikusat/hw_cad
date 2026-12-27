package brep

import "core:math"
import "core:testing"

// Regression tests for Wave 41 TBRep mechanical/pocket/chamfer/flange volume & guard fixes.

@(test)
test_wave41_closed_form_volume_guards :: proc(t: ^testing.T) {
	// Pocket plate rejects pocket larger than plate or depth >= height.
	testing.expect_value(t, tbrep_pocket_plate_volume(10, 10, 5, 20, 5, 2), 0.0)
	testing.expect_value(t, tbrep_pocket_plate_volume(10, 10, 5, 4, 4, 5), 0.0)
	testing.expect_value(t, tbrep_pocket_plate_volume(10, 10, 5, 4, 4, math.nan_f64()), 0.0)
	testing.expect_value(t, tbrep_pocket_plate_area(10, 10, 5, 4, 4, 6), 0.0)

	// Flange bushing rejects inner >= boss or boss >= flange.
	testing.expect_value(t, tbrep_flange_bushing_volume(10, 20, 5, 5, 5), 0.0)
	testing.expect_value(t, tbrep_flange_bushing_volume(20, 10, 12, 5, 5), 0.0)
	testing.expect_value(t, tbrep_flange_bushing_area(20, 10, 12, 5, 5), 0.0)

	// Tube rejects inner >= outer or negative height.
	testing.expect_value(t, tbrep_tube_volume(5, 6, 10), 0.0)
	testing.expect_value(t, tbrep_tube_area(5, 5, 10), 0.0)

	// Counterbore plate rejects negative/inverted radii or depth >= h.
	bad_cb := []TBRep_Counterbore{{center = {10, 10}, hole_r = 5, cb_r = 3, cb_depth = 2}}
	testing.expect_value(t, tbrep_counterbore_plate_volume(20, 20, 10, bad_cb), 0.0)

	// Chamfered plate with negative-radius hole must return 0 (previously added volume!).
	bad_holes := []TBRep_Hole{{center = {10, 10}, radius = -2.0}}
	testing.expect_value(t, tbrep_chamfered_plate_with_holes_volume(20, 20, 10, 2, bad_holes), 0.0)
}

@(test)
test_wave41_pocket_and_chamfer_degeneracy_guards :: proc(t: ^testing.T) {
	// Pocket depth equal to h - 1 ulp collapses z_floor onto oz and must be rejected.
	_, _, ok_p := tbrep_make_pocket_plate("w41_pk", {0, 0, 0}, {40, 40, 10}, {10, 10}, {10, 10}, 10.0 - 1e-12)
	testing.expect(t, !ok_p, "near-through pocket depth must be rejected")

	// Tiny chamfer whose bevel length <= 1e-12 must be rejected up front.
	h := []TBRep_Hole{{center = {10, 10}, radius = 2.0}}
	_, _, ok_c := tbrep_make_chamfered_plate_with_holes("w41_ch", {0, 0, 0}, 20, 20, 5, 5e-13, h)
	testing.expect(t, !ok_c, "degenerate sub-1e-12 bevel chamfer must be rejected")

	// Large origin + height overflow must be rejected on tube.
	_, ok_t := tbrep_make_tube("w41_tube", {0, 0, 1e308}, 10, 5, 1e308)
	testing.expect(t, !ok_t, "tube whose origin.z + h overflows must be rejected")
}
