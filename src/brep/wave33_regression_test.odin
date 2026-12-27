package brep

import "core:math"
import "core:testing"

// Hole passing the ideal corner arc by 1e-4 mm but crossing the inscribed chord
// polyline (sagitta ~0.0214 mm at R=10, arc_segs=12) must be rejected.
@(test)
test_wave33_rounded_plate_chord_sagitta_clearance :: proc(t: ^testing.T) {
	// Corner arc center at (10, 10), radius 10; place hole along diagonal at distance 8.9999 + r=1 -> 9.9999 (< 10, > chord_r=9.9786).
	diag := 8.9999 / math.sqrt(2.0)
	holes := [1]TBRep_Hole{{center = {10.0 - diag, 10.0 - diag}, radius = 1.0}}
	s, _, ok := tbrep_make_rounded_plate_with_holes("w33_sagitta", {0, 0, 0}, 40, 40, 4, 10, holes[:], 12, 32)
	if ok {
		tbrep_destroy(&s)
	}
	testing.expect(t, !ok, "hole crossing inscribed corner chord must be rejected")

	// Moving the hole slightly inward past the sagitta (clearance 0.05 > 0.0214) must succeed.
	diag_ok := 8.95 / math.sqrt(2.0)
	holes_ok := [1]TBRep_Hole{{center = {10.0 - diag_ok, 10.0 - diag_ok}, radius = 1.0}}
	s2, err2, ok2 := tbrep_make_rounded_plate_with_holes("w33_sagitta_ok", {0, 0, 0}, 40, 40, 4, 10, holes_ok[:], 12, 32)
	if !testing.expectf(t, ok2, "expected hole inside chord clearance to succeed, got: %s", err2) {
		return
	}
	defer tbrep_destroy(&s2)

	// Negative corner_r volume oracle must match builder rejection (return 0).
	testing.expect_value(t, tbrep_rounded_plate_with_holes_volume(40, 40, 4, -1.0, nil), 0.0)
}

// Repeated tbrep_subtract_through_hole calls must produce distinct loop IDs,
// and origin+size overflow must be rejected cleanly.
@(test)
test_wave33_trimmed_brep_bool_guards :: proc(t: ^testing.T) {
	plate, perr, pok := tbrep_make_plate_with_holes("w33_plate", {0, 0, 0}, {40, 30, 6}, nil)
	if !testing.expectf(t, pok, "plate build failed: %s", perr) {
		return
	}
	defer tbrep_destroy(&plate)

	err1, ok1 := tbrep_subtract_through_hole(&plate, 12, 15, 2.5, 16)
	testing.expectf(t, ok1, "first hole subtract failed: %s", err1)
	err2, ok2 := tbrep_subtract_through_hole(&plate, 28, 15, 2.5, 16)
	testing.expectf(t, ok2, "second hole subtract failed: %s", err2)

	// Both top-cap hole loops must have distinct entity IDs.
	top := plate.faces[0]
	testing.expect_value(t, len(top.loops), 3)
	testing.expect(t, top.loops[1].entity_id != top.loops[2].entity_id)

	// Overflowing origin + size must fail cleanly.
	_, vok := tbrep_validate_holes({1e308, 0, 0}, {1e308, 10, 10}, nil)
	testing.expect(t, !vok, "origin+size overflow must be rejected")
}
