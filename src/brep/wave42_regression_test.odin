package brep

import "core:math"
import "core:testing"

// Regression tests for Wave 42 bracket builder guards & cancellation fix.

@(test)
test_wave42_bracket_guards_and_u_channel_precision :: proc(t: ^testing.T) {
	// L-bracket & U-channel closed-form helpers reject invalid/non-finite inputs.
	testing.expect_value(t, tbrep_l_bracket_volume(10, 20, 20, 20), 0.0)
	testing.expect_value(t, tbrep_l_bracket_area(10, 20, 20, 0), 0.0)
	testing.expect_value(t, tbrep_u_channel_volume(10, 20, 15, 10), 0.0)
	testing.expect_value(t, tbrep_u_channel_volume(10, 20, 15, math.nan_f64()), 0.0)

	// Factored U-channel volume avoids catastrophic cancellation at t << w, h.
	// Exact: length * (t*(w + 2*h) - 2*t^2) = 1.0 * (1e-6 * 3000 - 2e-12) = 0.002999999998.
	v := tbrep_u_channel_volume(1.0, 1000.0, 1000.0, 1.0e-6)
	want := 1.0e-6 * 3000.0 - 2.0e-12
	testing.expect(t, math.abs(v - want) < 1.0e-15, "factored U-channel volume must preserve full precision")

	// Extents swallowed by large origin (oz + t == oz) must be rejected.
	_, ok_l := tbrep_make_l_bracket("w42_l", {0, 0, 1e16}, 10, 20, 20, 1.0)
	testing.expect(t, !ok_l, "L-bracket whose thickness is swallowed by origin.z must be rejected")
	_, ok_u := tbrep_make_u_channel("w42_u", {0, 0, 1e16}, 10, 20, 15, 1.0)
	testing.expect(t, !ok_u, "U-channel whose thickness is swallowed by origin.z must be rejected")
}
