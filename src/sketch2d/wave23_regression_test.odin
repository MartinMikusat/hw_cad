package sketch2d

import "core:math"
import "core:testing"

// Wave 23 regression: bowtie self-intersecting rings must be rejected, circle hole net_area
// must use exact analytic pi*r^2, and oversized circle_segs must clamp safely instead of OOMing.
@(test)
test_multi_loop_wave23_regressions :: proc(t: ^testing.T) {
	// 1. Asymmetric bowtie: edges (0,0)-(10,10) and (0,8)-(10,2) cross!
	{
		sys: Solver_System
		solver_init(&sys)
		defer solver_destroy(&sys)
		p0 := solver_add_point(&sys, 0, 0)
		p1 := solver_add_point(&sys, 10, 10)
		p2 := solver_add_point(&sys, 10, 2)
		p3 := solver_add_point(&sys, 0, 8)
		_ = solver_add_line(&sys, p0, p1)
		_ = solver_add_line(&sys, p1, p2)
		_ = solver_add_line(&sys, p2, p3)
		_ = solver_add_line(&sys, p3, p0)
		_, _, ok := extract_multi_loop(&sys, 1e-6, 32)
		testing.expect(t, !ok, "self-intersecting bowtie loop must be rejected")
	}

	// 2. Analytic circle hole area & safe upper cap on circle_segs.
	{
		sys: Solver_System
		solver_init(&sys)
		defer solver_destroy(&sys)
		p0 := solver_add_point(&sys, 0, 0)
		p1 := solver_add_point(&sys, 20, 0)
		p2 := solver_add_point(&sys, 20, 20)
		p3 := solver_add_point(&sys, 0, 20)
		_ = solver_add_line(&sys, p0, p1)
		_ = solver_add_line(&sys, p1, p2)
		_ = solver_add_line(&sys, p2, p3)
		_ = solver_add_line(&sys, p3, p0)
		c := solver_add_point(&sys, 10, 10)
		_ = solver_add_circle(&sys, c, 3.0)
		ml, msg, ok := extract_multi_loop(&sys, 1e-6, 1_000_000)
		testing.expectf(t, ok, "expected valid square+circle, got: %s", msg)
		defer multi_loop_destroy(&ml)
		testing.expect_value(t, len(ml.holes[0]), 4096)
		want := 400.0 - math.PI * 9.0
		testing.expect(t, math.abs(ml.net_area - want) < 1e-9, "net_area must subtract exact pi*r^2")
	}
}
