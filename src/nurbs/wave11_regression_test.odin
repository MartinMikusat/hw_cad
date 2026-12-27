package nurbs

import "core:math"
import "core:mem"
import "core:testing"

// Wave 11 regression: gordon_skin must compare raw section weights before scaling by w_ref,
// and surface_revolve must release weights using s.allocator with zero leaks.
@(test)
test_surfaces_ruled_reversed_asymmetric_knots_and_revolve_no_leaks :: proc(t: ^testing.T) {
	tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tracker, context.allocator)
	defer mem.tracking_allocator_destroy(&tracker)
	alloc := mem.tracking_allocator(&tracker)
	{
		// Asymmetric interior knot: original [0,0,0,0.2,1,1,1], reversed [0,0,0,0.8,1,1,1].
		c0 := Curve{
			degree  = 2,
			ctrl    = make([][3]f64, 4, alloc),
			knots   = make([]f64, 7, alloc),
			allocator = alloc,
		}
		defer curve_destroy(&c0)
		c0.ctrl[0] = {0, 0, 0}
		c0.ctrl[1] = {2, 1, 0}
		c0.ctrl[2] = {6, 1, 0}
		c0.ctrl[3] = {10, 0, 0}
		copy(c0.knots, []f64{0, 0, 0, 0.2, 1, 1, 1})

		c1 := Curve{
			degree  = 2,
			ctrl    = make([][3]f64, 4, alloc),
			knots   = make([]f64, 7, alloc),
			allocator = alloc,
		}
		defer curve_destroy(&c1)
		c1.ctrl[0] = {0, 0, 5}
		c1.ctrl[1] = {2, 1, 5}
		c1.ctrl[2] = {6, 1, 5}
		c1.ctrl[3] = {10, 0, 5}
		copy(c1.knots, []f64{0, 0, 0, 0.8, 1, 1, 1})

		s, err := surface_ruled(&c0, &c1, alloc)
		testing.expect_value(t, err, Basis_Error.None)
		defer surface_destroy(&s)
		sp, perr := surface_eval_sample(&s, 0.5, 0.5)
		testing.expect_value(t, perr, Basis_Error.None)
		testing.expect(t, math.abs(sp.pos[2] - 2.5) < 1e-9, "mid-v point must lie at z=2.5")

		// Rational arc revolve must destroy weights using s.allocator without leaks.
		prof := Curve{
			degree  = 1,
			ctrl    = make([][3]f64, 2, alloc),
			knots   = make([]f64, 4, alloc),
			allocator = alloc,
		}
		defer curve_destroy(&prof)
		prof.ctrl[0] = {5, 0, 0}
		prof.ctrl[1] = {5, 0, 4}
		copy(prof.knots, []f64{0, 0, 1, 1})
		rev, rerr := surface_revolve(&prof, {0, 0, 0}, {0, 0, 1}, math.PI, alloc)
		testing.expect_value(t, rerr, Basis_Error.None)
		defer surface_destroy(&rev)
		rp, rperr := surface_eval_sample(&rev, 0.5, 0.5)
		testing.expect_value(t, rperr, Basis_Error.None)
		testing.expect(t, math.abs(math.hypot(rp.pos[0], rp.pos[1]) - 5.0) < 1e-9, "revolved point must stay at radius 5")
	}
	testing.expect_value(t, len(tracker.allocation_map), 0)
	testing.expect_value(t, len(tracker.bad_free_array), 0)
}
