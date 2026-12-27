package brep

import "core:testing"

// Wave 23 regression: plate_hole_inside previously inverted the corner-arc sign
// (dist - corner - radius instead of corner - dist - radius), rejecting every valid
// hole inside a rounded corner quadrant.
@(test)
test_plate_hole_inside_corner_arc_exact_sdf :: proc(t: ^testing.T) {
	// 42.3 x 42.3 plate (hw=hh=21.15), corner=10 -> arc center at (11.15, 11.15).
	// Point (12, 12) is 1.202 mm from arc center -> 8.798 mm inside the corner arc.
	testing.expect(t, plate_hole_inside({12, 12}, 1.0, 21.15, 21.15, 10.0), "valid hole inside corner quadrant must pass")
	testing.expect(t, plate_hole_inside({12, 12}, 8.5, 21.15, 21.15, 10.0), "hole clearing corner arc by ~0.3 mm must pass")
	testing.expect(t, !plate_hole_inside({12, 12}, 9.0, 21.15, 21.15, 10.0), "hole crossing corner arc must fail")
	// Center bore on a valid rounded square clears every corner as long as it clears the flat edge.
	testing.expect(t, plate_hole_inside({0, 0}, 20.0, 21.15, 21.15, 10.0), "bore inside flat edge must pass")
	testing.expect(t, !plate_hole_inside({0, 0}, 21.15, 21.15, 21.15, 10.0), "bore touching flat edge must fail")
}
