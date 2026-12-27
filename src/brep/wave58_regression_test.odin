package brep

import "core:mem"
import "core:testing"

@(test)
test_wave58_hex_standoff_min_wall_and_nil_allocator :: proc(t: ^testing.T) {
	// Zero-wall standoff (wall = 5.0 - 4.99999 = 1e-5 < 1e-4) must be rejected.
	_, ok_thin := tbrep_make_hex_standoff("thin", {0, 0}, 0, 10, 4.99999, 10, 32)
	testing.expect(t, !ok_thin, "paper-thin hex wall rejected")

	// Zero-value allocator falls back cleanly without panicking.
	zero_alloc: mem.Allocator
	s, ok := tbrep_make_hex_standoff("ok", {0, 0}, 0, 10, 2.5, 10, 16, zero_alloc)
	testing.expect(t, ok, "nil allocator falls back to context.allocator")
	if ok {
		defer tbrep_destroy(&s)
		testing.expect_value(t, len(s.faces), 9)
	}
}
