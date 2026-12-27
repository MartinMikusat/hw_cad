package brep

import "core:math"
import "core:mem"
import "core:strconv"
import "core:strings"
import "core:testing"

import "hwcad:ir"
import "hwcad:mesh"

// Role: Differential-free unit coverage for the FDM toolpath estimator and G-code emitter.
// Wiring: Builds real brep solids -> solid_tessellate -> toolpath_estimate / toolpath_emit_gcode,
//         and checks every allocation under a mem.Tracking_Allocator.

toolpath_test_finite :: proc(x: f64) -> bool {
	return !(math.is_nan(x) || math.is_inf(x, 0))
}

// Extracts the absolute E word (mm of filament) from one "G1 ..." move.
toolpath_test_line_e :: proc(line: string) -> (e: f64, has: bool) {
	at := strings.index(line, "E")
	if at < 0 || at + 1 >= len(line) {
		return 0, false
	}
	rest := line[at + 1:]
	end := 0
	for end < len(rest) && rest[end] != ' ' && rest[end] != '\t' && rest[end] != '\r' {
		end += 1
	}
	value, parsed := strconv.parse_f64(rest[:end])
	if !parsed {
		return 0, false
	}
	return value, true
}

@(test)
test_toolpath_box_estimate :: proc(t: ^testing.T) {
	doc: ir.Document
	ir.document_init(&doc, "toolpath box")
	defer ir.document_destroy(&doc)
	box, err := make_box(&doc, "box", 20, 20, 10)
	defer solid_destroy(&box)
	if !testing.expectf(t, err.kind == .None, "box build failed: %s", err.message) {
		return
	}
	m := solid_tessellate(&box, 0.05)
	defer mesh.mesh_destroy(&m)

	stats, ok := toolpath_estimate(&m, DEFAULT_TOOLPATH_CONFIG)
	if !testing.expect(t, ok) {
		return
	}
	testing.expect_value(t, stats.layer_count, 50)
	testing.expectf(t, stats.perimeter_len_mm > 0, "perimeter length must be positive, got %v", stats.perimeter_len_mm)
	testing.expectf(t, stats.infill_len_mm > 0, "infill length must be positive, got %v", stats.infill_len_mm)
	testing.expectf(t, stats.travel_len_mm > 0, "travel length must be positive, got %v", stats.travel_len_mm)
	testing.expectf(t, stats.extruded_vol_mm3 > 0, "extruded volume must be positive, got %v", stats.extruded_vol_mm3)
	testing.expectf(t, stats.filament_len_mm > 0, "filament length must be positive, got %v", stats.filament_len_mm)
	testing.expectf(t, stats.filament_mass_g > 0, "filament mass must be positive, got %v", stats.filament_mass_g)
	testing.expectf(t, stats.estimated_time_s > 0, "estimated time must be positive, got %v", stats.estimated_time_s)
	// 20 x 20 x 10 mm at 40 % extrusion width / 0.2 mm layers: the walls alone are 20 m of path.
	testing.expectf(t, stats.perimeter_len_mm > 1000, "perimeters look too short: %v", stats.perimeter_len_mm)

	dense := DEFAULT_TOOLPATH_CONFIG
	dense.infill_ratio = 0.40
	dense_stats, dense_ok := toolpath_estimate(&m, dense)
	if !testing.expect(t, dense_ok) {
		return
	}
	testing.expectf(
		t,
		dense_stats.infill_len_mm > stats.infill_len_mm,
		"doubling the infill ratio must lengthen the infill: %v vs %v",
		dense_stats.infill_len_mm,
		stats.infill_len_mm,
	)
	testing.expectf(
		t,
		dense_stats.filament_mass_g > stats.filament_mass_g,
		"doubling the infill ratio must add filament mass: %v vs %v",
		dense_stats.filament_mass_g,
		stats.filament_mass_g,
	)
	// Walls do not depend on the infill ratio, so only the infill term may move.
	testing.expectf(
		t,
		abs(dense_stats.perimeter_len_mm - stats.perimeter_len_mm) < 1e-9,
		"perimeters must ignore the infill ratio: %v vs %v",
		dense_stats.perimeter_len_mm,
		stats.perimeter_len_mm,
	)

	// A 20 x 20 x 10 mm solid is 4000 mm3 of plastic; the estimate must stay in the sane envelope.
	testing.expectf(t, stats.extruded_vol_mm3 < 4000, "extruded volume above the solid bound: %v", stats.extruded_vol_mm3)
}

@(test)
test_toolpath_hollow_cylinder_holes :: proc(t: ^testing.T) {
	doc: ir.Document
	ir.document_init(&doc, "toolpath bore")
	defer ir.document_destroy(&doc)

	solid, err := make_box(&doc, "solid", 20, 20, 6)
	defer solid_destroy(&solid)
	if !testing.expectf(t, err.kind == .None, "solid box build failed: %s", err.message) {
		return
	}
	m_solid := solid_tessellate(&solid, 0.05)
	defer mesh.mesh_destroy(&m_solid)

	// Same 20 x 20 footprint with a 10 x 10 through bore: one hole loop per layer.
	bored_profile := [][][2]f64{
		{{0, 0}, {20, 0}, {20, 20}, {0, 20}},
		{{5, 5}, {15, 5}, {15, 15}, {5, 15}},
	}
	m_bored, _, bored_err := extrude_profile_mesh(&doc, "bored", bored_profile, 6)
	defer mesh.mesh_destroy(&m_bored)
	if !testing.expectf(t, bored_err.kind == .None, "bored body build failed: %s", bored_err.message) {
		return
	}

	solid_stats, solid_ok := toolpath_estimate(&m_solid, DEFAULT_TOOLPATH_CONFIG)
	bored_stats, bored_ok := toolpath_estimate(&m_bored, DEFAULT_TOOLPATH_CONFIG)
	if !testing.expect(t, solid_ok && bored_ok) {
		return
	}
	testing.expect_value(t, solid_stats.layer_count, 30)
	testing.expect_value(t, bored_stats.layer_count, 30)

	testing.expectf(t, toolpath_test_finite(bored_stats.infill_len_mm), "bored infill must be finite, got %v", bored_stats.infill_len_mm)
	testing.expectf(t, toolpath_test_finite(bored_stats.perimeter_len_mm), "bored perimeter must be finite")
	testing.expectf(t, toolpath_test_finite(bored_stats.travel_len_mm), "bored travel must be finite")
	testing.expectf(t, bored_stats.infill_len_mm > 0, "the bored body still needs infill, got %v", bored_stats.infill_len_mm)

	// The bore is void: even-odd pairing must shorten every scanline that crosses it.
	testing.expectf(
		t,
		bored_stats.infill_len_mm < solid_stats.infill_len_mm,
		"the bore must remove infill: %v vs %v",
		bored_stats.infill_len_mm,
		solid_stats.infill_len_mm,
	)
	// Two closed loops per layer instead of one.
	testing.expectf(
		t,
		bored_stats.perimeter_len_mm > solid_stats.perimeter_len_mm,
		"the bore adds a wall loop: %v vs %v",
		bored_stats.perimeter_len_mm,
		solid_stats.perimeter_len_mm,
	)
	// The removed void is smaller than the extra wall loop it introduces, so only the infill term is
	// allowed to shrink; mass stays finite and positive either way.
	testing.expectf(t, bored_stats.filament_mass_g > 0, "the bored part still extrudes plastic")
	testing.expectf(t, toolpath_test_finite(solid_stats.extruded_vol_mm3), "solid volume must stay finite")
}

@(test)
test_toolpath_gcode_output :: proc(t: ^testing.T) {
	doc: ir.Document
	ir.document_init(&doc, "toolpath gcode")
	defer ir.document_destroy(&doc)
	box, err := make_box(&doc, "box", 10, 10, 2)
	defer solid_destroy(&box)
	if !testing.expectf(t, err.kind == .None, "box build failed: %s", err.message) {
		return
	}
	m := solid_tessellate(&box, 0.05)
	defer mesh.mesh_destroy(&m)

	gcode, stats, ok := toolpath_emit_gcode(&m, DEFAULT_TOOLPATH_CONFIG)
	defer {
		if len(gcode) > 0 {
			delete(gcode)
		}
	}
	if !testing.expect(t, ok) {
		return
	}
	testing.expectf(t, len(gcode) > 0, "gcode must not be empty")
	testing.expect_value(t, stats.layer_count, 10)
	testing.expect(t, strings.contains(gcode, "G21"))
	testing.expect(t, strings.contains(gcode, "G90"))
	testing.expect(t, strings.contains(gcode, "M82"))
	testing.expect(t, strings.contains(gcode, ";LAYER_CHANGE"))
	testing.expect(t, strings.contains(gcode, "G1 X"))
	testing.expect(t, strings.contains(gcode, "G28"))
	testing.expect(t, strings.contains(gcode, "M104 S0"))
	testing.expect(t, strings.contains(gcode, "M140 S0"))
	testing.expect(t, strings.has_suffix(gcode, "\n"))

	lines := strings.split_lines(gcode, context.temp_allocator)
	previous: f64
	increases := 0
	for line in lines {
		if !strings.has_prefix(line, "G1 ") {
			continue
		}
		e, has := toolpath_test_line_e(line)
		if !testing.expectf(t, has, "every G1 move needs an E word: %s", line) {
			continue
		}
		testing.expectf(t, e >= previous, "absolute extrusion must never decrease: %.5f after %.5f", e, previous)
		if e > previous {
			increases += 1
		}
		previous = e
	}
	testing.expectf(t, increases > 10, "expected many extruding moves, got %d", increases)
	testing.expectf(t, previous > 0, "total filament must be positive, got %v", previous)

	// Absolute E is filament length; it has to agree with the reported statistics.
	testing.expectf(t, abs(previous - stats.filament_len_mm) < stats.filament_len_mm * 0.01,
		"emitted E %.5f must track the estimate %.5f", previous, stats.filament_len_mm)
}

@(test)
test_toolpath_invalid_and_no_leaks :: proc(t: ^testing.T) {
	doc: ir.Document
	ir.document_init(&doc, "toolpath invalid")
	defer ir.document_destroy(&doc)
	box, err := make_box(&doc, "box", 12, 12, 4)
	defer solid_destroy(&box)
	if !testing.expectf(t, err.kind == .None, "box build failed: %s", err.message) {
		return
	}
	m := solid_tessellate(&box, 0.05)
	defer mesh.mesh_destroy(&m)
	empty: mesh.Tri_Mesh

	tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tracker, context.allocator)
	defer mem.tracking_allocator_destroy(&tracker)
	a := mem.tracking_allocator(&tracker)

	{
		// Nil mesh, empty mesh.
		nil_stats, nil_ok := toolpath_estimate(nil, DEFAULT_TOOLPATH_CONFIG, a)
		testing.expectf(t, !nil_ok, "a nil mesh must be rejected, got %v", nil_stats)
		empty_stats, empty_ok := toolpath_estimate(&empty, DEFAULT_TOOLPATH_CONFIG, a)
		testing.expectf(t, !empty_ok, "an empty mesh must be rejected, got %v", empty_stats)

		// Zero / negative layer height, nozzle, filament, and feeds.
		bad := [5]Toolpath_Config{
			DEFAULT_TOOLPATH_CONFIG,
			DEFAULT_TOOLPATH_CONFIG,
			DEFAULT_TOOLPATH_CONFIG,
			DEFAULT_TOOLPATH_CONFIG,
			DEFAULT_TOOLPATH_CONFIG,
		}
		bad[0].layer_height_mm = 0
		bad[1].nozzle_d_mm = 0
		bad[2].filament_d_mm = -1.75
		bad[3].print_speed_mm_s = 0
		bad[4].travel_speed_mm_s = -150
		for cfg in bad {
			rejected_stats, rejected_ok := toolpath_estimate(&m, cfg, a)
			testing.expectf(t, !rejected_ok, "an out-of-range config must be rejected, got %v", rejected_stats)
			rejected_gcode, rejected_gcode_stats, rejected_gcode_ok := toolpath_emit_gcode(&m, cfg, a)
			testing.expectf(t, !rejected_gcode_ok, "gcode must refuse the same config, got %v", rejected_gcode_stats)
			testing.expect_value(t, len(rejected_gcode), 0)
			if len(rejected_gcode) > 0 {
				delete(rejected_gcode, a)
			}
		}

		// The good configuration must still work and return every byte to the caller allocator.
		stats, ok := toolpath_estimate(&m, DEFAULT_TOOLPATH_CONFIG, a)
		testing.expect(t, ok)
		testing.expect_value(t, stats.layer_count, 20)
		gcode, _, gcode_ok := toolpath_emit_gcode(&m, DEFAULT_TOOLPATH_CONFIG, a)
		testing.expect(t, gcode_ok)
		testing.expect(t, len(gcode) > 0)
		if len(gcode) > 0 {
			delete(gcode, a)
		}
	}

	leaked := len(tracker.allocation_map)
	testing.expectf(t, leaked == 0, "toolpath leaked %d allocations", leaked)
	testing.expect_value(t, len(tracker.bad_free_array), 0)
}
