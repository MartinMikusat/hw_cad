package brep

import "core:math"
import "core:mem"
import "core:strings"
import "core:testing"
import ir "hwcad:ir"
import "hwcad:mesh"
import "hwcad:sketch2d"

@(test)
test_sheet_bend_90deg_exact :: proc(t: ^testing.T) {
	spec := Sheet_Bend_Spec{2, 2, 0.40, 90}
	bend, ok := sheet_bend_calc(spec)
	testing.expect(t, ok)
	ba := math.PI / 2 * 2.8
	bd := 8 - ba
	testing.expect(t, math.abs(bend.bend_allowance_mm - ba) < 1e-12)
	testing.expect(t, math.abs(bend.outside_setback_mm - 4) < 1e-12)
	testing.expect(t, math.abs(bend.bend_deduction_mm - bd) < 1e-12)
	length, valid := sheet_flat_length([]f64{30, 40}, []Sheet_Bend_Spec{spec})
	testing.expect(t, valid && math.abs(length - (70 - bd)) < 1e-12)
}

@(test)
test_sheet_l_bracket_watertight_and_volume :: proc(t: ^testing.T) {
	doc: ir.Document
	ir.document_init(&doc, "sheet")
	defer ir.document_destroy(&doc)
	m, length, width, fid, err := make_sheet_l_bracket_mesh(&doc, "bracket", 50, 30, 40, 2, 2)
	defer mesh.mesh_destroy(&m)
	testing.expect_value(t, err.kind, ir.Error_Kind.None)
	if err.kind != .None {
		return
	}
	testing.expect(t, m.watertight && m.volume_mm3 > 0)
	expected := ((26 + 36) * 2 + math.PI / 4 * (16 - 4)) * 50
	testing.expect(t, math.abs(m.volume_mm3 - expected) < expected * 0.005)
	testing.expect(t, math.abs(length - (62 + math.PI * 1.4)) < 1e-12 && width == 50)
	testing.expect_value(t, m.bounds_min, [3]f32{0, 0, 0})
	testing.expect_value(t, m.bounds_max, [3]f32{30, 50, 40})
	testing.expect(t, fid != 0 && len(doc.features) == 1 && len(doc.provenance) > 3)
	for entry in doc.provenance {
		testing.expect_value(t, entry.feature_id, fid)
	}
}

@(test)
test_sheet_u_channel :: proc(t: ^testing.T) {
	doc: ir.Document
	ir.document_init(&doc, "sheet")
	defer ir.document_destroy(&doc)
	m, length, width, _, err := make_sheet_u_channel_mesh(&doc, "channel", 50, 20, 30, 40, 2, 2)
	defer mesh.mesh_destroy(&m)
	testing.expect(t, err.kind == .None && m.watertight)
	expected := (74 * 2 + math.PI * 6) * 50
	testing.expect(t, math.abs(m.volume_mm3 - expected) < expected * 0.005)
	testing.expect(t, math.abs(length - (74 + math.PI * 2.8)) < 1e-12 && width == 50)
	testing.expect_value(t, m.bounds_max, [3]f32{30, 50, 40})
}

@(test)
test_sheet_flat_dxf_output :: proc(t: ^testing.T) {
	dxf, ok := export_sheet_flat_dxf(80, 50, []f64{20, 60})
	defer delete(dxf, context.allocator)
	testing.expect(t, ok)
	for token in ([]string{"AC1015", "$INSUNITS\n70\n4\n", "0\nLWPOLYLINE\n8\nCUT\n", "0\nLINE\n8\nBEND\n"}) {
		testing.expect(t, strings.contains(dxf, token))
	}
	res, msg, parsed := sketch2d.dxf_parse_bytes(transmute([]byte)dxf)
	defer sketch2d.dxf_import_destroy(&res)
	testing.expect(t, parsed, msg)
	testing.expect_value(t, res.stats.insunits, 4)
	testing.expect_value(t, res.stats.lwpolylines, 1)
	testing.expect_value(t, res.stats.lines, 2)
	testing.expect_value(t, res.stats.loops_closed, 1)
	testing.expect_value(t, res.stats.loops_open, 2)
}

@(test)
test_sheet_invalid_and_no_leaks :: proc(t: ^testing.T) {
	tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tracker, context.allocator)
	defer {
		testing.expect_value(t, len(tracker.allocation_map), 0)
		testing.expect_value(t, len(tracker.bad_free_array), 0)
		mem.tracking_allocator_destroy(&tracker)
	}
	alloc := mem.tracking_allocator(&tracker)
	doc: ir.Document
	ir.document_init(&doc, "sheet", allocator = alloc)
	defer ir.document_destroy(&doc)
	bad := []Sheet_Bend_Spec{
		{0, 2, 0.4, 90}, {2, -1, 0.4, 90}, {2, 2, 0, 90}, {2, 2, 1.1, 90},
		{2, 2, 0.4, 0}, {2, 2, 0.4, 180}, {math.inf_f64(1), 2, 0.4, 90},
		{2, math.nan_f64(), 0.4, 90}, {2, 2, math.nan_f64(), 90}, {2, 2, 1, math.nan_f64()},
	}
	for spec in bad {
		_, accepted := sheet_bend_calc(spec)
		testing.expect(t, !accepted)
	}
	_, valid := sheet_flat_length([]f64{30, 40}, nil)
	testing.expect(t, !valid)
	for legs in ([][2]f64{{4, 40}, {30, 3}}) {
		rejected, _, _, _, failure := make_sheet_l_bracket_mesh(
			&doc, "short", 50, legs[0], legs[1], 2, 2, allocator = alloc,
		)
		mesh.mesh_destroy(&rejected)
		testing.expect(t, failure.kind == .Param_Out_Of_Range)
	}
	testing.expect(t, len(doc.features) == 0 && len(doc.provenance) == 0)
	m, length, width, _, err := make_sheet_l_bracket_mesh(&doc, "valid", 50, 30, 40, 2, 2, allocator = alloc)
	defer mesh.mesh_destroy(&m)
	testing.expect(t, err.kind == .None)
	dxf, ok := export_sheet_flat_dxf(length, width, []f64{28}, alloc)
	defer delete(dxf, alloc)
	testing.expect(t, ok)
}
