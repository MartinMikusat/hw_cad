package brep

import "core:math"
import "core:mem"
import "core:testing"

import p21 "hwcad:step_p21"

// Role: Comprehensive exact B-rep DFM parity matrix for the native lossless AP242 mechanical
//       primitives: planar/prismatic parts and cylindrical/spherical parts, each round-tripped
//       through export_tbrep_solid_step -> p21.parse -> analyze_step_brep_dfm.
// Wiring: tbrep_make_* mechanical builders -> export_tbrep_solid_step -> p21.parse ->
//         analyze_step_brep_dfm -> BRep_DFM_Report, under one mem.Tracking_Allocator per test.
// Note:   Every @(test) registers its leak check as the FIRST defer, so all solids, STEP buffers,
//         p21 documents and DFM reports must be released inside the test body or its helpers.

Bdfmf_Planar_Kind :: enum {
	LBracket,
	UChannel,
	PocketPlate,
	TSlotPlate,
	StairBlock,
	DovetailPlate,
	RibPlate,
	RectTube,
	HexPrism,
	SlottedPlate,
	CChannel,
	AngleGusset,
	MultiSlotPlate,
}

Bdfmf_Planar_Case :: struct {
	kind:        Bdfmf_Planar_Kind,
	tag:         string,
	faces_total: int,
}

Bdfmf_Cyl_Kind :: enum {
	Tube,
	FlangeBushing,
	BossPlate,
	CounterborePlate,
	HexStandoff,
	SteppedShaft,
	HollowSphere,
	BoltCirclePlate,
	MountingPlate,
	PipeFlange,
}

Bdfmf_Cyl_Case :: struct {
	kind:             Bdfmf_Cyl_Kind,
	tag:              string,
	faces_total:      int,
	faces_plane:      int,
	faces_cyl:        int,
	faces_sphere:     int,
	hole_count:       int,
	min_hole_diam_mm: f64,
	max_hole_diam_mm: f64,
}

@(private = "file")
bdfmf_check_leaks :: proc(t: ^testing.T, track: ^mem.Tracking_Allocator) {
	for _, entry in track.allocation_map {
		testing.expectf(t, false, "bdfmf: leaked %v bytes allocated at %v", entry.size, entry.location)
	}
	for entry in track.bad_free_array {
		testing.expectf(t, false, "bdfmf: bad free of %v from %v", entry.memory, entry.location)
	}
}

@(private = "file")
bdfmf_close :: proc(got, want: f64) -> bool {
	return math.abs(got - want) <= 1e-6
}

@(private = "file")
bdfmf_export_dfm :: proc(
	t: ^testing.T,
	s: ^TBRep_Solid,
	tag: string,
	alloc: mem.Allocator,
) -> (rep: BRep_DFM_Report, ok: bool) {
	step, exported := export_tbrep_solid_step(s, alloc)
	defer {
		if len(step) > 0 {
			delete(step, alloc)
		}
	}
	testing.expectf(t, exported, "%s: export_tbrep_solid_step rejected the solid", tag)
	if !exported {
		return {}, false
	}

	raw := transmute([]byte)step
	f: p21.File
	perr := p21.parse(raw, &f, alloc)
	defer p21.file_destroy(&f)
	testing.expectf(t, perr.message == "", "%s: AP242 parse failed at line %v: %v", tag, perr.line, perr.message)
	if perr.message != "" {
		return {}, false
	}

	return analyze_step_brep_dfm(&f, {0, 0, 1}, alloc), true
}

@(private = "file")
bdfmf_expect_common :: proc(t: ^testing.T, tag: string, rep: ^BRep_DFM_Report) {
	testing.expectf(t, rep.ok, "%s: analyze_step_brep_dfm reported an error", tag)
	testing.expectf(t, rep.faces_bspline == 0, "%s: faces_bspline = %d, want 0", tag, rep.faces_bspline)
	testing.expectf(t, rep.faces_swept == 0, "%s: faces_swept = %d, want 0", tag, rep.faces_swept)
	testing.expectf(
		t,
		rep.best_zero_draft_planes <= rep.zero_draft_planes,
		"%s: best_zero_draft_planes %d exceeds zero_draft_planes %d",
		tag,
		rep.best_zero_draft_planes,
		rep.zero_draft_planes,
	)
}

@(private = "file")
bdfmf_expect_planar_case :: proc(
	t: ^testing.T,
	tag: string,
	s: ^TBRep_Solid,
	want_faces: int,
	alloc: mem.Allocator,
) {
	rep, analyzed := bdfmf_export_dfm(t, s, tag, alloc)
	if !analyzed {
		return
	}
	defer brep_dfm_report_destroy(&rep)

	bdfmf_expect_common(t, tag, &rep)
	testing.expectf(t, rep.faces_total == want_faces, "%s: faces_total = %d, want %d", tag, rep.faces_total, want_faces)
	testing.expectf(
		t,
		rep.faces_plane == rep.faces_total,
		"%s: faces_plane = %d, want faces_total %d",
		tag,
		rep.faces_plane,
		rep.faces_total,
	)
	testing.expectf(t, rep.hole_count == 0, "%s: hole_count = %d, want 0", tag, rep.hole_count)
	testing.expectf(t, rep.faces_cyl == 0, "%s: faces_cyl = %d, want 0", tag, rep.faces_cyl)
	testing.expectf(t, rep.faces_cone == 0, "%s: faces_cone = %d, want 0", tag, rep.faces_cone)
	testing.expectf(t, rep.faces_sphere == 0, "%s: faces_sphere = %d, want 0", tag, rep.faces_sphere)
	testing.expectf(t, rep.faces_torus == 0, "%s: faces_torus = %d, want 0", tag, rep.faces_torus)
}

@(private = "file")
bdfmf_expect_cyl_case :: proc(
	t: ^testing.T,
	c: Bdfmf_Cyl_Case,
	s: ^TBRep_Solid,
	alloc: mem.Allocator,
) {
	rep, analyzed := bdfmf_export_dfm(t, s, c.tag, alloc)
	if !analyzed {
		return
	}
	defer brep_dfm_report_destroy(&rep)

	bdfmf_expect_common(t, c.tag, &rep)
	testing.expectf(
		t,
		rep.faces_total == c.faces_total,
		"%s: faces_total = %d, want %d",
		c.tag,
		rep.faces_total,
		c.faces_total,
	)
	testing.expectf(
		t,
		rep.faces_plane == c.faces_plane,
		"%s: faces_plane = %d, want %d",
		c.tag,
		rep.faces_plane,
		c.faces_plane,
	)
	testing.expectf(t, rep.faces_cyl == c.faces_cyl, "%s: faces_cyl = %d, want %d", c.tag, rep.faces_cyl, c.faces_cyl)
	testing.expectf(
		t,
		rep.faces_sphere == c.faces_sphere,
		"%s: faces_sphere = %d, want %d",
		c.tag,
		rep.faces_sphere,
		c.faces_sphere,
	)
	testing.expectf(
		t,
		rep.hole_count == c.hole_count,
		"%s: hole_count = %d, want %d",
		c.tag,
		rep.hole_count,
		c.hole_count,
	)
	testing.expectf(
		t,
		bdfmf_close(rep.min_hole_diam_mm, c.min_hole_diam_mm),
		"%s: min_hole_diam_mm = %v, want %v (within 1e-6)",
		c.tag,
		rep.min_hole_diam_mm,
		c.min_hole_diam_mm,
	)
	testing.expectf(
		t,
		bdfmf_close(rep.max_hole_diam_mm, c.max_hole_diam_mm),
		"%s: max_hole_diam_mm = %v, want %v (within 1e-6)",
		c.tag,
		rep.max_hole_diam_mm,
		c.max_hole_diam_mm,
	)
}

@(test)
test_bdfm_mech_family_planar_and_prismatic :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	mem.tracking_allocator_init(&track, context.allocator)
	alloc := mem.tracking_allocator(&track)
	defer {
		bdfmf_check_leaks(t, &track)
		mem.tracking_allocator_destroy(&track)
	}

	slots := [3]TBRep_Slot{
		{10, 8, 10, 24},
		{35, 8, 10, 24},
		{60, 8, 10, 24},
	}
	cases := [13]Bdfmf_Planar_Case{
		{kind = .LBracket, tag = "bdfmf_l_bracket", faces_total = 8},
		{kind = .UChannel, tag = "bdfmf_u_channel", faces_total = 10},
		{kind = .PocketPlate, tag = "bdfmf_pocket_plate", faces_total = 11},
		{kind = .TSlotPlate, tag = "bdfmf_tslot_plate", faces_total = 14},
		{kind = .StairBlock, tag = "bdfmf_stair_block", faces_total = 10},
		{kind = .DovetailPlate, tag = "bdfmf_dovetail_plate", faces_total = 10},
		{kind = .RibPlate, tag = "bdfmf_rib_plate", faces_total = 10},
		{kind = .RectTube, tag = "bdfmf_rect_tube", faces_total = 10},
		{kind = .HexPrism, tag = "bdfmf_hex_prism", faces_total = 8},
		{kind = .SlottedPlate, tag = "bdfmf_slotted_plate", faces_total = 10},
		{kind = .CChannel, tag = "bdfmf_c_channel", faces_total = 14},
		{kind = .AngleGusset, tag = "bdfmf_angle_gusset", faces_total = 5},
		{kind = .MultiSlotPlate, tag = "bdfmf_multi_slot_plate", faces_total = 18},
	}

	for c in cases {
		s: TBRep_Solid
		err := ""
		made := false
		switch c.kind {
		case .LBracket:
			s, made = tbrep_make_l_bracket(c.tag, {0, 0, 0}, 40, 30, 25, 4, alloc)
		case .UChannel:
			s, made = tbrep_make_u_channel(c.tag, {0, 0, 0}, 60, 30, 20, 3, alloc)
		case .PocketPlate:
			s, err, made = tbrep_make_pocket_plate(c.tag, {0, 0, 0}, {60, 40, 12}, {15, 10}, {30, 20}, 6, alloc)
		case .TSlotPlate:
			s, made = tbrep_make_tslot_plate(c.tag, {0, 0, 0}, 60, 40, 20, 8, 4, 16, 6, alloc)
		case .StairBlock:
			s, made = tbrep_make_stair_block(c.tag, {0, 0, 0}, 30, 10, 5, 3, alloc)
		case .DovetailPlate:
			s, made = tbrep_make_dovetail_plate(c.tag, {0, 0, 0}, 60, 40, 20, 10, 18, 8, alloc)
		case .RibPlate:
			s, made = tbrep_make_rib_plate(c.tag, {0, 0, 0}, 60, 40, 4, 2.5, 12, alloc)
		case .RectTube:
			s, made = tbrep_make_rect_tube(c.tag, {0, 0, 0}, 40, 20, 60, 3, alloc)
		case .HexPrism:
			s, made = tbrep_make_hex_prism(c.tag, {0, 0}, 0, 10, 8, alloc)
		case .SlottedPlate:
			s, made = tbrep_make_slotted_plate(c.tag, {0, 0, 0}, 60, 40, 8, 15, 12, 30, 16, alloc)
		case .CChannel:
			s, made = tbrep_make_c_channel(c.tag, {0, 0, 0}, 60, 40, 30, 8, 3, alloc)
		case .AngleGusset:
			s, made = tbrep_make_angle_gusset(c.tag, {0, 0, 0}, 5, 24, 18, alloc)
		case .MultiSlotPlate:
			s, err, made = tbrep_make_multi_slot_plate(c.tag, {0, 0, 0}, 80, 40, 6, slots[:], alloc)
		}

		if !made {
			testing.expectf(t, false, "%s: builder rejected the planar mechanical primitive: %s", c.tag, err)
			tbrep_destroy(&s)
			continue
		}
		bdfmf_expect_planar_case(t, c.tag, &s, c.faces_total, alloc)
		tbrep_destroy(&s)
	}
}

@(test)
test_bdfm_mech_family_cylindrical_and_spherical :: proc(t: ^testing.T) {
	track: mem.Tracking_Allocator
	mem.tracking_allocator_init(&track, context.allocator)
	alloc := mem.tracking_allocator(&track)
	defer {
		bdfmf_check_leaks(t, &track)
		mem.tracking_allocator_destroy(&track)
	}

	cbores := [2]TBRep_Counterbore{
		{center = {25, 15}, hole_r = 2.75, cb_r = 5, cb_depth = 5.4},
		{center = {55, 15}, hole_r = 2.75, cb_r = 5, cb_depth = 5.4},
	}
	cases := [10]Bdfmf_Cyl_Case{
		{
			kind = .Tube,
			tag = "bdfmf_tube",
			faces_total = 4,
			faces_plane = 2,
			faces_cyl = 2,
			faces_sphere = 0,
			hole_count = 1,
			min_hole_diam_mm = 12.0,
			max_hole_diam_mm = 12.0,
		},
		{
			kind = .FlangeBushing,
			tag = "bdfmf_flange_bushing",
			faces_total = 6,
			faces_plane = 3,
			faces_cyl = 3,
			faces_sphere = 0,
			hole_count = 1,
			min_hole_diam_mm = 12.0,
			max_hole_diam_mm = 12.0,
		},
		{
			kind = .BossPlate,
			tag = "bdfmf_boss_plate",
			faces_total = 9,
			faces_plane = 7,
			faces_cyl = 2,
			faces_sphere = 0,
			hole_count = 1,
			min_hole_diam_mm = 8.0,
			max_hole_diam_mm = 8.0,
		},
		{
			kind = .CounterborePlate,
			tag = "bdfmf_counterbore_plate",
			faces_total = 12,
			faces_plane = 8,
			faces_cyl = 4,
			faces_sphere = 0,
			hole_count = 4,
			min_hole_diam_mm = 5.5,
			max_hole_diam_mm = 10.0,
		},
		{
			kind = .HexStandoff,
			tag = "bdfmf_hex_standoff",
			faces_total = 9,
			faces_plane = 8,
			faces_cyl = 1,
			faces_sphere = 0,
			hole_count = 1,
			min_hole_diam_mm = 5.0,
			max_hole_diam_mm = 5.0,
		},
		{
			kind = .SteppedShaft,
			tag = "bdfmf_stepped_shaft",
			faces_total = 7,
			faces_plane = 4,
			faces_cyl = 3,
			faces_sphere = 0,
			hole_count = 0,
			min_hole_diam_mm = 0.0,
			max_hole_diam_mm = 0.0,
		},
		{
			kind = .HollowSphere,
			tag = "bdfmf_hollow_sphere",
			faces_total = 2,
			faces_plane = 0,
			faces_cyl = 0,
			faces_sphere = 2,
			hole_count = 0,
			min_hole_diam_mm = 0.0,
			max_hole_diam_mm = 0.0,
		},
		{
			kind = .BoltCirclePlate,
			tag = "bdfmf_bolt_circle_plate",
			faces_total = 11,
			faces_plane = 6,
			faces_cyl = 5,
			faces_sphere = 0,
			hole_count = 5,
			min_hole_diam_mm = 3.2,
			max_hole_diam_mm = 22.2,
		},
		{
			kind = .MountingPlate,
			tag = "bdfmf_mounting_plate",
			faces_total = 11,
			faces_plane = 6,
			faces_cyl = 5,
			faces_sphere = 0,
			hole_count = 5,
			min_hole_diam_mm = 5.0,
			max_hole_diam_mm = 20.0,
		},
		{
			kind = .PipeFlange,
			tag = "bdfmf_pipe_flange",
			faces_total = 10,
			faces_plane = 2,
			faces_cyl = 8,
			faces_sphere = 0,
			hole_count = 7,
			min_hole_diam_mm = 8.4,
			max_hole_diam_mm = 30.0,
		},
	}

	for c in cases {
		s: TBRep_Solid
		err := ""
		made := false
		switch c.kind {
		case .Tube:
			s, made = tbrep_make_tube(c.tag, {0, 0, 0}, 12, 6, 20, 32, alloc)
		case .FlangeBushing:
			s, made = tbrep_make_flange_bushing(c.tag, {0, 0, 0}, 20, 12, 6, 5, 10, 32, alloc)
		case .BossPlate:
			s, err, made = tbrep_make_boss_plate(c.tag, {0, 0, 0}, {60, 40, 8}, {30, 20}, 10, 6, 4, 32, alloc)
		case .CounterborePlate:
			s, err, made = tbrep_make_counterbore_plate(c.tag, {10, -5, 3}, {60, 40, 12}, cbores[:], 32, alloc)
		case .HexStandoff:
			s, made = tbrep_make_hex_standoff(c.tag, {0, 0}, 0, 10, 2.5, 15, 32, alloc)
		case .SteppedShaft:
			s, made = tbrep_make_stepped_shaft(c.tag, {0, 0, 0}, 15, 10, 10, 20, 6, 12, 32, alloc)
		case .HollowSphere:
			s, made = tbrep_make_hollow_sphere(c.tag, {0, 0, 0}, 15, 10, alloc)
		case .BoltCirclePlate:
			s, err, made = tbrep_make_bolt_circle_plate(c.tag, {0, 0, 0}, {42.3, 42.3, 6}, 4, 15.5, 1.6, 11.1, 32, alloc)
		case .MountingPlate:
			s, err, made = tbrep_make_mounting_plate(c.tag, {0, 0, 0}, {80, 60, 8}, 8, 2.5, 10, 32, alloc)
		case .PipeFlange:
			s, err, made = tbrep_make_pipe_flange(c.tag, {0, 0, 0}, 45, 15, 12, 6, 32, 4.2, 32, alloc)
		}

		if !made {
			testing.expectf(t, false, "%s: builder rejected the cylindrical/spherical mechanical primitive: %s", c.tag, err)
			tbrep_destroy(&s)
			continue
		}
		bdfmf_expect_cyl_case(t, c, &s, alloc)
		tbrep_destroy(&s)
	}
}
