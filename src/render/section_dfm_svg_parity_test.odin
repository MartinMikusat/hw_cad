package render

import "core:fmt"
import "core:math"
import "core:mem"
import "core:strings"
import "core:testing"

// Role: parity suite for the two Swiss-Grid sheets in this package —
// `section_svg.odin` (ANSI-31 hatched cross-sections) and
// `dfm_report_svg.odin` (2x2 process scorecard). It pins the SVG envelope, the
// `evenodd` hole fill, the XML escaping contract, the scale bar and every
// leak/NaN guard on a `mem.Tracking_Allocator`.
// Wiring: each helper owns *all* of its `defer`s, so the outer `@(test)` may
// inspect the tracker only after the helper has returned and freed everything.

// ---------------------------------------------------------------------------
// Shared audit helpers
// ---------------------------------------------------------------------------

// Case-variant sweep for a poisoned metric token: `%.2f` / `%.1f` of a NaN or
// an Inf would print verbatim, so a substring test is the real guarantee.
sds_has_poison :: proc(svg: string) -> bool {
	for needle in ([6]string{"nan", "NaN", "NAN", "inf", "Inf", "INF"}) {
		if strings.contains(svg, needle) {
			return true
		}
	}
	return false
}

// Number of byte occurrences; counts subpaths (`M`) and closers (`Z`) inside
// the single hatched contour path.
sds_count_byte :: proc(s: string, c: u8) -> int {
	n := 0
	for i in 0 ..< len(s) {
		if s[i] == c {
			n += 1
		}
	}
	return n
}

SDS_PATH_PREFIX :: `<path d="`

// The `d` attribute of the first plain `<path d="...">` element, i.e. the
// hatched contour. Dimension and scale-bar paths carry a `fill`/`stroke`
// attribute before `d`, so they never match this prefix.
sds_path_data :: proc(svg: string) -> (string, bool) {
	start := strings.index(svg, SDS_PATH_PREFIX)
	if start < 0 {
		return "", false
	}
	rest := svg[start + len(SDS_PATH_PREFIX):]
	end := strings.index(rest, `"`)
	if end < 0 {
		return "", false
	}
	return rest[:end], true
}

// Generic envelope check shared by both sheets.
sds_svg_envelope_ok :: proc(svg: string) -> bool {
	if !strings.contains(svg, "<svg") {
		return false
	}
	if !strings.contains(svg, "</svg>") {
		return false
	}
	if !strings.contains(svg, `xmlns="http://www.w3.org/2000/svg"`) {
		return false
	}
	return strings.contains(svg, "viewBox=")
}

// ---------------------------------------------------------------------------
// Section sheet fixtures
// ---------------------------------------------------------------------------

// 60 x 40 outer plate (CCW) with a clockwise square through-hole and a
// clockwise octagonal through-hole: the winding is deliberately hostile to a
// non-zero rule, so only `fill-rule="evenodd"` keeps both holes hollow.
Sds_Section_Plate :: struct {
	outer:  [5][2]f64,
	square: [5][2]f64,
	circle: [9][2]f64,
}

sds_perforated_plate :: proc() -> Sds_Section_Plate {
	plate := Sds_Section_Plate{
		outer  = {{0, 0}, {60, 0}, {60, 40}, {0, 40}, {0, 0}},
		square = {{40, 12}, {40, 28}, {52, 28}, {52, 12}, {40, 12}},
	}
	// Radius-6 octagon around (16, 20) walked clockwise and closed by
	// repeating the first vertex, exactly as `brep.Slice_Result.loops` does.
	for i in 0 ..< 8 {
		ang := -f64(i) * (math.PI * 0.25)
		plate.circle[i] = [2]f64{16.0 + 6.0 * math.cos(ang), 20.0 + 6.0 * math.sin(ang)}
	}
	plate.circle[8] = plate.circle[0]
	return plate
}

// 40 x 40 CCW square, no holes.
sds_square_plate :: proc() -> [5][2]f64 {
	return {{0, 0}, {40, 0}, {40, 40}, {0, 40}, {0, 0}}
}

// Everything the section assertions need, measured while the sheet is still
// alive, so every `defer` has run before the tracking allocator is inspected.
Sds_Section_Audit :: struct {
	ok:              bool,
	svg_len:         int,
	envelope_ok:     bool,
	evenodd:         bool,
	hatch_pattern:   bool,
	hatch_fill:      bool,
	subpaths:        int,
	closers:         int,
	scale_bar:       bool,
	has_title:       bool,
	has_z_label:     bool,
	has_loop_count:  bool,
	has_verts_count: bool,
	has_dims:        bool,
	has_poison:      bool,
	has_raw_markup:  bool,
	has_escaped:     bool,
}

sds_audit_section :: proc(svg: string, title: string, z_label: string) -> Sds_Section_Audit {
	hatch_buf: [64]u8
	want_hatch_fill := fmt.bprintf(hatch_buf[:], `fill="url(#%s)"`, SECTION_SVG_HATCH_ID)
	audit := Sds_Section_Audit{
		envelope_ok     = sds_svg_envelope_ok(svg),
		evenodd         = strings.contains(svg, `fill-rule="evenodd"`),
		hatch_pattern   = strings.contains(svg, SECTION_SVG_HATCH_ID),
		hatch_fill      = strings.contains(svg, want_hatch_fill),
		scale_bar       = strings.contains(svg, "SCALE BAR"),
		has_title       = len(title) == 0 || strings.contains(svg, title),
		has_z_label     = len(z_label) == 0 || strings.contains(svg, z_label),
		has_loop_count  = strings.contains(svg, " LOOPS"),
		has_verts_count = strings.contains(svg, " VERTS"),
		has_dims        = strings.contains(svg, " mm</text>"),
		has_poison      = sds_has_poison(svg),
		has_raw_markup  = strings.contains(svg, "<script"),
		has_escaped     = strings.contains(svg, "&lt;") && strings.contains(svg, "&amp;"),
	}
	if data, has_path := sds_path_data(svg); has_path {
		audit.subpaths = sds_count_byte(data, 'M')
		audit.closers = sds_count_byte(data, 'Z')
	}
	return audit
}

sds_render_perforated :: proc(alloc: mem.Allocator) -> Sds_Section_Audit {
	plate := sds_perforated_plate()
	loops := [3][][2]f64{plate.outer[:], plate.square[:], plate.circle[:]}
	opts := DEFAULT_SECTION_SVG_OPTIONS
	opts.title = "Perforated Plate"
	opts.z_mm = 12.5

	svg, ok := render_section_svg(loops[:], opts, alloc)
	defer {
		if len(svg) > 0 {
			delete(svg, alloc)
		}
	}
	if !ok {
		return Sds_Section_Audit{ok = false}
	}
	audit := sds_audit_section(svg, "Perforated Plate", "Z = 12.50 mm")
	audit.ok = true
	audit.svg_len = len(svg)
	return audit
}

// ---------------------------------------------------------------------------
// DFM scorecard fixtures
// ---------------------------------------------------------------------------

sds_scorecard_data :: proc() -> DFM_Scorecard_Data {
	return DFM_Scorecard_Data{
		part_name = "Bracket Housing",
		tri_count = 8412,
		watertight = true,
		volume_mm3 = 15320.25,
		thickness_min_mm = 0.75,
		thickness_med_mm = 2.50,
		thickness_p95_mm = 4.75,
		overhang_ratio = 0.42,
		bed_area_mm2 = 980.0,
		processes = [4]DFM_Process_Card{
			{name = "PRINTING", status = .Pass, finding_count = 0, detail = "No printability findings"},
			{name = "MOLDING", status = .Warn, finding_count = 2, detail = "Draft < 1 deg on 2 faces"},
			{name = "CNC", status = .Fail, finding_count = 5, detail = "Pocket depth > 4x tool dia"},
			{name = "SHEET", status = .Pass, finding_count = 1, detail = "Bend relief missing"},
		},
	}
}

Sds_Dfm_Audit :: struct {
	ok:            bool,
	svg_len:       int,
	envelope_ok:   bool,
	names_ok:      bool,
	badges_ok:     bool,
	counts_ok:     bool,
	inks_ok:       bool,
	order_ok:      bool,
	has_tri:       bool,
	has_watertight: bool,
	has_overhang:  bool,
	has_poison:    bool,
	has_raw_markup: bool,
}

sds_audit_scorecard :: proc(svg: string, data: DFM_Scorecard_Data) -> Sds_Dfm_Audit {
	audit := Sds_Dfm_Audit{
		envelope_ok    = sds_svg_envelope_ok(svg),
		names_ok       = true,
		badges_ok      = true,
		counts_ok      = true,
		inks_ok        = true,
		order_ok       = true,
		has_tri        = strings.contains(svg, " TRIANGLES"),
		has_watertight = strings.contains(svg, "WATERTIGHT") || strings.contains(svg, "OPEN MESH"),
		has_overhang   = strings.contains(svg, "OVER 45") || strings.contains(svg, "NO READING"),
		has_poison     = sds_has_poison(svg),
		has_raw_markup = strings.contains(svg, "<script"),
	}
	// Card names must appear in the caller's order (the 2x2 grid order), one
	// after the other in the byte stream.
	previous := -1
	for card in data.processes {
		if len(card.name) == 0 {
			continue
		}
		at := strings.index(svg, card.name)
		if at < 0 {
			audit.names_ok = false
		} else {
			if at <= previous {
				audit.order_ok = false
			}
			previous = at
		}
	}
	for card in data.processes {
		if !strings.contains(svg, dfm_report_status_label(card.status)) {
			audit.badges_ok = false
		}
		if !strings.contains(svg, dfm_report_status_color(card.status)) {
			audit.inks_ok = false
		}
		findings := card.finding_count
		if findings < 0 {
			findings = 0
		}
		unit := "FINDING" if findings == 1 else "FINDINGS"
		count_buf: [32]u8
		label := fmt.bprintf(count_buf[:], "%d %s", findings, unit)
		if !strings.contains(svg, label) {
			audit.counts_ok = false
		}
	}
	return audit
}

sds_render_scorecard :: proc(data: DFM_Scorecard_Data, alloc: mem.Allocator) -> Sds_Dfm_Audit {
	svg, ok := render_dfm_scorecard_svg(data, alloc)
	defer {
		if len(svg) > 0 {
			delete(svg, alloc)
		}
	}
	if !ok {
		return Sds_Dfm_Audit{ok = false}
	}
	audit := sds_audit_scorecard(svg, data)
	audit.ok = true
	audit.svg_len = len(svg)
	return audit
}

// ---------------------------------------------------------------------------
// 1. Section sheet: even-odd holes, hatch ink, dimensions, leak/NaN guard
// ---------------------------------------------------------------------------

@(test)
test_section_svg_perforated_plate_evenodd_and_dims :: proc(t: ^testing.T) {
	tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tracker, context.allocator)
	alloc := mem.tracking_allocator(&tracker)

	audit := sds_render_perforated(alloc)

	// The helper owns every `defer`, so only now is the tracker meaningful.
	leaked := len(tracker.allocation_map)
	bad_frees := len(tracker.bad_free_array)
	mem.tracking_allocator_destroy(&tracker)

	testing.expect_value(t, leaked, 0)
	testing.expect_value(t, bad_frees, 0)

	testing.expect(t, audit.ok, "perforated plate must render")
	testing.expect(t, audit.svg_len > 0, "sheet must not be empty")
	testing.expect(t, audit.envelope_ok, "valid SVG envelope expected")

	// Holes: one hatch pattern, one even-odd fill, three subpaths (outer + 2
	// holes) and three closers.
	testing.expect(t, audit.evenodd, `fill-rule="evenodd" keeps the inner loops hollow`)
	testing.expect(t, audit.hatch_pattern, "ANSI-31 hatch pattern expected")
	testing.expect(t, audit.hatch_fill, "contour must be filled by the hatch pattern")
	testing.expect_value(t, audit.subpaths, 3)
	testing.expect_value(t, audit.closers, 3)

	// Title block, Z height label and readouts.
	testing.expect(t, audit.has_title, "title must be printed")
	testing.expect(t, audit.has_z_label, "Z = 12.50 mm height label expected")
	testing.expect(t, audit.has_loop_count, "loop count readout expected")
	testing.expect(t, audit.has_verts_count, "vertex count readout expected")
	testing.expect(t, audit.has_dims, "millimetre dimension readouts expected")
	testing.expect(t, audit.scale_bar, "scale bar expected on the default sheet")

	// No poisoned numerals, no raw markup escaping the title text node.
	testing.expect(t, !audit.has_poison, "no nan/inf token may reach the sheet")
	testing.expect(t, !audit.has_raw_markup, "no raw markup may reach the sheet")
}

// ---------------------------------------------------------------------------
// 2. Section sheet: XML escaping plus empty/degenerate loop guards
// ---------------------------------------------------------------------------

Sds_Section_Hostile :: struct {
	ok:             bool,
	envelope_ok:    bool,
	escaped:        bool,
	raw_markup:     bool,
	poison:         bool,
	empty_ok:       bool,
	empty_len:      int,
	degenerate_ok:  bool,
	degenerate_len: int,
	one_loop_ok:    bool,
	one_loop_count: bool,
	poison_check:   bool,
}

sds_render_hostile_section :: proc(alloc: mem.Allocator) -> Sds_Section_Hostile {
	audit := Sds_Section_Hostile{}

	// Malicious title: must be escaped in both the header strip and footer cell.
	square := sds_square_plate()
	loops := [1][][2]f64{square[:]}
	opts := DEFAULT_SECTION_SVG_OPTIONS
	opts.title = `<script>&"x"</script>`
	opts.z_mm = 3.25

	svg, ok := render_section_svg(loops[:], opts, alloc)
	audit.ok = ok
	if ok {
		audit.envelope_ok = sds_svg_envelope_ok(svg)
		audit.escaped = strings.contains(svg, "&lt;script&gt;&amp;&quot;x&quot;&lt;/script&gt;")
		audit.raw_markup = strings.contains(svg, "<script")
		audit.poison = sds_has_poison(svg)
	}
	if len(svg) > 0 {
		delete(svg, alloc)
	}

	// No loops at all.
	empty_svg, empty_ok := render_section_svg(nil, DEFAULT_SECTION_SVG_OPTIONS, alloc)
	audit.empty_ok = empty_ok
	audit.empty_len = len(empty_svg)
	if len(empty_svg) > 0 {
		delete(empty_svg, alloc)
	}

	// Every loop below the 3-vertex minimum, plus a collinear (region-free) one:
	// nothing can be bounded or hatched, so the sheet is refused.
	two_point := [2][2]f64{{0, 0}, {10, 0}}
	collinear := [3][2]f64{{0, 0}, {5, 0}, {10, 0}}
	degen := [2][][2]f64{two_point[:], collinear[:]}
	degen_svg, degen_ok := render_section_svg(degen[:], DEFAULT_SECTION_SVG_OPTIONS, alloc)
	audit.degenerate_ok = degen_ok
	audit.degenerate_len = len(degen_svg)
	if len(degen_svg) > 0 {
		delete(degen_svg, alloc)
	}

	// Degenerate loops mixed into a valid slice are skipped, never rejected.
	single := [1][2]f64{{5, 5}}
	mixed := [3][][2]f64{square[:], single[:], two_point[:]}
	mixed_svg, mixed_ok := render_section_svg(mixed[:], DEFAULT_SECTION_SVG_OPTIONS, alloc)
	audit.one_loop_ok = mixed_ok
	audit.one_loop_count = mixed_ok && strings.contains(mixed_svg, "1 LOOPS")
	audit.poison_check = mixed_ok && !sds_has_poison(mixed_svg)
	if len(mixed_svg) > 0 {
		delete(mixed_svg, alloc)
	}

	return audit
}

@(test)
test_section_svg_xml_escaping_and_empty_loops :: proc(t: ^testing.T) {
	tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tracker, context.allocator)
	alloc := mem.tracking_allocator(&tracker)

	audit := sds_render_hostile_section(alloc)

	leaked := len(tracker.allocation_map)
	bad_frees := len(tracker.bad_free_array)
	mem.tracking_allocator_destroy(&tracker)

	testing.expect_value(t, leaked, 0)
	testing.expect_value(t, bad_frees, 0)

	testing.expect(t, audit.ok, "malicious title must not abort rendering")
	testing.expect(t, audit.envelope_ok, "escaping must not break the SVG envelope")
	testing.expect(t, audit.escaped, "all five metacharacters must be escaped in the title")
	testing.expect(t, !audit.raw_markup, "raw <script> must never reach the sheet")
	testing.expect(t, !audit.poison, "no nan/inf token may reach the sheet")

	// Empty and fully degenerate inputs are refused, with no allocated string.
	testing.expect(t, !audit.empty_ok, "empty loop slice must be refused")
	testing.expect_value(t, audit.empty_len, 0)
	testing.expect(t, !audit.degenerate_ok, "only region-free loops must be refused")
	testing.expect_value(t, audit.degenerate_len, 0)

	// A valid loop survives alongside the degenerate ones.
	testing.expect(t, audit.one_loop_ok, "degenerate loops must be skipped, not fatal")
	testing.expect(t, audit.one_loop_count, "only the valid loop must be counted")
	testing.expect(t, audit.poison_check, "mixed slice must stay free of nan/inf")
}

// ---------------------------------------------------------------------------
// 3. DFM scorecard: four processes, exact badges and finding counts
// ---------------------------------------------------------------------------

@(test)
test_dfm_scorecard_svg_four_processes_and_counts :: proc(t: ^testing.T) {
	tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tracker, context.allocator)
	alloc := mem.tracking_allocator(&tracker)

	data := sds_scorecard_data()
	audit := sds_render_scorecard(data, alloc)

	leaked := len(tracker.allocation_map)
	bad_frees := len(tracker.bad_free_array)
	mem.tracking_allocator_destroy(&tracker)

	testing.expect_value(t, leaked, 0)
	testing.expect_value(t, bad_frees, 0)

	testing.expect(t, audit.ok, "scorecard must render")
	testing.expect(t, audit.svg_len > 0, "sheet must not be empty")
	testing.expect(t, audit.envelope_ok, "valid SVG envelope expected")
	testing.expect(t, audit.names_ok, "PRINTING/MOLDING/CNC/SHEET cards expected")
	testing.expect(t, audit.order_ok, "cards must keep the 2x2 grid order")
	testing.expect(t, audit.badges_ok, "PASS/WARN/FAIL badges expected")
	testing.expect(t, audit.inks_ok, "verdict inks must match the status colours")
	testing.expect(t, audit.counts_ok, "0/2/5 FINDINGS plus the singular 1 FINDING must print")
	testing.expect(t, audit.has_tri, "triangle count readout expected")
	testing.expect(t, audit.has_watertight, "watertight flag expected")
	testing.expect(t, audit.has_overhang, "overhang meter expected")
	testing.expect(t, !audit.has_poison, "no nan/inf token may reach the sheet")
	testing.expect(t, !audit.has_raw_markup, "no raw markup may reach the sheet")
}

// ---------------------------------------------------------------------------
// 4. DFM scorecard: XML escaping and an empty/zero-triangle fixture
// ---------------------------------------------------------------------------

Sds_Dfm_Hostile :: struct {
	ok:          bool,
	envelope_ok: bool,
	escaped:     bool,
	raw_markup:  bool,
	poison:      bool,
	fallback:    bool,
	zero_tri:    bool,
	no_reading:  bool,
	names_ok:    bool,
	badges_ok:   bool,
	counts_ok:   bool,
	open_mesh:   bool,
}

sds_render_hostile_scorecard :: proc(alloc: mem.Allocator) -> Sds_Dfm_Hostile {
	audit := Sds_Dfm_Hostile{}
	hostile := DFM_Scorecard_Data{
		part_name   = `<>&"parts"`,
		tri_count   = 0,
		watertight  = false,
		volume_mm3  = 0,
		thickness_min_mm = 0,
		thickness_med_mm = 0,
		thickness_p95_mm = 0,
		overhang_ratio   = math.nan_f64(),
		bed_area_mm2     = 0,
		processes = [4]DFM_Process_Card{
			{name = `A<&>"`, status = .Pass, finding_count = 0, detail = ""},
			{name = "", status = .Warn, finding_count = 0, detail = ""},
			{name = "", status = .Fail, finding_count = 0, detail = ""},
			{name = "", status = .Pass, finding_count = -4, detail = ""},
		},
	}

	svg, ok := render_dfm_scorecard_svg(hostile, alloc)
	audit.ok = ok
	if ok {
		audit.envelope_ok = sds_svg_envelope_ok(svg)
		audit.escaped = strings.contains(svg, "&lt;&gt;&amp;&quot;parts&quot;")
		audit.raw_markup = strings.contains(svg, "<>&") || strings.contains(svg, "<script")
		audit.poison = sds_has_poison(svg)
		audit.fallback = strings.contains(svg, "PROCESS")
		audit.zero_tri = strings.contains(svg, "0 TRIANGLES")
		audit.no_reading = strings.contains(svg, "NO READING")
		audit.open_mesh = strings.contains(svg, "OPEN MESH")
		audit.names_ok = strings.contains(svg, "A&lt;&amp;&gt;&quot;")
		audit.badges_ok = strings.contains(svg, dfm_report_status_label(.Pass)) &&
			strings.contains(svg, dfm_report_status_label(.Warn)) &&
			strings.contains(svg, dfm_report_status_label(.Fail))
		audit.counts_ok = strings.contains(svg, "0 FINDINGS") &&
			strings.contains(svg, "NO FINDINGS RECORDED")
	}
	if len(svg) > 0 {
		delete(svg, alloc)
	}
	return audit
}

@(test)
test_dfm_scorecard_svg_xml_escaping_and_empty :: proc(t: ^testing.T) {
	tracker: mem.Tracking_Allocator
	mem.tracking_allocator_init(&tracker, context.allocator)
	alloc := mem.tracking_allocator(&tracker)

	audit := sds_render_hostile_scorecard(alloc)

	leaked := len(tracker.allocation_map)
	bad_frees := len(tracker.bad_free_array)
	mem.tracking_allocator_destroy(&tracker)

	testing.expect_value(t, leaked, 0)
	testing.expect_value(t, bad_frees, 0)

	testing.expect(t, audit.ok, "hostile part name must not abort rendering")
	testing.expect(t, audit.envelope_ok, "escaping must not break the SVG envelope")
	testing.expect(t, audit.escaped, "all metacharacters must be escaped in the part name")
	testing.expect(t, !audit.raw_markup, "raw metacharacters must never reach the sheet")
	testing.expect(t, !audit.poison, "no nan/inf token may reach the sheet")
	testing.expect(t, audit.names_ok, "process name metacharacters must be escaped")
	testing.expect(t, audit.fallback, "empty process name must fall back to PROCESS")
	testing.expect(t, audit.zero_tri, "zero triangle count must print")
	testing.expect(t, audit.open_mesh, "non-watertight flag must print as OPEN MESH")
	testing.expect(t, audit.no_reading, "NaN overhang must report NO READING, not a fake 0.0%")
	testing.expect(t, audit.badges_ok, "all three verdict badges expected")
	testing.expect(t, audit.counts_ok, "zero findings must print with the default detail")
}
