package step_brep

import "core:math"
import "core:os"
import "core:testing"
import p21 "hwcad:step_p21"

// Role: Differential tests for the semantic STEP AP242 GD&T / PMI extractor (pmi.odin).
// Wiring: Exercises the real NIST PMI AP242 corpus when present plus a synthetic minimal snippet.

@(test)
test_extract_pmi_summary_real_nist_ap242 :: proc(t: ^testing.T) {
	candidates := [?]string{
		"references/corpus/nist-pmi/NIST-PMI-STEP-Files/nist_ctc_05_asme1_ap242-e1.stp",
		"../references/corpus/nist-pmi/NIST-PMI-STEP-Files/nist_ctc_05_asme1_ap242-e1.stp",
	}
	path := ""
	for p in candidates {
		if os.exists(p) {
			path = p
			break
		}
	}
	if len(path) == 0 {
		// Corpus not cloned in this checkout (references/ is gitignored): skip gracefully.
		return
	}

	data, r_err := os.read_entire_file_from_path(path, context.allocator)
	testing.expect_value(t, r_err, nil)
	if r_err != nil {
		return
	}
	defer delete(data)

	f: p21.File
	perr := p21.parse(data, &f)
	testing.expect_value(t, perr.message, "")
	defer p21.file_destroy(&f)
	if len(perr.message) != 0 {
		return
	}

	scale := detect_length_scale_mm(&f)
	ps := extract_pmi_summary(&f, scale, context.allocator)
	defer pmi_summary_destroy(&ps)

	testing.expect(t, len(ps.entries) > 0, "expected PMI entries in NIST AP242 PMI fixture")
	testing.expect(t, ps.gdt_count > 0 || ps.dim_count > 0, "expected GD&T or dimensional PMI")
	testing.expect(t, ps.datum_count > 0, "expected DATUM/DATUM_FEATURE entries")
	testing.expect(t, ps.tightest_mm >= 0 && ps.tightest_mm < 1e6, "tightest_mm must be finite and non-negative")
	testing.expect(t, ps.tightest_mm > 0, "expected at least one resolved positive tolerance magnitude")

	// The fixture carries circular runout, perpendicularity, straightness, roundness, concentricity,
	// total runout, diameter dimensions, and datums A..D.
	saw_gdt := false
	saw_dim := false
	saw_named_datum := false
	for e in ps.entries {
		testing.expect(t, e.has_value == (e.value_mm != 0), "has_value must agree with value_mm")
		testing.expect(t, e.value_mm >= 0, "extracted magnitudes must be non-negative")
		#partial switch e.kind {
		case .Runout_Circular, .Perpendicularity, .Straightness, .Circularity:
			saw_gdt = true
		case .Dimensional_Size:
			saw_dim = true
		case .Datum:
			if len(e.name) > 0 {
				saw_named_datum = true
			}
		}
	}
	testing.expect(t, saw_gdt, "expected geometric tolerance entries")
	testing.expect(t, saw_dim, "expected DIMENSIONAL_SIZE entries")
	testing.expect(t, saw_named_datum, "expected a named DATUM entry borrowing the source buffer")

	testing.expect(t, ps.gdt_count+ps.dim_count+ps.datum_count <= len(ps.entries), "counts must not exceed entries")
}

@(test)
test_extract_pmi_summary_synthetic_ap242 :: proc(t: ^testing.T) {
	// Minimal AP242 snippet: one FLATNESS_TOLERANCE whose magnitude is a standalone
	// LENGTH_MEASURE_WITH_UNIT, one STRAIGHTNESS_TOLERANCE whose magnitude lives in a complex
	// LENGTH_MEASURE_WITH_UNIT part, and one DATUM_FEATURE.
	src := `ISO-10303-21;
HEADER;
FILE_DESCRIPTION((''),'2;1');
FILE_NAME('synthetic_pmi_ap242.stp','',(''),(''),'','','');
FILE_SCHEMA(('AP242_MANAGED_MODEL_BASED_3D_ENGINEERING_MIM_LF'));
ENDSEC;
DATA;
#1=FLATNESS_TOLERANCE('','flatness tolerance',#10,#30);
#2=STRAIGHTNESS_TOLERANCE('','straightness tolerance',#11,#30);
#3=DATUM_FEATURE('','',#30,.T.);
#10=LENGTH_MEASURE_WITH_UNIT(LENGTH_MEASURE(0.05),#40);
#11=(LENGTH_MEASURE_WITH_UNIT()MEASURE_REPRESENTATION_ITEM()MEASURE_WITH_UNIT(LENGTH_MEASURE(0.02),#40)REPRESENTATION_ITEM('zone width'));
#30=SHAPE_ASPECT('','',#50,.T.);
#40=(LENGTH_UNIT()NAMED_UNIT(*)SI_UNIT(.MILLI.,.METRE.));
#50=SHAPE_REPRESENTATION('',(),#60);
#60=GEOMETRIC_REPRESENTATION_CONTEXT(3);
ENDSEC;
END-ISO-10303-21;
`
	f: p21.File
	perr := p21.parse(transmute([]byte)src, &f)
	testing.expect_value(t, perr.message, "")
	defer p21.file_destroy(&f)
	if len(perr.message) != 0 {
		return
	}

	ps := extract_pmi_summary(&f, 1.0, context.allocator)
	defer pmi_summary_destroy(&ps)

	testing.expect_value(t, len(ps.entries), 3)
	testing.expect_value(t, ps.gdt_count, 2)
	testing.expect_value(t, ps.dim_count, 0)
	testing.expect_value(t, ps.datum_count, 1)

	flat_value: f64 = -1
	flat_has := false
	straight_value: f64 = -1
	straight_has := false
	datum_name := ""
	for e in ps.entries {
		#partial switch e.kind {
		case .Flatness:
			testing.expect_value(t, e.entity_id, u32(1))
			testing.expect_value(t, e.name, "flatness tolerance")
			flat_value = e.value_mm
			flat_has = e.has_value
		case .Straightness:
			testing.expect_value(t, e.entity_id, u32(2))
			straight_value = e.value_mm
			straight_has = e.has_value
		case .Datum:
			datum_name = e.name
		}
	}

	testing.expect(t, flat_has, "FLATNESS_TOLERANCE magnitude must resolve")
	testing.expect(t, abs(flat_value - 0.05) < 1e-12, "FLATNESS_TOLERANCE value_mm must be 0.05 mm")

	testing.expect(t, straight_has, "complex LENGTH_MEASURE_WITH_UNIT magnitude must resolve")
	testing.expect(t, abs(straight_value - 0.02) < 1e-12, "STRAIGHTNESS_TOLERANCE value_mm must be 0.02 mm")

	testing.expect(t, abs(ps.tightest_mm - 0.02) < 1e-12, "tightest_mm must be the smallest positive tolerance")

	// DATUM_FEATURE carries no identification string, so the borrowed name stays empty.
	testing.expect_value(t, datum_name, "")

	// Scaling is applied uniformly: a 25.4 unit scale reports the same magnitudes in mm.
	ps_mm := extract_pmi_summary(&f, 25.4, context.allocator)
	defer pmi_summary_destroy(&ps_mm)
	testing.expect(t, abs(ps_mm.tightest_mm - 0.02 * 25.4) < 1e-9, "scale_mm must scale magnitudes")

	// Destroy clears the owned slice so nothing leaks back to context.allocator.
	pmi_summary_destroy(&ps)
	testing.expect(t, len(ps.entries) == 0, "pmi_summary_destroy must release entries")
}

// Parses one synthetic Part-21 snippet into `f`. Returns false when the snippet is malformed so the
// caller can bail out instead of asserting against a half-built file.
@(private = "file")
pmi_test_parse :: proc(t: ^testing.T, src: string, f: ^p21.File) -> bool {
	perr := p21.parse(transmute([]byte)src, f)
	testing.expect_value(t, perr.message, "")
	return len(perr.message) == 0
}

@(private = "file")
pmi_test_entry :: proc(ps: ^PMI_Summary, id: u32) -> (entry: PMI_Entry, found: bool) {
	for e in ps.entries {
		if e.entity_id == id {
			return e, true
		}
	}
	return {}, false
}

@(test)
test_extract_pmi_summary_rejects_non_length_measures :: proc(t: ^testing.T) {
	// Only typed LENGTH_MEASURE(...) / POSITIVE_LENGTH_MEASURE(...) values and refs to
	// length-measure entities may become millimeter magnitudes: plane-angle measures, count
	// measures, and bare scalars sitting in tolerance argument positions must be ignored.
	src := `ISO-10303-21;
HEADER;
FILE_DESCRIPTION((''),'2;1');
FILE_NAME('synthetic_pmi_units.stp','',(''),(''),'','','');
FILE_SCHEMA(('AP242_MANAGED_MODEL_BASED_3D_ENGINEERING_MIM_LF'));
ENDSEC;
DATA;
#1=FLATNESS_TOLERANCE('','angle tolerance',#10,#30);
#2=POSITION_TOLERANCE('','count tolerance',#11,#30);
#3=CYLINDRICITY_TOLERANCE('','length tolerance',#12,#30);
#4=PERPENDICULARITY_TOLERANCE('','typed length tolerance',#13,#30);
#5=SURFACE_PROFILE_TOLERANCE('','bare scalar tolerance',#30,1);
#6=STRAIGHTNESS_TOLERANCE('','bare real tolerance',#30,0.05);
#10=MEASURE_WITH_UNIT(PLANE_ANGLE_MEASURE(0.5236),#41);
#11=MEASURE_WITH_UNIT(COUNT_MEASURE(3),#42);
#12=LENGTH_MEASURE_WITH_UNIT(LENGTH_MEASURE(0.0025),#40);
#13=MEASURE_WITH_UNIT(POSITIVE_LENGTH_MEASURE(0.04),#40);
#30=SHAPE_ASPECT('','',#50,.T.);
#40=(LENGTH_UNIT()NAMED_UNIT(*)SI_UNIT(.MILLI.,.METRE.));
#41=(NAMED_UNIT(*)PLANE_ANGLE_UNIT()SI_UNIT($,.RADIAN.));
#42=NAMED_UNIT(*);
#50=SHAPE_REPRESENTATION('',(),#60);
#60=GEOMETRIC_REPRESENTATION_CONTEXT(3);
ENDSEC;
END-ISO-10303-21;
`
	f: p21.File
	if !pmi_test_parse(t, src, &f) {
		return
	}
	defer p21.file_destroy(&f)

	ps := extract_pmi_summary(&f, 1.0, context.allocator)
	defer pmi_summary_destroy(&ps)

	testing.expect_value(t, len(ps.entries), 6)
	testing.expect_value(t, ps.gdt_count, 6)
	testing.expect_value(t, ps.dim_count, 0)
	testing.expect_value(t, ps.datum_count, 0)

	// PLANE_ANGLE_MEASURE(0.5236) must never be treated as 0.5236 mm.
	angle, angle_found := pmi_test_entry(&ps, 1)
	testing.expect(t, angle_found, "expected the angle tolerance entry")
	testing.expect(t, !angle.has_value, "PLANE_ANGLE_MEASURE magnitude must not become a length")
	testing.expect_value(t, angle.value_mm, 0)

	// COUNT_MEASURE(3) must never be treated as 3 mm.
	count, count_found := pmi_test_entry(&ps, 2)
	testing.expect(t, count_found, "expected the count tolerance entry")
	testing.expect(t, !count.has_value, "COUNT_MEASURE magnitude must not become a length")

	// Bare int/real arguments elsewhere in the tolerance argument list are not lengths either.
	bare_int, bare_int_found := pmi_test_entry(&ps, 5)
	testing.expect(t, bare_int_found, "expected the bare scalar tolerance entry")
	testing.expect(t, !bare_int.has_value, "bare Int in a tolerance argument list must be ignored")

	bare_real, bare_real_found := pmi_test_entry(&ps, 6)
	testing.expect(t, bare_real_found, "expected the bare real tolerance entry")
	testing.expect(t, !bare_real.has_value, "bare Real in a tolerance argument list must be ignored")

	// A strict length-measure-with-unit still resolves, and generic MEASURE_WITH_UNIT resolves
	// through a typed POSITIVE_LENGTH_MEASURE wrapper.
	length, length_found := pmi_test_entry(&ps, 3)
	testing.expect(t, length_found, "expected the length tolerance entry")
	testing.expect(t, length.has_value, "LENGTH_MEASURE within LENGTH_MEASURE_WITH_UNIT must resolve")
	testing.expect(t, abs(length.value_mm - 0.0025) < 1e-12, "length tolerance must be 0.0025 mm")

	typed, typed_found := pmi_test_entry(&ps, 4)
	testing.expect(t, typed_found, "expected the typed length tolerance entry")
	testing.expect(t, typed.has_value, "POSITIVE_LENGTH_MEASURE within MEASURE_WITH_UNIT must resolve")
	testing.expect(t, abs(typed.value_mm - 0.04) < 1e-12, "typed length tolerance must be 0.04 mm")

	testing.expect(t, abs(ps.tightest_mm - 0.0025) < 1e-12, "tightest_mm must come from resolved lengths only")
}

@(test)
test_extract_pmi_summary_inch_scale_length_measure :: proc(t: ^testing.T) {
	// A 0.001 inch tolerance with a 25.4 mm-per-unit scale must report 0.0254 mm.
	src := `ISO-10303-21;
HEADER;
FILE_DESCRIPTION((''),'2;1');
FILE_NAME('synthetic_pmi_inch.stp','',(''),(''),'','','');
FILE_SCHEMA(('AP242_MANAGED_MODEL_BASED_3D_ENGINEERING_MIM_LF'));
ENDSEC;
DATA;
#1=FLATNESS_TOLERANCE('','inch tolerance',#10,#30);
#10=LENGTH_MEASURE_WITH_UNIT(LENGTH_MEASURE(0.001),#40);
#30=SHAPE_ASPECT('','',#50,.T.);
#40=(LENGTH_UNIT()NAMED_UNIT(*)SI_UNIT($,.METRE.)CONVERSION_BASED_UNIT('INCH',#41));
#41=LENGTH_MEASURE_WITH_UNIT(LENGTH_MEASURE(25.4),#42);
#42=(LENGTH_UNIT()NAMED_UNIT(*)SI_UNIT(.MILLI.,.METRE.));
#50=SHAPE_REPRESENTATION('',(),#60);
#60=GEOMETRIC_REPRESENTATION_CONTEXT(3);
ENDSEC;
END-ISO-10303-21;
`
	f: p21.File
	if !pmi_test_parse(t, src, &f) {
		return
	}
	defer p21.file_destroy(&f)

	inch_scale := 25.4
	ps := extract_pmi_summary(&f, inch_scale, context.allocator)
	defer pmi_summary_destroy(&ps)

	testing.expect_value(t, len(ps.entries), 1)
	entry, found := pmi_test_entry(&ps, 1)
	testing.expect(t, found, "expected the inch tolerance entry")
	testing.expect(t, entry.has_value, "inch LENGTH_MEASURE must resolve")
	testing.expect(t, abs(entry.value_mm - 0.001 * inch_scale) < 1e-12, "0.001 in must scale to 0.0254 mm")
	testing.expect(t, abs(ps.tightest_mm - 0.0254) < 1e-12, "tightest_mm must be 0.0254 mm")
}

@(test)
test_extract_pmi_summary_rejects_invalid_scale_and_non_finite :: proc(t: ^testing.T) {
	// A 1E308 magnitude scaled by 1E300 overflows to +Inf: it must never be stored in an entry or
	// in tightest_mm.
	src := `ISO-10303-21;
HEADER;
FILE_DESCRIPTION((''),'2;1');
FILE_NAME('synthetic_pmi_nonfinite.stp','',(''),(''),'','','');
FILE_SCHEMA(('AP242_MANAGED_MODEL_BASED_3D_ENGINEERING_MIM_LF'));
ENDSEC;
DATA;
#1=FLATNESS_TOLERANCE('','overflow tolerance',#10,#30);
#10=LENGTH_MEASURE_WITH_UNIT(LENGTH_MEASURE(1.E308),#40);
#30=SHAPE_ASPECT('','',#50,.T.);
#40=(LENGTH_UNIT()NAMED_UNIT(*)SI_UNIT(.MILLI.,.METRE.));
#50=SHAPE_REPRESENTATION('',(),#60);
#60=GEOMETRIC_REPRESENTATION_CONTEXT(3);
ENDSEC;
END-ISO-10303-21;
`
	f: p21.File
	if !pmi_test_parse(t, src, &f) {
		return
	}
	defer p21.file_destroy(&f)

	zero: f64 = 0
	one: f64 = 1
	overflow_scale: f64 = 1e300

	ps := extract_pmi_summary(&f, overflow_scale, context.allocator)
	defer pmi_summary_destroy(&ps)

	testing.expect_value(t, len(ps.entries), 1)
	for e in ps.entries {
		testing.expect(t, !math.is_nan(e.value_mm) && !math.is_inf(e.value_mm, 0), "value_mm must stay finite")
	}
	entry, found := pmi_test_entry(&ps, 1)
	testing.expect(t, found, "expected the overflow tolerance entry")
	testing.expect(t, !entry.has_value, "an overflowing magnitude must be rejected, not stored as +Inf")
	testing.expect_value(t, entry.value_mm, 0)
	testing.expect_value(t, ps.tightest_mm, 0)

	// Scale factors that are not strictly positive and finite yield an empty summary.
	bad_scales := [5]f64{0, -1, -25.4, math.nan_f64(), one / zero}
	for bad in bad_scales {
		rejected := extract_pmi_summary(&f, bad, context.allocator)
		testing.expect_value(t, len(rejected.entries), 0)
		testing.expect_value(t, rejected.tightest_mm, 0)
		pmi_summary_destroy(&rejected)
	}
}
