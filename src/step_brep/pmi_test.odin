package step_brep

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
