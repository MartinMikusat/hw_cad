package brep

import "core:fmt"
import "core:math"
import "core:os"
import "core:slice"
import "core:strings"
import "core:testing"
import ir "hwcad:ir"
import "hwcad:mesh"
import p21 "hwcad:step_p21"

// Role: Multi-fixture differential parity suite for the real-world NX/Arris corpus.
// Wiring: Native STEP P21 parser (hwcad:step_p21) + face-loop tessellator (tessellate_step_file)
//         + mesh.compute_mass_properties / mesh.mesh_analyze_topology + blend.odin blended solids,
//         checked against references/corpus/arris NX `expected.json` oracles and the acid-1 fixtures.
//
// Oracle constants below are transcribed verbatim from
//   references/corpus/arris/tests/fixtures/blend/box-all-edges-fillet/expected.json
// so the assertions stay meaningful when the gitignored corpus is not checked out.

// 2 x 2 x 2 box with all 12 edges filleted at r = 0.2, unit density, OCCT 8.0.1.0.0 oracle.
ARRIS_BOX_ALL_EDGES_FILLET_VOLUME :: 7.80469611112753
ARRIS_BOX_ALL_EDGES_FILLET_AREA :: 21.89451271946677
ARRIS_BOX_ALL_EDGES_FILLET_INERTIA_DIAG :: 5.056392628321113

// Relative error of `got` against `want`, safe for a zero `want`.
arris_parity_rel_err :: proc(got, want: f64) -> f64 {
	if math.abs(want) <= 1e-12 {
		return math.abs(got)
	}
	return math.abs(got/want - 1.0)
}

// Case-insensitive `.step` / `.stp` suffix test used by the operand sweep.
arris_parity_has_step_ext :: proc(name: string) -> bool {
	n := len(name)
	if n >= 5 {
		c := [5]u8{name[n - 5], name[n - 4], name[n - 3], name[n - 2], name[n - 1]}
		for &b in c {
			if b >= 'A' && b <= 'Z' { b += 32 }
		}
		if string(c[:]) == ".step" { return true }
	}
	if n >= 4 {
		c := [4]u8{name[n - 4], name[n - 3], name[n - 2], name[n - 1]}
		for &b in c {
			if b >= 'A' && b <= 'Z' { b += 32 }
		}
		if string(c[:]) == ".stp" { return true }
	}
	return false
}

// Highest-effort path to a corpus file: prefer the worktree copy, fall back to the main checkout.
// Returns "" when neither exists, so callers can skip gracefully on a corpus-less machine.
// The result is heap-allocated on purpose: tessellate_step_file keeps calling
// free_all(context.temp_allocator) per face, so corpus paths must never live in temp storage.
arris_parity_resolve :: proc(rel: string) -> string {
	candidates := [2]string{
		strings.concatenate({"references/corpus/", rel}, context.allocator),
		strings.concatenate({"/Users/martin/projects/hw_cad/references/corpus/", rel}, context.allocator),
	}
	found := ""
	for c in candidates {
		if found == "" && os.exists(c) {
			found = c
		} else {
			delete(c)
		}
	}
	return found
}

// 1. Operand STEP of the `bicubic-top-box-edge-fillet` fixture: one bicubic B-spline top face
//    lofted over five planar walls, i.e. the hardest realistic mixed analytic/NURBS operand body
//    in the corpus (NX writes it, OCCT round-trips it).
@(test)
test_arris_bicubic_top_box_step_tess_parity :: proc(t: ^testing.T) {
	defer free_all(context.temp_allocator)
	path := arris_parity_resolve("arris/tests/fixtures/blend/bicubic-top-box-edge-fillet/bicubic-top-box.step")
	if path == "" {
		fmt.println("arris parity: skipping bicubic-top-box operand (corpus not checked out)")
		return
	}
	defer delete(path)

	f: p21.File
	data, ok_load := load_p21_for_test(t, path, &f)
	if !ok_load { return }
	defer delete(data)
	defer p21.file_destroy(&f)

	// stats.faces_* split: 5 planes (4 walls + floor) and 1 B_SPLINE_SURFACE_WITH_KNOTS top.
	m, stats, ok_mesh := tessellate_step_file(&f, 16)
	defer mesh.mesh_destroy(&m)
	testing.expect(t, ok_mesh, "bicubic-top-box must tessellate")
	testing.expect_value(t, stats.faces_total, 6)
	testing.expect_value(t, stats.faces_skipped, 0)
	testing.expect_value(t, stats.faces_plane, 5)
	testing.expect_value(t, stats.faces_bspline, 1)
	testing.expect_value(t, stats.faces_cyl + stats.faces_cone + stats.faces_sphere + stats.faces_torus, 0)

	testing.expect(t, m.tri_count > 0, "bicubic-top-box must produce triangles")
	testing.expect(t, m.volume_mm3 > 0, "bicubic-top-box must have positive volume")

	// The operand occupies x in [0, 10], y in [0, 6], z in [0, ~4.2] (the top bulges above z = 3).
	testing.expect(t, math.abs(m.bounds_min[0]) < 1e-3)
	testing.expect(t, math.abs(m.bounds_min[1]) < 1e-3)
	testing.expect(t, math.abs(m.bounds_min[2]) < 1e-3)
	testing.expectf(t, math.abs((m.bounds_max[0] - m.bounds_min[0]) - 10.0) < 1e-3, "x extent %.6f", m.bounds_max[0] - m.bounds_min[0])
	testing.expectf(t, math.abs((m.bounds_max[1] - m.bounds_min[1]) - 6.0) < 1e-3, "y extent %.6f", m.bounds_max[1] - m.bounds_min[1])
	testing.expectf(t, m.bounds_max[2] > 3.0 && m.bounds_max[2] < 4.3, "top of the B-spline face at %.6f", m.bounds_max[2])
}

// 2. Sweep every real operand STEP under the blend fixtures: each one must parse cleanly and
//    tessellate with zero (or, across the whole batch, at most 2% of) skipped faces.
@(test)
test_arris_operand_step_sweep_clean :: proc(t: ^testing.T) {
	defer free_all(context.temp_allocator)
	MAX_FILES :: 12
	root := arris_parity_resolve("arris/tests/fixtures/blend")
	if root == "" {
		fmt.println("arris parity: skipping blend operand sweep (corpus not checked out)")
		return
	}
	defer delete(root)

	files := make([dynamic]string, context.allocator)
	defer delete(files)
	w := os.walker_create_path(root)
	defer os.walker_destroy(&w)
	for fi in os.walker_walk(&w) {
		if fi.type != .Regular || !arris_parity_has_step_ext(fi.name) { continue }
		append(&files, strings.clone(fi.fullpath, context.allocator))
		if len(files) >= MAX_FILES { break }
	}
	if len(files) == 0 {
		fmt.printfln("arris parity: no operand STEP files under %s", root)
		return
	}
	slice.sort(files[:])

	total_faces := 0
	total_skipped := 0
	parsed := 0
	clean := 0
	for path in files {
		f: p21.File
		data, ok_load := load_p21_for_test(t, path, &f)
		if !ok_load {
			delete(path)
			continue
		}
		parsed += 1

		m, stats, ok_mesh := tessellate_step_file(&f, 8)
		testing.expectf(t, ok_mesh, "%s must tessellate into triangles", path)
		testing.expectf(t, stats.faces_total > 0, "%s must expose ADVANCED_FACEs", path)
		testing.expectf(t, m.tri_count > 0, "%s must produce at least one triangle", path)
		if stats.faces_skipped > 0 {
			fmt.printfln("arris parity: %s skipped %d/%d faces", path, stats.faces_skipped, stats.faces_total)
		} else {
			clean += 1
		}
		total_faces += stats.faces_total
		total_skipped += stats.faces_skipped

		mesh.mesh_destroy(&m)
		p21.file_destroy(&f)
		delete(data)
		delete(path)
	}

	testing.expectf(t, parsed == len(files), "%d/%d operand files parsed", parsed, len(files))
	testing.expect(t, total_faces > 0, "operand sweep must see faces")
	skipped_frac := 1.0
	if total_faces > 0 {
		skipped_frac = f64(total_skipped)/f64(total_faces)
	}
	testing.expectf(t, skipped_frac <= 0.02,
		"batch face tessellation rate %.4f%% (%d skipped of %d)", 100.0*(1.0 - skipped_frac), total_skipped, total_faces)
	testing.expectf(t, f64(clean) >= f64(parsed)*0.8,
		"only %d of %d operand files tessellated every face", clean, parsed)
}

// 3. `box-all-edges-fillet` inertia parity: our explicit blended mesh against the OCCT oracle
//    volume / area / centroid / unit-density inertia tensor.
@(test)
test_arris_box_all_edges_fillet_inertia_parity :: proc(t: ^testing.T) {
	defer free_all(context.temp_allocator)
	m := box_all_edges_fillet_mesh(2, 2, 2, 0.2, {0, 0, 0}, 24)
	defer mesh.mesh_destroy(&m)

	testing.expect(t, m.watertight, "box-all-edges-fillet mesh must be watertight")
	testing.expect(t, m.tri_count > 0)
	mp := mesh.compute_mass_properties(&m)
	testing.expect(t, mp.valid, "mass properties must be valid")

	testing.expectf(t, arris_parity_rel_err(mp.volume_mm3, ARRIS_BOX_ALL_EDGES_FILLET_VOLUME) < 5e-3,
		"volume %.9f vs oracle %.9f", mp.volume_mm3, ARRIS_BOX_ALL_EDGES_FILLET_VOLUME)
	testing.expectf(t, arris_parity_rel_err(mp.surface_area_mm2, ARRIS_BOX_ALL_EDGES_FILLET_AREA) < 5e-3,
		"area %.9f vs oracle %.9f", mp.surface_area_mm2, ARRIS_BOX_ALL_EDGES_FILLET_AREA)
	for v in mp.centroid_mm {
		testing.expectf(t, math.abs(v - 1.0) < 1e-3, "centroid component %.9f", v)
	}

	// Symmetric part must match OCCT's diagonal to 1%, and the tensor must stay diagonal.
	for axis in 0 ..< 3 {
		d := mp.inertia_com[axis][axis]
		testing.expectf(t, arris_parity_rel_err(d, ARRIS_BOX_ALL_EDGES_FILLET_INERTIA_DIAG) < 1e-2,
			"I[%d][%d] = %.9f vs oracle %.9f", axis, axis, d, ARRIS_BOX_ALL_EDGES_FILLET_INERTIA_DIAG)
	}
	for i in 0 ..< 3 {
		for j in 0 ..< 3 {
			if i == j { continue }
			testing.expectf(t, math.abs(mp.inertia_com[i][j]) < 1e-2,
				"off-diagonal I[%d][%d] = %.9f must vanish", i, j, mp.inertia_com[i][j])
		}
	}
}

// 4. `make_box_all_edges_chamfer_mesh` against the closed-form blended-solid mass properties:
//    planar chamfers mean the triangulation is exact, so only f32 rounding may show up.
@(test)
test_arris_chamfer_mesh_inertia_and_symmetry :: proc(t: ^testing.T) {
	defer free_all(context.temp_allocator)
	doc: ir.Document
	ir.document_init(&doc, "arris-chamfer-parity")
	defer ir.document_destroy(&doc)

	m, err := make_box_all_edges_chamfer_mesh(&doc, "chamfer_cube", 2, 2, 2, 0.2)
	defer mesh.mesh_destroy(&m)
	testing.expect_value(t, err.kind, ir.Error_Kind.None)
	testing.expect(t, m.watertight, "chamfer mesh must be watertight")

	analytic := box_all_edges_chamfer_mass_props(2, 2, 2, 0.2)
	testing.expectf(t, arris_parity_rel_err(m.volume_mm3, analytic.volume_mm3) < 1e-3,
		"chamfer volume %.9f vs analytic %.9f", m.volume_mm3, analytic.volume_mm3)
	testing.expectf(t, arris_parity_rel_err(m.surface_area_mm2, analytic.surface_area_mm2) < 1e-3,
		"chamfer area %.9f vs analytic %.9f", m.surface_area_mm2, analytic.surface_area_mm2)

	mp := mesh.compute_mass_properties(&m)
	testing.expect(t, mp.valid)
	for v in mp.centroid_mm {
		testing.expectf(t, math.abs(v - 1.0) < 1e-6, "chamfer centroid component %.9f", v)
	}
	ixx := mp.inertia_com[0][0]
	iyy := mp.inertia_com[1][1]
	izz := mp.inertia_com[2][2]
	testing.expectf(t, math.abs(ixx - iyy) < 1e-4, "Ixx %.9f != Iyy %.9f", ixx, iyy)
	testing.expectf(t, math.abs(iyy - izz) < 1e-4, "Iyy %.9f != Izz %.9f", iyy, izz)
	testing.expectf(t, math.abs(ixx - izz) < 1e-4, "Ixx %.9f != Izz %.9f", ixx, izz)
}

// 5. acid-1 "Seamstress" half-torus shell (R = 30, r = 8, wall = 1.5): a solid torus of revolution
//    of a D-shaped section (outer dome + inner dome stitched by two flat annular end-rings),
//    so the welded mesh must be a single closed genus-1 surface (chi = 0) with no boundary.
@(test)
test_acid1_half_torus_boss_and_shell_topology :: proc(t: ^testing.T) {
	defer free_all(context.temp_allocator)
	doc: ir.Document
	ir.document_init(&doc, "acid1-parity")
	defer ir.document_destroy(&doc)

	m, _, err := make_half_torus_shell_mesh(&doc, "half_torus_shell", 30.0, 8.0, 1.5, 96, 32)
	defer mesh.mesh_destroy(&m)
	testing.expect_value(t, err.kind, ir.Error_Kind.None)
	testing.expect(t, m.watertight, "half-torus shell must be watertight")
	// Half torus volume = pi^2 * R * (r_out^2 - r_in^2); the same oracle shell_test.odin uses.
	expected := math.PI*math.PI*30.0*(8.0*8.0 - 6.5*6.5)
	testing.expectf(t, arris_parity_rel_err(m.volume_mm3, expected) < 1e-2,
		"half-torus shell volume %.4f vs analytic %.4f", m.volume_mm3, expected)

	topo := mesh.mesh_analyze_topology(&m)
	testing.expectf(t, topo.is_closed_manifold, "expected a closed manifold, got %d boundary / %d non-manifold edges",
		topo.boundary_edges, topo.non_manifold_edges)
	testing.expect_value(t, topo.components, 1)
	testing.expect_value(t, topo.boundary_edges, 0)
	testing.expect_value(t, topo.non_manifold_edges, 0)
	testing.expect_value(t, topo.degenerate_tris, 0)
	testing.expectf(t, topo.euler_chi == 0, "hollow ring must be genus 1 (chi 0), got chi %d", topo.euler_chi)
}
