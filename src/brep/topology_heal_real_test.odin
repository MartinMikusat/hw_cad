package brep

import "core:fmt"
import "core:os"
import "core:strings"
import "core:testing"
import "hwcad:mesh"
import p21 "hwcad:step_p21"

// Role: Real-world STEP regression coverage for the hairline-gap healer: the three
//       "healed-gap-*" Arris corpus fixtures (cylinder-meets-sphere elbow,
//       NURBS-meets-cylinder band, engraved plane) must never get worse after a
//       0.25 mm weld, and must keep their tessellation alive.
// Wiring: step_p21 P21 parse -> tessellate_step_file -> diagnose_mesh_gaps /
//         heal_mesh_gaps -> mesh_destroy. Every fixture lives under the gitignored
//         `references/` tree, so a corpus-less checkout logs and skips instead of failing.

// Joins one search prefix with the fixture-relative path. The result is heap-allocated
// on purpose: tessellate_step_file calls free_all(context.temp_allocator) per face, so
// fixture paths must never live in temp storage.
thr_candidate_path :: proc(prefix, rel: string) -> string {
	return strings.concatenate(
		{prefix, "references/corpus/arris/tests/fixtures/real/", rel},
		context.allocator,
	)
}

// First existing path for `rel` among the repo root, one level up (test binaries that
// run from a subdirectory), and the main checkout. Returns "" when the gitignored
// corpus is not present, so callers can skip gracefully.
thr_fixture_path :: proc(rel: string) -> string {
	prefixes := [3]string{"", "../../", "/Users/martin/projects/hw_cad/"}
	found := ""
	for prefix in prefixes {
		candidate := thr_candidate_path(prefix, rel)
		if found == "" && os.exists(candidate) {
			found = candidate
		} else {
			delete(candidate)
		}
	}
	return found
}

// Shared body of the three real-fixture regressions: load, tessellate, diagnose before,
// heal at `tol_mm`, then assert the opens never grew and the healed mesh still has
// triangles. `label` names the fixture in every assertion message.
thr_check_real_fixture :: proc(t: ^testing.T, rel: string, label: string, tol_mm: f64) {
	defer free_all(context.temp_allocator)

	path := thr_fixture_path(rel)
	if path == "" {
		fmt.printfln("topology heal: skipping %s (gitignored corpus not checked out)", label)
		return
	}
	defer delete(path)

	f: p21.File
	data, ok_load := load_p21_for_test(t, path, &f)
	if !ok_load {
		return
	}
	defer delete(data)
	defer p21.file_destroy(&f)

	m, stats, ok_mesh := tessellate_step_file(&f, 16, context.allocator)
	defer mesh.mesh_destroy(&m)
	if !testing.expectf(t, ok_mesh, "%s must tessellate", label) {
		return
	}
	testing.expectf(t, stats.faces_total > 0, "%s must contain faces", label)
	if !testing.expectf(t, m.tri_count > 0, "%s must produce triangles", label) {
		return
	}

	before := diagnose_mesh_gaps(&m, 1.0, context.allocator)

	res, err, ok := heal_mesh_gaps(&m, tol_mm, context.allocator)
	if !testing.expectf(t, ok, "%s heal failed: %s", label, err) {
		return
	}
	defer mesh.mesh_destroy(&res.mesh_data)

	testing.expect_value(t, res.before.open_edges, before.open_edges)
	testing.expectf(
		t,
		res.after.open_edges <= before.open_edges,
		"%s open edges grew: %d -> %d (tol %.3f mm)",
		label,
		before.open_edges,
		res.after.open_edges,
		tol_mm,
	)
	testing.expectf(
		t,
		res.mesh_data.tri_count > 0,
		"%s healed mesh lost every triangle (%d dropped slivers)",
		label,
		res.dropped_slivers,
	)
	testing.expectf(
		t,
		res.mesh_data.tri_count <= m.tri_count,
		"%s healed mesh grew: %d -> %d triangles",
		label,
		m.tri_count,
		res.mesh_data.tri_count,
	)
}

// healed-gap-cylinder-meets-sphere: a cylindrical elbow butted against a sphere patch,
// the canonical hairline crack between two analytic surfaces of different curvature.
@(test)
test_heal_real_elbow_gap :: proc(t: ^testing.T) {
	thr_check_real_fixture(t, "healed-gap-cylinder-meets-sphere/elbow.stp", "elbow.stp", 0.25)
}

// healed-gap-nurbs-meets-cylinder: a free-form NURBS band meeting a cylinder, where the
// seam gap comes from control-net approximation rather than from the tessellator.
@(test)
test_heal_real_band_gap :: proc(t: ^testing.T) {
	thr_check_real_fixture(t, "healed-gap-nurbs-meets-cylinder/band.stp", "band.stp", 0.25)
}

// healed-gap-on-an-engraved-plane: a planar face carrying engraved pockets, whose many
// short boundary segments per pocket corner expose the vertex-clustering path.
@(test)
test_heal_real_engraved_gap :: proc(t: ^testing.T) {
	thr_check_real_fixture(
		t,
		"healed-gap-on-an-engraved-plane/engraved.stp",
		"engraved.stp",
		0.25,
	)
}
