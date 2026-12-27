package brep

import "core:math"
import "core:mem"
import "core:os"
import "core:testing"

import "hwcad:mesh"
import p21 "hwcad:step_p21"

// Real fixture STEP paths under the gitignored corpus. Every entry is guarded with os.exists,
// so a checkout without references/ skips cleanly. The acid STEP fixtures are optional and
// absent in the current cad-acid-tests checkout (which ships .f3d files only).
@(private = "file")
tbac_fixtures := [?]string{
	"references/corpus/arris/tests/fixtures/blend/split-dimple-rim-fillet/operand.step",
	"references/corpus/arris/tests/fixtures/blend/bicubic-top-box-edge-fillet/bicubic-top-box.step",
	"references/corpus/acid/acid-1/operand.step",
	"references/corpus/acid/acid-2/operand.step",
	"references/corpus/acid/acid-3/operand.step",
	"references/corpus/acid/acid-4/operand.step",
	"references/corpus/acid/acid-5/operand.step",
}

@(private = "file")
tbac_check_leaks :: proc(t: ^testing.T, track: ^mem.Tracking_Allocator) {
	for _, entry in track.allocation_map {
		testing.expectf(t, false, "tbac: leaked %v bytes allocated at %v", entry.size, entry.location)
	}
	for entry in track.bad_free_array {
		testing.expectf(t, false, "tbac: bad free of %v from %v", entry.memory, entry.location)
	}
	testing.expectf(t, len(track.allocation_map) == 0, "tbac: %v outstanding allocations", len(track.allocation_map))
	testing.expectf(t, len(track.bad_free_array) == 0, "tbac: %v bad frees", len(track.bad_free_array))
}

@(private = "file")
tbac_bounds_finite :: proc(t: ^testing.T, path: string, m: ^mesh.Tri_Mesh) {
	for axis in 0 ..< 3 {
		lo := m.bounds_min[axis]
		hi := m.bounds_max[axis]
		testing.expectf(
			t,
			!math.is_nan(lo) && !math.is_inf(lo, 0),
			"%s: non-finite bounds_min[%d]=%v",
			path,
			axis,
			lo,
		)
		testing.expectf(
			t,
			!math.is_nan(hi) && !math.is_inf(hi, 0),
			"%s: non-finite bounds_max[%d]=%v",
			path,
			axis,
			hi,
		)
		testing.expectf(t, (lo <= hi), "%s: inverted bounds on axis %d (%v > %v)", path, axis, lo, hi)
	}
}

@(test)
test_tbac_acid_and_arris_zero_skips :: proc(t: ^testing.T) {
	defer free_all(context.temp_allocator)
	track: mem.Tracking_Allocator
	mem.tracking_allocator_init(&track, context.allocator)
	defer {
		tbac_check_leaks(t, &track)
		mem.tracking_allocator_destroy(&track)
	}
	alloc := mem.tracking_allocator(&track)

	for path in tbac_fixtures {
		if !os.exists(path) {
			continue
		}
		data, rerr := os.read_entire_file_from_path(path, alloc)
		if rerr != nil {
			testing.expectf(t, false, "%s: read failed: %v", path, rerr)
			continue
		}

		f: p21.File
		perr := p21.parse(data, &f, alloc)
		testing.expectf(t, perr.message == "", "%s: STEP parse failed at line %v: %v", path, perr.line, perr.message)
		if perr.message != "" {
			p21.file_destroy(&f)
			delete(data, alloc)
			continue
		}

		m, stats, ok := tessellate_step_file(&f, 10, alloc)
		testing.expectf(
			t,
			ok,
			"%s: tessellate_step_file failed (faces_total=%v skipped=%v)",
			path,
			stats.faces_total,
			stats.faces_skipped,
		)
		testing.expectf(
			t,
			stats.faces_skipped == 0,
			"%s: expected 0 skipped faces, got %v of %v",
			path,
			stats.faces_skipped,
			stats.faces_total,
		)
		testing.expectf(t, m.tri_count > 0, "%s: tessellated mesh has no triangles", path)
		if m.tri_count > 0 {
			tbac_bounds_finite(t, path, &m)
		}
		mesh.mesh_destroy(&m)
		p21.file_destroy(&f)
		delete(data, alloc)
	}
}

@(test)
test_tbac_step_brep_summary_matches_tess_stats :: proc(t: ^testing.T) {
	defer free_all(context.temp_allocator)
	track: mem.Tracking_Allocator
	mem.tracking_allocator_init(&track, context.allocator)
	defer {
		tbac_check_leaks(t, &track)
		mem.tracking_allocator_destroy(&track)
	}
	alloc := mem.tracking_allocator(&track)

	for path in tbac_fixtures {
		if !os.exists(path) {
			continue
		}
		data, rerr := os.read_entire_file_from_path(path, alloc)
		if rerr != nil {
			testing.expectf(t, false, "%s: read failed: %v", path, rerr)
			continue
		}

		f: p21.File
		perr := p21.parse(data, &f, alloc)
		testing.expectf(t, perr.message == "", "%s: STEP parse failed at line %v: %v", path, perr.line, perr.message)
		if perr.message != "" {
			p21.file_destroy(&f)
			delete(data, alloc)
			continue
		}

		summary := summarize_step_brep(&f)
		m, stats, _ := tessellate_step_file(&f, 10, alloc)
		testing.expectf(
			t,
			summary.advanced_faces == stats.faces_total,
			"%s: summarize_step_brep advanced_faces=%v != tessellate faces_total=%v",
			path,
			summary.advanced_faces,
			stats.faces_total,
		)
		mesh.mesh_destroy(&m)
		p21.file_destroy(&f)
		delete(data, alloc)
	}
}
