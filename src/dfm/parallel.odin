package dfm

import "core:strings"
import "core:thread"
import "hwcad:mesh"

// Role: Pipelined multi-process DFM sweep that runs the wall-thickness ray-cast pass exactly once.
// Wiring: Consumes mesh.Tri_Mesh + mesh.BVH, shares one sorted Thickness_Stats slice with
//         dfm.check_with_thickness, and runs the four process checks concurrently via core:thread.
// Ownership: findings messages produced inside workers are cloned into the caller allocator, so
//            all_reports_destroy releases both the findings slices and those message strings.
// Concurrency: each worker owns a dedicated Report slot (static stride assignment, no shared
//              mutable state, no shared counter), so the sweep is race-free by construction.

PARALLEL_MIN_TRIS   :: 2048 // Below this triangle count one direct pass beats thread spawn cost.
MAX_PROCESS_WORKERS :: 4    // One dedicated worker per process check; fixed, no fragile OS queries.

PROCESS_ORDER := [MAX_PROCESS_WORKERS]Process{.Printing, .Molding, .CNC, .Sheet}

All_Reports :: struct {
	printing: Report,
	molding:  Report,
	cnc:      Report,
	sheet:    Report,
}

// Maps a dense process index to its dedicated report slot inside the bundle.
report_slot :: proc(ar: ^All_Reports, idx: int) -> ^Report {
	switch idx {
	case 0:
		return &ar.printing
	case 1:
		return &ar.molding
	case 2:
		return &ar.cnc
	case 3:
		return &ar.sheet
	}
	return nil
}

// Clones every finding message into `allocator` so the report text outlives any temp/thread arena.
report_own_messages :: proc(r: ^Report, allocator := context.allocator) {
	for &f in r.findings {
		if len(f.message) == 0 {
			continue
		}
		f.message = strings.clone(f.message, allocator)
	}
}

// Releases the cloned messages owned by a report produced by check_all (no-op on zero reports).
report_disown_messages :: proc(r: ^Report) {
	if r.allocator.procedure == nil {
		return
	}
	for &f in r.findings {
		if len(f.message) == 0 {
			continue
		}
		delete(f.message, r.allocator)
		f.message = ""
	}
}

all_reports_destroy :: proc(ar: ^All_Reports) {
	if ar == nil {
		return
	}
	for i := 0; i < MAX_PROCESS_WORKERS; i += 1 {
		slot := report_slot(ar, i)
		report_disown_messages(slot)
		report_destroy(slot)
	}
	ar^ = {}
}

// Resolves the worker count: tiny meshes stay on the calling thread, 0 auto-selects one worker
// per process check (the four checks are fully independent, so 4 is the natural saturation point).
resolve_workers :: proc(num_threads: int, tri_count: int) -> int {
	if tri_count < PARALLEL_MIN_TRIS {
		return 1
	}
	if num_threads <= 0 {
		return MAX_PROCESS_WORKERS
	}
	return clamp(num_threads, 1, MAX_PROCESS_WORKERS)
}

Worker_Ctx :: struct {
	m:              ^mesh.Tri_Mesh,
	b:              ^mesh.BVH,
	ts:             Thickness_Stats,
	undercut_count: int,
	cfg:            Config,
	allocator:      type_of(context.allocator),
	reports:        ^All_Reports,
	first:          int,
	stride:         int,
}

process_worker :: proc(t: ^thread.Thread) {
	ctx := (^Worker_Ctx)(t.data)
	for i := ctx.first; i < MAX_PROCESS_WORKERS; i += ctx.stride {
		r := check_with_thickness(ctx.m, ctx.b, PROCESS_ORDER[i], ctx.ts, ctx.cfg, ctx.allocator, ctx.undercut_count)
		report_own_messages(&r, ctx.allocator)
		slot := report_slot(ctx.reports, i)
		slot^ = r
	}
}

Undercut_Ctx :: struct {
	m:        ^mesh.Tri_Mesh,
	b:        ^mesh.BVH,
	max_rays: int,
	ext:      [3]f32,
	count:    int,
}

undercut_worker :: proc(t: ^thread.Thread) {
	ctx := (^Undercut_Ctx)(t.data)
	ctx.count = count_z_undercuts(ctx.m, ctx.b, ctx.max_rays, ctx.ext)
}

check_all :: proc(
	m: ^mesh.Tri_Mesh,
	b: ^mesh.BVH,
	cfg := DEFAULT_CONFIG,
	num_threads := 0,
	allocator := context.allocator,
) -> All_Reports {
	if m == nil || b == nil {
		return {}
	}

	ar := All_Reports{}
	workers := resolve_workers(num_threads, m.tri_count)
	ext := [3]f32{
		m.bounds_max[0] - m.bounds_min[0],
		m.bounds_max[1] - m.bounds_min[1],
		m.bounds_max[2] - m.bounds_min[2],
	}

	// Dominant costs: overlap read-only ±Z undercut ray-casts with wall-thickness sampling
	// when running multi-threaded; count_z_undercuts performs zero allocations.
	undercut_count := 0
	uc_ctx := Undercut_Ctx{m = m, b = b, max_rays = cfg.max_thickness_rays, ext = ext}
	uc_thread: ^thread.Thread
	if workers >= 2 {
		uc_thread = thread.create(undercut_worker)
		if uc_thread != nil {
			uc_thread.data = &uc_ctx
			thread.start(uc_thread)
		}
	}

	ts := sample_wall_thickness_stats(m, b, cfg.max_thickness_rays, allocator)
	defer if len(ts.samples) > 0 { delete(ts.samples, allocator) }

	if uc_thread != nil {
		thread.join(uc_thread)
		thread.destroy(uc_thread)
		undercut_count = uc_ctx.count
	} else {
		undercut_count = count_z_undercuts(m, b, cfg.max_thickness_rays, ext)
	}

	if workers <= 1 {
		for i := 0; i < MAX_PROCESS_WORKERS; i += 1 {
			r := check_with_thickness(m, b, PROCESS_ORDER[i], ts, cfg, allocator, undercut_count)
			report_own_messages(&r, allocator)
			report_slot(&ar, i)^ = r
		}
		return ar
	}

	ctxs: [MAX_PROCESS_WORKERS]Worker_Ctx
	threads: [MAX_PROCESS_WORKERS]^thread.Thread
	started := 0
	for i := 0; i < workers; i += 1 {
		ctxs[i] = Worker_Ctx{
			m              = m,
			b              = b,
			ts             = ts,
			undercut_count = undercut_count,
			cfg            = cfg,
			allocator      = allocator,
			reports        = &ar,
			first          = i,
			stride         = workers,
		}
		w := thread.create(process_worker)
		if w == nil {
			// Fall back inline for this worker's slice instead of crashing on nil thread.
			for k := i; k < MAX_PROCESS_WORKERS; k += workers {
				r := check_with_thickness(m, b, PROCESS_ORDER[k], ts, cfg, allocator, undercut_count)
				report_own_messages(&r, allocator)
				report_slot(&ar, k)^ = r
			}
			continue
		}
		w.data = &ctxs[i]
		threads[started] = w
		started += 1
		thread.start(w)
	}
	for i := 0; i < started; i += 1 {
		thread.join(threads[i])
		thread.destroy(threads[i])
	}
	return ar
}
