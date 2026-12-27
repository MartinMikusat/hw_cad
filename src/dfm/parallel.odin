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

PARALLEL_MIN_TRIS    :: 2048 // Below this triangle count one direct pass beats thread spawn cost.
MAX_PROCESS_WORKERS  :: 4    // One dedicated worker per process check; fixed, no fragile OS queries.
MAX_FUSED_WORKERS    :: 8    // Thickness wave honours up to 8 cores (process checks stay at 4).
MAX_FUSED_CHUNKS     :: 32   // Small sample slices per fused wave; balances spatially skewed STLs.
PARALLEL_MIN_SAMPLES :: 256  // Below this ray-sample count a part is too small to pay for chunking.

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

// Resolves the worker count: tiny meshes stay on the calling thread, 0 auto-selects one worker per
// process check (the four checks are fully independent, so 4 is the natural saturation point).
// Callers may request more than MAX_PROCESS_WORKERS: the fused thickness/undercut wave scales to
// MAX_FUSED_WORKERS, while the process-check phase is separately clamped to MAX_PROCESS_WORKERS.
resolve_workers :: proc(num_threads: int, tri_count: int) -> int {
	if tri_count < PARALLEL_MIN_TRIS {
		return 1
	}
	if num_threads <= 0 {
		return MAX_PROCESS_WORKERS
	}
	return clamp(num_threads, 1, MAX_FUSED_WORKERS)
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

// One disjoint slice of the fused wall-thickness + undercut wave. Each slice owns its own output
// buffer and its own undercut counter, so no state is shared and the concatenation in chunk order
// is a pure multiset union — sorting it downstream is bit-identical to the serial pass.
Thickness_Chunk :: struct {
	m:           ^mesh.Tri_Mesh,
	b:           ^mesh.BVH,
	out:         ^[dynamic]f32,
	start:       int,
	end:         int,
	step:        int,
	tri_n:       int,
	eps:         f32,
	max_dist:    f32,
	uc_eps:      f32,
	uc_max_dist: f32,
	undercuts:   int,
}

// Runs one chunk inline: wall-thickness samples into `c.out` plus the ±Z undercut count, fused so
// the two passes share a single thread launch.
fused_chunk_run :: proc(c: ^Thickness_Chunk) {
	if c == nil || c.out == nil {
		return
	}
	sample_wall_thickness_range(c.m, c.b, c.start, c.end, c.step, c.eps, c.max_dist, c.tri_n, c.out)
	c.undercuts = count_z_undercuts_range(c.m, c.b, c.start, c.end, c.step, c.uc_eps, c.uc_max_dist, c.tri_n)
}

// Static interleaved assignment of the small sample slices: worker `first` owns chunks
// `first, first + stride, first + 2*stride, ...`. Chunk sets stay disjoint and read-only, so no
// atomics and no shared counter are needed while the load still spreads evenly over the mesh.
Fused_Worker_Ctx :: struct {
	chunks: []Thickness_Chunk,
	first:  int,
	stride: int,
}

fused_worker :: proc(t: ^thread.Thread) {
	ctx := (^Fused_Worker_Ctx)(t.data)
	for i := ctx.first; i < len(ctx.chunks); i += ctx.stride {
		fused_chunk_run(&ctx.chunks[i])
	}
}

// Multi-threaded thickness + undercut wave: `workers` threads drain `n_chunks` small contiguous
// sample-index slices, interleaved statically so a spatially sorted STL (dense thread regions next
// to flat base regions) no longer leaves one worker running 2x-3x longer than its peers — the old
// `workers`-sized contiguous split was the source of the 77 ms outlier. Every slice is disjoint, so
// the chunk-order concatenation is a pure multiset union, bit-identical to the serial pass. Main
// thread drains worker slot 0 (saving one spawn), the four process checks then run inline off the
// shared stats (measured at ~1.2% of total time, so extra threads there were pure overhead).
check_all_fused :: proc(
	m: ^mesh.Tri_Mesh,
	b: ^mesh.BVH,
	cfg: Config,
	workers: int,
	ext: [3]f32,
	tri_n: int,
	step: int,
	n_samples: int,
	allocator := context.allocator,
) -> All_Reports {
	ar := All_Reports{}
	thick_eps, diag := part_ray_eps(mesh_extent(m))
	max_dist := diag > 0 ? diag + 1.0 : UNBOUNDED_RAY_T
	// The undercut pass keeps its own eps/max_dist derivation (raw bounds extent) so the fused wave
	// reproduces the serial count_z_undercuts numbers exactly, including on poisoned bounds.
	uc_eps, _ := part_ray_eps(ext)
	uc_max_dist := UNBOUNDED_RAY_T
	if !dfm_non_finite(f64(ext[2])) && ext[2] > 0 {
		uc_max_dist = ext[2] + 2.0
	}

	if n_samples <= 0 || workers <= 0 {
		return All_Reports{}
	}
	w := clamp(workers, 1, MAX_FUSED_WORKERS)
	// Many small slices (>= 4 per worker) instead of `w` huge ones: with ~32 chunks a skewed mesh
	// balances to within a chunk while per-chunk overhead stays negligible for >= 256 samples.
	n_chunks := min(MAX_FUSED_CHUNKS, max(w * 4, n_samples / 128))
	n_chunks = clamp(n_chunks, w, n_samples)
	// Pad each chunk output header onto its own 64-byte cache line to avoid false
	// sharing when interleaved worker threads append per sample.
	Fused_Chunk_Out :: struct #align(64) {
		buf: [dynamic]f32,
	}
	chunks: [MAX_FUSED_CHUNKS]Thickness_Chunk
	chunk_outs: [MAX_FUSED_CHUNKS]Fused_Chunk_Out
	ctxs: [MAX_FUSED_WORKERS]Fused_Worker_Ctx
	threads: [MAX_FUSED_WORKERS]^thread.Thread
	// Released on every return path, including the nil-thread inline fallbacks below.
	defer {
		for i := 0; i < n_chunks; i += 1 {
			delete(chunk_outs[i].buf)
		}
	}

	base := n_samples / n_chunks
	extra := n_samples % n_chunks
	start := 0
	for i := 0; i < n_chunks; i += 1 {
		chunk_n := base
		if i < extra {
			chunk_n += 1
		}
		chunk_outs[i].buf = make([dynamic]f32, 0, max(chunk_n, 1), allocator)
		chunks[i] = Thickness_Chunk{
			m           = m,
			b           = b,
			out         = &chunk_outs[i].buf,
			start       = start,
			end         = start + chunk_n,
			step        = step,
			tri_n       = tri_n,
			eps         = thick_eps,
			max_dist    = max_dist,
			uc_eps      = uc_eps,
			uc_max_dist = uc_max_dist,
		}
		start += chunk_n
	}

	started := 0
	for i := 1; i < w; i += 1 {
		ctxs[i] = Fused_Worker_Ctx{chunks = chunks[:n_chunks], first = i, stride = w}
		th := thread.create(fused_worker)
		if th == nil {
			// Nil thread: run this worker's slices inline instead of losing their samples.
			for k := i; k < n_chunks; k += w {
				fused_chunk_run(&chunks[k])
			}
			continue
		}
		th.data = &ctxs[i]
		threads[started] = th
		started += 1
		thread.start(th)
	}
	// Drain worker slot 0 on the main thread while helpers execute theirs concurrently.
	for i := 0; i < n_chunks; i += w {
		fused_chunk_run(&chunks[i])
	}
	for i := 0; i < started; i += 1 {
		thread.join(threads[i])
		thread.destroy(threads[i])
	}

	total := 0
	undercut_count := 0
	for i := 0; i < n_chunks; i += 1 {
		total += len(chunk_outs[i].buf)
		undercut_count += chunks[i].undercuts
	}

	ts := Thickness_Stats{}
	if total > 0 {
		samples := make([]f32, total, allocator)
		off := 0
		for i := 0; i < n_chunks; i += 1 {
			n := len(chunk_outs[i].buf)
			if n == 0 {
				continue
			}
			copy(samples[off:off + n], chunk_outs[i].buf[:])
			off += n
		}
		ts = build_thickness_stats(samples)
	}
	defer if len(ts.samples) > 0 { delete(ts.samples, allocator) }

	for i := 0; i < MAX_PROCESS_WORKERS; i += 1 {
		r := check_with_thickness(m, b, PROCESS_ORDER[i], ts, cfg, allocator, undercut_count)
		report_own_messages(&r, allocator)
		report_slot(&ar, i)^ = r
	}
	return ar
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
	tri_n := dfm_tri_attr_count(m)
	workers := resolve_workers(num_threads, tri_n)
	ext := [3]f32{
		m.bounds_max[0] - m.bounds_min[0],
		m.bounds_max[1] - m.bounds_min[1],
		m.bounds_max[2] - m.bounds_min[2],
	}

	// Dominant costs: overlap read-only ±Z undercut ray-casts with wall-thickness sampling
	// when running multi-threaded; count_z_undercuts performs zero allocations.
	step, _ := thickness_ray_plan(tri_n, cfg.max_thickness_rays)
	n_samples := 0
	if tri_n > 0 && step > 0 {
		n_samples = (tri_n + step - 1) / step
	}
	// Big enough to amortize chunking: fuse thickness + undercut into one parallel wave.
	if workers >= 2 && n_samples >= PARALLEL_MIN_SAMPLES {
		return check_all_fused(m, b, cfg, workers, ext, tri_n, step, n_samples, allocator)
	}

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
	// Only four process checks exist, so the phase never needs more than MAX_PROCESS_WORKERS even
	// when the caller asked for (and the fused ray wave used) up to MAX_FUSED_WORKERS cores.
	proc_workers := min(workers, MAX_PROCESS_WORKERS)
	started := 0
	for i := 0; i < proc_workers; i += 1 {
		ctxs[i] = Worker_Ctx{
			m              = m,
			b              = b,
			ts             = ts,
			undercut_count = undercut_count,
			cfg            = cfg,
			allocator      = allocator,
			reports        = &ar,
			first          = i,
			stride         = proc_workers,
		}
		w := thread.create(process_worker)
		if w == nil {
			// Fall back inline for this worker's slice instead of crashing on nil thread.
			for k := i; k < MAX_PROCESS_WORKERS; k += proc_workers {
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
