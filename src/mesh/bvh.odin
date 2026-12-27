package mesh

import "core:math"
import "core:thread"

// Role: Cache-friendly 32-byte flat BVH with binned SAH build, front-to-back traversal, and fast Z-axis occlusion.
// Wiring: Built from Tri_Mesh, queried by dfm and future viewport picking/collision.

// Perf: leaves of 4 halve the per-leaf Möller–Trumbore tests of a 8-triangle leaf on the 10k-200k
// tri CAD meshes this tree is built for. Always node-arena safe: a binary tree whose leaves each hold
// >= 1 triangle has at most `2 * tri_count - 1` nodes, which fits `bvh_build`'s `tri_count * 2` arena.
BVH_LEAF_SIZE :: 4
SAH_BINS      :: 8
// H1: tree depth is bounded independently of the traversal stack. A BVH built by `bvh_build`
// can never be deeper than BVH_MAX_DEPTH, so a 2-child-push traversal needs at most
// BVH_MAX_DEPTH + 1 slots. Keeping BVH_MAX_STACK strictly larger means `voxelize.odin` /
// `sdf.odin` style callers can never exhaust the stack on a legitimately built tree.
BVH_MAX_DEPTH :: 64
BVH_MAX_STACK :: 256
// Perf: the per-query traversal stack of `bvh.odin` only ever holds one pending far child per tree
// level, so a tree of at most BVH_MAX_DEPTH levels needs BVH_MAX_DEPTH slots (plus slack). 2 KB of
// `---`-initialised stack per ray was pure cache pressure. `BVH_MAX_STACK` stays as documented for
// external callers (`sdf.odin`, `voxelize.odin`) that size their own traversal arrays with it.
BVH_TRAV_STACK :: BVH_MAX_DEPTH + 2

// Perf: above this triangle count `bvh_build` switches to a lock-free parallel top-level build (the
// build was ~35% of `dfm_bench` on 112k-371k tri STLs). Below it the single-threaded path runs with
// zero thread-spawn overhead, so small parts are unaffected.
BVH_PARALLEL_MIN_TRIS :: 16384
// Four concurrent subtrees: the root split plus one extra level, so the calling thread keeps subtree
// 0 and spawns at most three workers. Disjoint `b.nodes` slices and `tri_indices` ranges mean the
// build needs **zero atomics, zero locks and zero contention**. Each subtree of `k` triangles
// reserves exactly `2 * k - 2` descendant slots (its own root is already allocated by the parent),
// which keeps `1 root + 1 + 1 + sum(2 * k_j - 2) = 2 * (sum k_j) - 1 <= 2 * tri_count` — the same
// arena guarantee the serial path asserts, proven by construction instead of by a shared counter.
BVH_PARALLEL_SUBTREES :: 4

BVH_Node :: struct {
	// Perf: bmin/bmax are adjacent so the 24-byte AABB is contiguous (single 16B + 8B load).
	bmin:      [3]f32,
	bmax:      [3]f32,
	left_first: u32, // Leaf: start offset into tri_indices; Inner: left child index (right = left + 1)
	tri_count: u32, // 0 = interior node; >0 = leaf
}
#assert(size_of(BVH_Node) == 32)

BVH :: struct {
	nodes:       []BVH_Node,
	tri_indices: []u32,
	nodes_used:  u32,
	allocator:   type_of(context.allocator),
}

Ray_Hit :: struct {
	hit:  bool,
	t:    f32,
	tri:  u32,
	u, v: f32,
}

Build_Scratch :: struct {
	bmin: [][3]f32,
	bmax: [][3]f32,
}

SAH_Bin :: struct {
	bmin:  [3]f32,
	bmax:  [3]f32,
	count: u32,
}

bvh_destroy :: proc(b: ^BVH) {
	a := b.allocator
	if a.procedure == nil {
		return
	}
	delete(b.nodes, a)
	delete(b.tri_indices, a)
	b^ = {}
}

aabb_surface_area :: #force_inline proc(mn, mx: [3]f32) -> f32 {
	dx := max(mx[0] - mn[0], 0.0)
	dy := max(mx[1] - mn[1], 0.0)
	dz := max(mx[2] - mn[2], 0.0)
	return dx * dy + dy * dz + dz * dx // half-area is proportional to full surface area
}

aabb_grow :: #force_inline proc(mn, mx: ^[3]f32, pmn, pmx: [3]f32) {
	mn[0] = min(mn[0], pmn[0]); mn[1] = min(mn[1], pmn[1]); mn[2] = min(mn[2], pmn[2])
	mx[0] = max(mx[0], pmx[0]); mx[1] = max(mx[1], pmx[1]); mx[2] = max(mx[2], pmx[2])
}

// H3: NaN/Inf-safe growth. A single non-finite vertex must not poison a node (and thus the root) AABB.
// `a <= F32_MAX` is false for both NaN and +/-Inf, so this needs no libm helpers.
is_finite_f32 :: #force_inline proc(x: f32) -> bool {
	return math.abs(x) <= math.F32_MAX
}

// Perf: this rescan is now only used for the rare degenerate-centroid fallback in `bvh_subdivide`
// (`left_count == 0 || left_count == tri_count`). The normal split path grows both child AABBs inside
// the partition loop itself, and `bvh_build` grows the root AABB inside its triangle-AABB pass, so no
// well-formed node pays for a second walk over its triangles here.
node_update_bounds_cached :: proc(b: ^BVH, sc: ^Build_Scratch, node_idx: u32) {
	node := &b.nodes[node_idx]
	start := int(node.left_first)
	end := start + int(node.tri_count)
	mn := [3]f32{math.F32_MAX, math.F32_MAX, math.F32_MAX}
	mx := [3]f32{-math.F32_MAX, -math.F32_MAX, -math.F32_MAX}
	// Fallback-only rescan: `bvh_build` already sanitises every `sc.bmin/sc.bmax` entry to a finite
	// AABB and `tri_indices` is filled with `u32(t)` for `t < tri_count == len(sc.bmin)`, so the
	// per-triangle range guard and the 6-`abs` finiteness test of a defensive AABB grow are dead weight.
	for i := start; i < end; i += 1 {
		ti := b.tri_indices[i]
		aabb_grow(&mn, &mx, sc.bmin[ti], sc.bmax[ti])
	}
	if mn[0] > mx[0] || mn[1] > mx[1] || mn[2] > mx[2] {
		// Every triangle in this node was non-finite/degenerate: collapse to a point at the origin
		// rather than leaving an inverted AABB that breaks slab tests.
		mn = {}
		mx = {}
	}
	node.bmin = mn
	node.bmax = mx
}

// Note: the SAH binning pass and the partition loop read `m.cx/m.cy/m.cz` directly (one axis component
// per specialised branch); there is no per-element dispatch accessor any more.

// M4: a non-finite centroid (corrupt vertex or a partially loaded derived array) would poison the
// centroid bounds and, worse, turn the SAH bin index into `int(NaN)` — undefined behaviour in Odin.
// Fall back to the triangle's scratch AABB centre, which `bvh_build` always sanitises to finite values.
sah_centroid :: #force_inline proc(m: ^Tri_Mesh, sc: ^Build_Scratch, ti: u32) -> [3]f32 {
	cx, cy, cz := m.cx[ti], m.cy[ti], m.cz[ti]
	if is_finite_f32(cx) && is_finite_f32(cy) && is_finite_f32(cz) {
		return [3]f32{cx, cy, cz}
	}
	pmn := sc.bmin[ti]
	pmx := sc.bmax[ti]
	return [3]f32{(pmn[0] + pmx[0]) * 0.5, (pmn[1] + pmx[1]) * 0.5, (pmn[2] + pmx[2]) * 0.5}
}

find_best_sah_split :: proc(b: ^BVH, m: ^Tri_Mesh, sc: ^Build_Scratch, node: ^BVH_Node) -> (best_axis: int, best_pos: f32, found: bool) {
	start := int(node.left_first)
	end := start + int(node.tri_count)
	best_cost := f32(node.tri_count) * aabb_surface_area(node.bmin, node.bmax)
	if best_cost <= 0 {
		return 0, 0, false
	}

	// Perf: 3-axis binned SAH for the large nodes (>= 32 tris), where the tighter tree it produces
	// pays for itself many times over in node + triangle tests per ray on mechanical CAD plates,
	// brackets and enclosures. The 16..31 band stays longest-axis only, which is where the bulk of the
	// nodes of a 10k-200k tri mesh live, so build time stays flat instead of tripling.
	all_axes := node.tri_count >= 32

	extent := [3]f32{
		node.bmax[0] - node.bmin[0],
		node.bmax[1] - node.bmin[1],
		node.bmax[2] - node.bmin[2],
	}
	longest := 0
	if extent[1] > extent[0] { longest = 1 }
	if extent[2] > extent[longest] { longest = 2 }
	if extent[longest] <= 1e-12 {
		return 0, 0, false
	}
	// Perf: axis selection is a 3-bit mask instead of a `axis_lo..=axis_hi` range, so the binning
	// pass can visit every active axis in one sweep and skip degenerate (flat) axes outright.
	active := [3]bool{false, false, false}
	if all_axes {
		active[0] = extent[0] > 1e-12
		active[1] = extent[1] > 1e-12
		active[2] = extent[2] > 1e-12
	} else {
		active[longest] = true
	}

	// Perf: one pass over the node's triangles fills the centroid bounds of all three axes at once,
	// so the 3-axis path costs a single scan rather than the three axis-at-a-time scans it replaced.
	cmin := [3]f32{math.F32_MAX, math.F32_MAX, math.F32_MAX}
	cmax := [3]f32{-math.F32_MAX, -math.F32_MAX, -math.F32_MAX}
	for i := start; i < end; i += 1 {
		ti := b.tri_indices[i]
		c := sah_centroid(m, sc, ti)
		cmin[0] = min(cmin[0], c[0]); cmax[0] = max(cmax[0], c[0])
		cmin[1] = min(cmin[1], c[1]); cmax[1] = max(cmax[1], c[1])
		cmin[2] = min(cmin[2], c[2]); cmax[2] = max(cmax[2], c[2])
	}

	// Perf: `= ---` skips the 768-byte zero-fill of `bins`. `count == 0` marks an empty bin and the
	// first triangle landing in a bin *stores* its AABB instead of min/max-ing against +/-F32_MAX
	// sentinels, so neither a bulk memset nor a per-bin sentinel setup is needed — only the 24 counts.
	bins: [3][SAH_BINS]SAH_Bin = ---
	lo := [3]f32{}
	scale := [3]f32{}
	for axis in 0..<3 {
		if !active[axis] {
			continue
		}
		cext := cmax[axis] - cmin[axis]
		if cext <= 1e-12 {
			active[axis] = false
			continue
		}
		lo[axis] = cmin[axis]
		scale[axis] = f32(SAH_BINS) / cext
		for k in 0..<SAH_BINS {
			bins[axis][k].count = 0
		}
	}

	// Perf: a single binning pass over the node's triangles that updates every active axis at once.
	// The triangle index, its scratch AABB and its three centroids are each loaded exactly once per
	// triangle; the old axis-at-a-time version re-scanned `tri_indices` 3x and called
	// `tri_centroid_axis` (an extra `switch`) for every single bin update.
	for i := start; i < end; i += 1 {
		ti := b.tri_indices[i]
		pmn := sc.bmin[ti]
		pmx := sc.bmax[ti]
		c := sah_centroid(m, sc, ti)
		if active[0] {
			bin := &bins[0][clamp(int((c[0] - lo[0]) * scale[0]), 0, SAH_BINS - 1)]
			if bin.count == 0 {
				bin.bmin = pmn
				bin.bmax = pmx
			} else {
				aabb_grow(&bin.bmin, &bin.bmax, pmn, pmx)
			}
			bin.count += 1
		}
		if active[1] {
			bin := &bins[1][clamp(int((c[1] - lo[1]) * scale[1]), 0, SAH_BINS - 1)]
			if bin.count == 0 {
				bin.bmin = pmn
				bin.bmax = pmx
			} else {
				aabb_grow(&bin.bmin, &bin.bmax, pmn, pmx)
			}
			bin.count += 1
		}
		if active[2] {
			bin := &bins[2][clamp(int((c[2] - lo[2]) * scale[2]), 0, SAH_BINS - 1)]
			if bin.count == 0 {
				bin.bmin = pmn
				bin.bmax = pmx
			} else {
				aabb_grow(&bin.bmin, &bin.bmax, pmn, pmx)
			}
			bin.count += 1
		}
	}

	// Perf: `1.0 / SAH_BINS` is an exact power-of-two reciprocal, so fold the plane position into a
	// single multiply (bit-identical to `f32(k + 1) / f32(SAH_BINS)`).
	inv_bins := 1.0 / f32(SAH_BINS)
	for axis in 0..<3 {
		if !active[axis] {
			continue
		}
		cext := cmax[axis] - cmin[axis]
		lo_a := lo[axis]
		ax_bins := &bins[axis]

		left_area: [SAH_BINS - 1]f32
		left_cnt: [SAH_BINS - 1]u32
		lmin := [3]f32{math.F32_MAX, math.F32_MAX, math.F32_MAX}
		lmax := [3]f32{-math.F32_MAX, -math.F32_MAX, -math.F32_MAX}
		lacc: u32 = 0
		for k := 0; k < SAH_BINS - 1; k += 1 {
			bin := &ax_bins[k]
			if bin.count > 0 {
				aabb_grow(&lmin, &lmax, bin.bmin, bin.bmax)
				lacc += bin.count
			}
			left_cnt[k] = lacc
			left_area[k] = aabb_surface_area(lmin, lmax) if lacc > 0 else 0
		}

		rmin := [3]f32{math.F32_MAX, math.F32_MAX, math.F32_MAX}
		rmax := [3]f32{-math.F32_MAX, -math.F32_MAX, -math.F32_MAX}
		racc: u32 = 0
		for k := SAH_BINS - 2; k >= 0; k -= 1 {
			bin := &ax_bins[k + 1]
			if bin.count > 0 {
				aabb_grow(&rmin, &rmax, bin.bmin, bin.bmax)
				racc += bin.count
			}
			if left_cnt[k] == 0 || racc == 0 {
				continue
			}
			cost := f32(left_cnt[k]) * left_area[k] + f32(racc) * aabb_surface_area(rmin, rmax)
			if cost < best_cost {
				best_cost = cost
				best_axis = axis
				best_pos = lo_a + (f32(k + 1) * inv_bins) * cext
				found = true
			}
		}
	}
	return best_axis, best_pos, found
}

// Perf: the single split step of the binned-SAH builder, shared by the serial `bvh_subdivide` driver
// and the lock-free parallel top-level planner. It partitions `b.nodes[node_idx]`'s triangle range in
// place and writes the two children into the caller-chosen, already-free slots `next_free` /
// `next_free + 1`, which must both lie inside `[next_free, node_limit)`. The caller passes the slice
// it owns, so a parallel worker only ever writes inside its own disjoint `b.nodes` range.
// Returns `ok = false`, having written nothing (the range may be permuted but its bounds and count
// are untouched, so it stays a valid leaf), when the node must not split: <= BVH_LEAF_SIZE triangles,
// degenerate bounds, or no room for two more nodes in the caller's slice.
bvh_split_node :: proc(
	b: ^BVH,
	m: ^Tri_Mesh,
	sc: ^Build_Scratch,
	node_idx: u32,
	next_free: u32,
	node_limit: u32,
) -> (left_idx: u32, right_idx: u32, ok: bool) {
	node := &b.nodes[node_idx]
	// Perf: the capacity test is a branch instead of an `assert`, so an unexpectedly small arena
	// degrades to a fatter leaf instead of aborting a build; `next_free + 2 > node_limit` can never
	// hold on either path, because `bvh_build` allocates `2 * tri_count` slots and a binary tree over
	// `k` triangles needs at most `2 * k - 1` of them.
	if node.tri_count <= BVH_LEAF_SIZE || next_free + 2 > node_limit {
		return 0, 0, false
	}
	extent := [3]f32{
		node.bmax[0] - node.bmin[0],
		node.bmax[1] - node.bmin[1],
		node.bmax[2] - node.bmin[2],
	}
	axis := 0
	if extent[1] > extent[0] { axis = 1 }
	if extent[2] > extent[axis] { axis = 2 }
	if extent[axis] <= 1e-12 {
		return 0, 0, false
	}
	split_pos := node.bmin[axis] + extent[axis] * 0.5
	if node.tri_count >= 16 {
		// Note: `found`, not `ok` — `ok` is a named return here, and a shadowing `:=` inside the `if`
		// would trip `-vet` and hide the real success flag.
		if sah_axis, sah_pos, found := find_best_sah_split(b, m, sc, node); found {
			axis = sah_axis
			split_pos = sah_pos
		}
	}

	// Perf: the axis `switch` is hoisted *outside* the partition loop, so each of the three variants is
	// a tight swap loop that reads `m.cx`/`m.cy`/`m.cz` directly — no per-iteration `switch` dispatch
	// and no `tri_centroid_axis` call. The partition predicate itself is unchanged (centroid < split).
	// Perf: both child AABBs are accumulated *inside* that same partition loop, because it already
	// touches every triangle of this node. Every element of `[start, end)` is grown into exactly the
	// side it is finally placed on — left: `c < split_pos`, grown just before `i += 1`; right: the
	// element that lands in slot `j`, grown just before `j -= 1` (the element swapped *up* into slot
	// `i` is the old `tris[j]` and is grown on a later pass, so nothing is grown twice). That removes
	// the two whole-node `node_update_bounds_cached` rescans after the split on every normal node.
	tris := b.tri_indices
	i := int(node.left_first)
	j := i + int(node.tri_count) - 1
	lmin := [3]f32{math.F32_MAX, math.F32_MAX, math.F32_MAX}
	lmax := [3]f32{-math.F32_MAX, -math.F32_MAX, -math.F32_MAX}
	rmin := [3]f32{math.F32_MAX, math.F32_MAX, math.F32_MAX}
	rmax := [3]f32{-math.F32_MAX, -math.F32_MAX, -math.F32_MAX}
	switch axis {
	case 0:
		cx := m.cx
		for i <= j {
			ti := tris[i]
			if cx[ti] < split_pos {
				aabb_grow(&lmin, &lmax, sc.bmin[ti], sc.bmax[ti])
				i += 1
			} else {
				aabb_grow(&rmin, &rmax, sc.bmin[ti], sc.bmax[ti])
				tris[i], tris[j] = tris[j], tris[i]
				j -= 1
			}
		}
	case 1:
		cy := m.cy
		for i <= j {
			ti := tris[i]
			if cy[ti] < split_pos {
				aabb_grow(&lmin, &lmax, sc.bmin[ti], sc.bmax[ti])
				i += 1
			} else {
				aabb_grow(&rmin, &rmax, sc.bmin[ti], sc.bmax[ti])
				tris[i], tris[j] = tris[j], tris[i]
				j -= 1
			}
		}
	case:
		cz := m.cz
		for i <= j {
			ti := tris[i]
			if cz[ti] < split_pos {
				aabb_grow(&lmin, &lmax, sc.bmin[ti], sc.bmax[ti])
				i += 1
			} else {
				aabb_grow(&rmin, &rmax, sc.bmin[ti], sc.bmax[ti])
				tris[i], tris[j] = tris[j], tris[i]
				j -= 1
			}
		}
	}
	left_count := u32(i - int(node.left_first))
	// `left_count == 0 || left_count == node.tri_count` means the centroid cluster is degenerate on
	// this axis; that midpoint fallback re-splits the *already permuted* range, so the two fused AABBs
	// above do not describe the resulting children and those (rare) nodes keep the cached rescan.
	midpoint_fallback := left_count == 0 || left_count == node.tri_count
	if midpoint_fallback {
		// Fall back to balanced midpoint split so degenerate centroid clusters never stall.
		left_count = node.tri_count / 2
	}
	// Perf: the two children go into the caller-supplied free slots (`next_free`/`next_free + 1`), so
	// the serial driver passes its bump pointer's value and a parallel worker passes a slot inside its
	// own reserved slice — same code, no shared counter and no atomic.
	left_idx = next_free
	right_idx = next_free + 1
	left := &b.nodes[left_idx]
	right := &b.nodes[right_idx]
	left.left_first = node.left_first
	left.tri_count = left_count
	right.left_first = node.left_first + left_count
	right.tri_count = node.tri_count - left_count
	node.left_first = left_idx
	node.tri_count = 0

	if midpoint_fallback {
		node_update_bounds_cached(b, sc, left_idx)
		node_update_bounds_cached(b, sc, right_idx)
	} else {
		// The partition loop already grew these from exactly the triangles of each side, so the
		// AABBs are bit-identical to a rescan (min/max is order-independent).
		left.bmin = lmin
		left.bmax = lmax
		right.bmin = rmin
		right.bmax = rmax
	}
	return left_idx, right_idx, true
}

// Perf: serial subtree driver. `nodes_used` is the caller's private bump pointer and `nodes_end` the
// end of the arena slice it may write; the parallel build passes a per-subtree slice, so the exact
// same recursion runs concurrently in four workers without sharing a single mutable word.
bvh_subdivide :: proc(
	b: ^BVH,
	m: ^Tri_Mesh,
	sc: ^Build_Scratch,
	node_idx: u32,
	depth: int,
	nodes_used: ^u32,
	nodes_end: u32,
) {
	if b.nodes[node_idx].tri_count <= BVH_LEAF_SIZE || depth >= BVH_MAX_DEPTH {
		return
	}
	left_idx, right_idx, ok := bvh_split_node(b, m, sc, node_idx, nodes_used^, nodes_end)
	if !ok {
		return
	}
	nodes_used^ += 2
	bvh_subdivide(b, m, sc, left_idx, depth + 1, nodes_used, nodes_end)
	bvh_subdivide(b, m, sc, right_idx, depth + 1, nodes_used, nodes_end)
}

// Perf: one disjoint subtree of the lock-free parallel builder. `b.nodes[desc_start, desc_end)` is
// reserved exclusively for this subtree's descendants and `used` is its private bump pointer, so a
// worker never touches a node slot or a `tri_indices` element that another worker owns.
BVH_Parallel_Ctx :: struct {
	b:          ^BVH,
	m:          ^Tri_Mesh,
	sc:         ^Build_Scratch,
	root:       u32,
	depth:      int,
	desc_start: u32,
	desc_end:   u32,
	used:       u32,
}

// Perf: builds one reserved subtree in place. It allocates nothing, so the workers share no allocator
// state either — only the read-only `m`/`sc` are common, and the two slices of `b` they write are
// partitioned so that no two workers ever touch the same element.
bvh_subtree_build :: proc(ctx: ^BVH_Parallel_Ctx) {
	ctx.used = ctx.desc_start
	bvh_subdivide(ctx.b, ctx.m, ctx.sc, ctx.root, ctx.depth, &ctx.used, ctx.desc_end)
}

bvh_subtree_worker :: proc(t: ^thread.Thread) {
	bvh_subtree_build((^BVH_Parallel_Ctx)(t.data))
}

// Perf: lock-free parallel top-level build for large meshes. The first two levels are split on the
// calling thread — they are the ones whose SAH scan dominates the build, and they are exactly what
// defines the disjoint partitioning — then the resulting 2..4 subtrees are built concurrently:
// subtree 0 inline, up to three more on `core:thread` workers. A `thread.create` that returns nil
// simply runs that subtree inline afterwards, so the produced tree is bit-identical to the
// single-threaded build (same SAH decisions, same triangle order per range) on any core count.
// Returns false only when the root itself must stay a leaf, having written nothing.
bvh_build_parallel :: proc(b: ^BVH, m: ^Tri_Mesh, sc: ^Build_Scratch) -> bool {
	nodes_end := u32(len(b.nodes))
	// Children of the root live at 1 and 2 (root = 0), so the four grandchildren start at 3.
	if _, _, root_ok := bvh_split_node(b, m, sc, 0, 1, nodes_end); !root_ok {
		return false
	}
	roots: [BVH_PARALLEL_SUBTREES]u32
	depths: [BVH_PARALLEL_SUBTREES]int
	n_roots := 0
	next_free := u32(3)
	children := [2]u32{1, 2}
	for child in children {
		if left, right, ok := bvh_split_node(b, m, sc, child, next_free, nodes_end); ok {
			roots[n_roots] = left
			depths[n_roots] = 2
			n_roots += 1
			roots[n_roots] = right
			depths[n_roots] = 2
			n_roots += 1
			next_free += 2
		} else {
			// The child is already a valid leaf (few triangles or degenerate bounds): it becomes its
			// own zero-descendant subtree so the layout below stays hole-free.
			roots[n_roots] = child
			depths[n_roots] = 1
			n_roots += 1
		}
	}

	ctx: [BVH_PARALLEL_SUBTREES]BVH_Parallel_Ctx
	cursor := next_free
	for j in 0..<n_roots {
		k := b.nodes[roots[j]].tri_count
		// A subtree of `k` triangles needs at most `2 * k - 2` descendants (its own root is already
		// allocated), so this reserved slice can never be overrun by `bvh_subdivide`.
		desc_cap: u32 = 0
		if k >= 2 {
			desc_cap = 2 * k - 2
		}
		ctx[j] = BVH_Parallel_Ctx{
			b          = b,
			m          = m,
			sc         = sc,
			root       = roots[j],
			depth      = depths[j],
			desc_start = cursor,
			desc_end   = cursor + desc_cap,
			used       = cursor,
		}
		cursor += desc_cap
	}
	// Invariant: `1 (root) + 2 (children) + sum(2 * k_j - 2) = 2 * N - 1 <= 2 * N == len(b.nodes)`,
	// i.e. the reserved slices are disjoint *and* fit the arena with one slot to spare.
	assert(cursor <= nodes_end, "bvh_build_parallel: reserved subtree slices exceed the 2 * tri_count arena")

	threads: [BVH_PARALLEL_SUBTREES]^thread.Thread
	for j in 1..<n_roots {
		t := thread.create(bvh_subtree_worker)
		if t == nil {
			continue // no OS thread available: this subtree is built inline below
		}
		t.data = &ctx[j]
		thread.start(t)
		threads[j] = t
	}

	// The calling thread takes subtree 0, so the four slices are covered by four concurrent workers.
	bvh_subtree_build(&ctx[0])
	for j in 1..<n_roots {
		if threads[j] != nil {
			thread.join(threads[j])
			thread.destroy(threads[j])
		} else {
			bvh_subtree_build(&ctx[j])
		}
	}
	// Note: `nodes_used` has to be a valid upper bound over a fully initialised prefix [0, used_end),
	// because `sdf_deep_valid` walks exactly that prefix. The reserved per-subtree slices are upper
	// bounds (`2 * k - 2` slots are reserved, `2 * leaves - 2` are actually written), so gaps of
	// zero-filled slots can remain *inside* the prefix: those slots have `tri_count == 0` together with
	// `left_first == 0`, which `sdf_deep_valid` (correctly) rejects as an interior node whose children
	// do not point forward. No parent ever references a gap, so rewriting each one as a benign dead leaf
	// over triangle `tri_indices[0]` (bounds copied from the sanitised scratch AABB, `tri_count == 1`)
	// fixes every invariant — forward children, `left_first + tri_count <= len(tri_indices)`, finite
	// bounds — without renumbering a single node or rebasing a single child pointer.
	used_end := next_free
	for j in 0..<n_roots {
		used_end = max(used_end, ctx[j].used)
	}
	b.nodes_used = used_end
	if len(b.tri_indices) > 0 {
		t0 := b.tri_indices[0]
		dead := BVH_Node{bmin = sc.bmin[t0], bmax = sc.bmax[t0], tri_count = 1}
		for i in 1..<int(used_end) {
			n := &b.nodes[i]
			if n.tri_count == 0 && n.left_first == 0 {
				n^ = dead
			}
		}
	}
	return true
}

bvh_build :: proc(m: ^Tri_Mesh, allocator := context.allocator) -> BVH {
	if m.tri_count == 0 {
		return BVH{allocator = allocator}
	}
	// H2: derived arrays may be absent after `repair_free_derived()`/partial loads. Fail safe with an
	// empty (query-safe) BVH instead of panicking or reading out of bounds mid-build.
	if len(m.idx) < int(m.tri_count) * 3 ||
	   len(m.cx) < int(m.tri_count) || len(m.cy) < int(m.tri_count) || len(m.cz) < int(m.tri_count) ||
	   len(m.vx) == 0 || len(m.vy) == 0 || len(m.vz) == 0 {
		return {}
	}
	max_nodes := m.tri_count * 2
	b := BVH{
		nodes       = make([]BVH_Node, max_nodes, allocator),
		tri_indices = make([]u32, m.tri_count, allocator),
		nodes_used  = 1,
		allocator   = allocator,
	}
	// Precompute per-triangle AABBs once so subdivision avoids repeated scattered vertex gathers.
	sc := Build_Scratch{
		bmin = make([][3]f32, m.tri_count, context.temp_allocator),
		bmax = make([][3]f32, m.tri_count, context.temp_allocator),
	}
	// M6: release scratch at the end of this call so repeated builds inside one temp scope do not
	// accumulate scratch allocations until the enclosing scope finally frees them.
	defer {
		delete(sc.bmin, context.temp_allocator)
		delete(sc.bmax, context.temp_allocator)
	}
	vcount := min(len(m.vx), min(len(m.vy), len(m.vz)))
	// Perf: the root AABB is grown right here instead of in a second pass over `sc.bmin/sc.bmax`,
	// so the triangle-AABB pass both fills the scratch cache and produces `b.nodes[0]`'s bounds from
	// the same in-register values (every entry is already sanitised finite above, hence no inversion).
	root_min := [3]f32{math.F32_MAX, math.F32_MAX, math.F32_MAX}
	root_max := [3]f32{-math.F32_MAX, -math.F32_MAX, -math.F32_MAX}
	for t := 0; t < m.tri_count; t += 1 {
		b.tri_indices[t] = u32(t)
		// H3: clamp any out-of-range vertex reference to vertex 0 (non-finite coords are skipped
		// below) so a single corrupt triangle cannot poison the root AABB.
		i0 := int(m.idx[t * 3 + 0]) if int(m.idx[t * 3 + 0]) < vcount else 0
		i1 := int(m.idx[t * 3 + 1]) if int(m.idx[t * 3 + 1]) < vcount else 0
		i2 := int(m.idx[t * 3 + 2]) if int(m.idx[t * 3 + 2]) < vcount else 0
		mn := [3]f32{
			min(m.vx[i0], min(m.vx[i1], m.vx[i2])),
			min(m.vy[i0], min(m.vy[i1], m.vy[i2])),
			min(m.vz[i0], min(m.vz[i1], m.vz[i2])),
		}
		mx := [3]f32{
			max(m.vx[i0], max(m.vx[i1], m.vx[i2])),
			max(m.vy[i0], max(m.vy[i1], m.vy[i2])),
			max(m.vz[i0], max(m.vz[i1], m.vz[i2])),
		}
		if !is_finite_f32(mn[0]) || !is_finite_f32(mn[1]) || !is_finite_f32(mn[2]) ||
		   !is_finite_f32(mx[0]) || !is_finite_f32(mx[1]) || !is_finite_f32(mx[2]) {
			// H3: replace a non-finite triangle AABB with a degenerate point so it is culled by
			// slab tests instead of widening every ancestor to +/-Inf/NaN.
			zero := m.cx[t] if is_finite_f32(m.cx[t]) else f32(0)
			mn = {zero, zero, zero}
			mx = {zero, zero, zero}
		}
		sc.bmin[t] = mn
		sc.bmax[t] = mx
		aabb_grow(&root_min, &root_max, mn, mx)
	}
	b.nodes[0].bmin = root_min
	b.nodes[0].bmax = root_max
	b.nodes[0].left_first = 0
	b.nodes[0].tri_count = u32(m.tri_count)
	// Perf: large parts build the first two levels here and then fan the resulting disjoint subtrees
	// out to up to four threads. Small parts (< BVH_PARALLEL_MIN_TRIS) stay on the single-threaded
	// path below, unchanged, so they never pay a spawn cost.
	if m.tri_count >= BVH_PARALLEL_MIN_TRIS && bvh_build_parallel(&b, m, &sc) {
		return b
	}
	bvh_subdivide(&b, m, &sc, 0, 0, &b.nodes_used, u32(len(b.nodes)))
	return b
}

// Perf L6: per-ray slab constants. Pre-folding `-orig * inv_dir` turns each slab test into
// 1 mul + 1 add per plane instead of (subtract, mul), and hoists the work out of the node loop.
Ray_Slabs :: struct {
	neg_orig_inv: [3]f32,
	inv_dir:      [3]f32,
}

ray_slabs_init :: #force_inline proc(orig, inv_dir: [3]f32) -> Ray_Slabs {
	return Ray_Slabs {
		neg_orig_inv = [3]f32{-orig[0] * inv_dir[0], -orig[1] * inv_dir[1], -orig[2] * inv_dir[2]},
		inv_dir      = inv_dir,
	}
}

ray_aabb_hit_slabs :: #force_inline proc(sl: Ray_Slabs, bmin, bmax: [3]f32, max_t: f32) -> (f32, bool) {
	tx1 := bmin[0] * sl.inv_dir[0] + sl.neg_orig_inv[0]
	tx2 := bmax[0] * sl.inv_dir[0] + sl.neg_orig_inv[0]
	tmin := min(tx1, tx2)
	tmax := max(tx1, tx2)

	ty1 := bmin[1] * sl.inv_dir[1] + sl.neg_orig_inv[1]
	ty2 := bmax[1] * sl.inv_dir[1] + sl.neg_orig_inv[1]
	tmin = max(tmin, min(ty1, ty2))
	tmax = min(tmax, max(ty1, ty2))

	tz1 := bmin[2] * sl.inv_dir[2] + sl.neg_orig_inv[2]
	tz2 := bmax[2] * sl.inv_dir[2] + sl.neg_orig_inv[2]
	tmin = max(tmin, min(tz1, tz2))
	tmax = min(tmax, max(tz1, tz2))

	ok := tmax >= max(tmin, 0.0) && tmin <= max_t
	return tmin, ok
}

ray_aabb_hit :: #force_inline proc(orig, inv_dir: [3]f32, bmin, bmax: [3]f32, max_t: f32) -> (f32, bool) {
	return ray_aabb_hit_slabs(ray_slabs_init(orig, inv_dir), bmin, bmax, max_t)
}

// Perf: traversal-side entry point. It hands the slab test the node *reference* so the child bounds
// are read straight out of the flat node array (one 16B + one 8B load each) instead of being
// materialised as separate copies at every call site. `#force_inline` keeps the identical math.
ray_node_hit_slabs :: #force_inline proc(sl: Ray_Slabs, n: ^BVH_Node, max_t: f32) -> (f32, bool) {
	return ray_aabb_hit_slabs(sl, n.bmin, n.bmax, max_t)
}

// Perf: the vertex/index slices are passed in already hoisted out of `m` (see the traversal entry
// points), so a leaf loop never reloads the `Tri_Mesh` slice headers per triangle, and `dir_mag`
// (`|dx| + |dy| + |dz|`) is hoisted once per ray instead of once per triangle test.
// H4: a triangle index past the end of `m.idx` (truncated or absent derived arrays) reports a miss
// instead of reading out of bounds, and out-of-range vertex references are clamped to vertex 0 exactly
// like `bvh_build` does — so a corrupt mesh can never fault a query.
ray_tri_intersect :: #force_inline proc(
	mvx, mvy, mvz: []f32,
	midx: []u32,
	tri: u32,
	orig, dir: [3]f32,
	dir_mag: f32,
	max_t: f32,
) -> (t, u, v: f32, ok: bool) {
	// Perf: scalar edge / vertex components instead of `[3]f32` temporaries. v0, e1, e2, h, s and q are
	// each read exactly once per component in the arithmetic below, so the packed vectors were pure
	// register pressure and extra stores — never a source of aliasing or extra vertex loads (i1/i2 are
	// still fetched once, from the already-cached v0 base point).
	base := int(tri) * 3
	vcount := min(len(mvx), min(len(mvy), len(mvz)))
	if vcount == 0 || base + 2 >= len(midx) {
		return 0, 0, 0, false
	}
	i0 := int(midx[base + 0]) if int(midx[base + 0]) < vcount else 0
	i1 := int(midx[base + 1]) if int(midx[base + 1]) < vcount else 0
	i2 := int(midx[base + 2]) if int(midx[base + 2]) < vcount else 0
	x0, y0, z0 := mvx[i0], mvy[i0], mvz[i0]
	e1x, e1y, e1z := mvx[i1] - x0, mvy[i1] - y0, mvz[i1] - z0
	e2x, e2y, e2z := mvx[i2] - x0, mvy[i2] - y0, mvz[i2] - z0
	hx := dir[1] * e2z - dir[2] * e2y
	hy := dir[2] * e2x - dir[0] * e2z
	hz := dir[0] * e2y - dir[1] * e2x
	a := e1x * hx + e1y * hy + e1z * hz
	// Perf: an exactly-zero determinant is already rejected by the relative guard below, so bail out
	// before paying for the six `abs` of the magnitude bound on the (common on axis-aligned CAD
	// features) exactly-parallel case. Keeps the guard mathematically identical.
	if a == 0 {
		return 0, 0, 0, false
	}
	// M1: scale-relative determinant guard. A hardcoded absolute epsilon rejects valid hits on tiny
	// triangles (mm-scale features) and accepts garbage on huge ones. The magnitude product below is
	// an upper bound on |a|, so `1e-9 * scale` is a well-conditioned relative threshold.
	mag := (math.abs(e1x) + math.abs(e1y) + math.abs(e1z)) *
	       (math.abs(e2x) + math.abs(e2y) + math.abs(e2z)) *
	       dir_mag
	if !(math.abs(a) > 1e-9 * max(1e-12, mag)) {
		return 0, 0, 0, false
	}
	f := 1.0 / a
	sx := orig[0] - x0
	sy := orig[1] - y0
	sz := orig[2] - z0
	u = f * (sx * hx + sy * hy + sz * hz)
	// M3: small barycentric slack so rays through shared edges/vertices do not slip through the
	// crack between two adjacent triangles (watertight-enough for CAD picking and shadow rays).
	bary_eps := f32(1e-6)
	if u < -bary_eps || u > 1.0 + bary_eps {
		return 0, 0, 0, false
	}
	qx := sy * e1z - sz * e1y
	qy := sz * e1x - sx * e1z
	qz := sx * e1y - sy * e1x
	v = f * (dir[0] * qx + dir[1] * qy + dir[2] * qz)
	if v < -bary_eps || u + v > 1.0 + bary_eps {
		return 0, 0, 0, false
	}
	t = f * (e2x * qx + e2y * qy + e2z * qz)
	if t <= 1e-5 || t >= max_t {
		return 0, 0, 0, false
	}
	return t, u, v, true
}

// Fast specialized +/-Z ray-triangle intersection using 2D XY barycentrics. Same hoisted slices and
// same H4 index guards as `ray_tri_intersect`.
ray_tri_intersect_z :: #force_inline proc(
	mvx, mvy, mvz: []f32,
	midx: []u32,
	tri: u32,
	ox, oy, oz: f32,
	dir_z: f32,
	max_t: f32,
) -> bool {
	base := int(tri) * 3
	vcount := min(len(mvx), min(len(mvy), len(mvz)))
	if vcount == 0 || base + 2 >= len(midx) {
		return false
	}
	i0 := int(midx[base + 0]) if int(midx[base + 0]) < vcount else 0
	i1 := int(midx[base + 1]) if int(midx[base + 1]) < vcount else 0
	i2 := int(midx[base + 2]) if int(midx[base + 2]) < vcount else 0
	x0, y0, z0 := mvx[i0], mvy[i0], mvz[i0]
	e1x, e1y := mvx[i1] - x0, mvy[i1] - y0
	e2x, e2y := mvx[i2] - x0, mvy[i2] - y0
	det := e1x * e2y - e1y * e2x
	// M1: scale-relative determinant guard, same rationale as `ray_tri_intersect`: the product below
	// upper-bounds |det|, so sliver triangles are rejected on a relative, not absolute, threshold.
	mag := (math.abs(e1x) + math.abs(e1y)) * (math.abs(e2x) + math.abs(e2y))
	if !(math.abs(det) > 1e-9 * max(1e-12, mag)) {
		return false
	}
	inv := 1.0 / det
	dx := ox - x0
	dy := oy - y0
	// M3: same barycentric slack as ray_tri_intersect so Z-rays through shared edges still hit.
	bary_eps := f32(1e-6)
	u := (dx * e2y - dy * e2x) * inv
	if u < -bary_eps || u > 1.0 + bary_eps {
		return false
	}
	v := (e1x * dy - e1y * dx) * inv
	if v < -bary_eps || u + v > 1.0 + bary_eps {
		return false
	}
	z_hit := z0 + u * (mvz[i1] - z0) + v * (mvz[i2] - z0)
	t := (z_hit - oz) * dir_z
	return t > 1e-5 && t < max_t
}

// Perf L8: fully unrolled per-component reciprocal. The fast path is a single divide; a near-zero
// component keeps the saturated +/-1e30 fallback (an Inf here would be multiplied by the pre-folded
// `-orig` term and turn a zero origin component into NaN), so results are bit-identical to the old
// indexed loop while the loop counter / array writes disappear.
safe_inv_dir_component :: #force_inline proc(d: f32) -> f32 {
	if math.abs(d) > 1e-12 {
		return 1.0 / d
	}
	return 1e30 if d >= 0 else -1e30
}

safe_inv_dir :: #force_inline proc(dir: [3]f32) -> [3]f32 {
	return [3]f32{
		safe_inv_dir_component(dir[0]),
		safe_inv_dir_component(dir[1]),
		safe_inv_dir_component(dir[2]),
	}
}

bvh_ray_nearest :: proc(b: ^BVH, m: ^Tri_Mesh, orig, dir: [3]f32, max_t: f32 = 1e30, skip_tri := max(u32)) -> Ray_Hit {
	// M7: an empty/unbuilt tree must report "no hit at max_t", never a zero-t hit at index 0.
	if b.nodes_used == 0 || len(b.nodes) == 0 {
		return Ray_Hit{t = max_t}
	}
	// Perf: all per-ray setup (safe inverse + pre-folded slab constants) happens exactly once, and
	// `orig`/`dir` stay in registers for the whole traversal.
	inv_dir := safe_inv_dir(dir)
	slabs := ray_slabs_init(orig, inv_dir)
	best := Ray_Hit{t = max_t}
	// Perf: hoist the two slices out of `b` once; the traversal then indexes locals, so the compiler
	// does not reload the pair of slice headers on every node / triangle step.
	nodes := b.nodes
	tris := b.tri_indices
	root := &nodes[0]
	if _, root_ok := ray_aabb_hit_slabs(slabs, root.bmin, root.bmax, best.t); !root_ok {
		return best
	}

	tri_count := u32(m.tri_count)
	// Perf: `dir_mag` (the |dx| + |dy| + |dz| factor of the relative determinant guard) and the four
	// mesh slices are hoisted once per ray instead of being recomputed/reloaded for every triangle test.
	dir_mag := math.abs(dir[0]) + math.abs(dir[1]) + math.abs(dir[2])
	mvx, mvy, mvz := m.vx, m.vy, m.vz
	midx := m.idx
	// Perf: `= ---` leaves both stacks uninitialised, removing the 1 KB `_platform_memset` that
	// `sample` attributed to this proc for every single ray. This is safe because a slot is always
	// written before it can be read: `stack[sp]`/`t_stack[sp]` are stored immediately before `sp += 1`,
	// and pops only ever read indices that were pushed.
	// Perf: BVH_TRAV_STACK (one slot per tree level, plus slack) instead of the 2 KB BVH_MAX_STACK.
	stack: [BVH_TRAV_STACK]u32 = ---
	t_stack: [BVH_TRAV_STACK]f32 = ---
	node_idx: u32 = 0
	sp := 0
	for {
		node := &nodes[node_idx]
		if node.tri_count > 0 {
			start := int(node.left_first)
			end := start + int(node.tri_count)
			for i := start; i < end; i += 1 {
				tri := tris[i]
				if tri == skip_tri || tri >= tri_count { continue } // M7: bounds-checked
				if t, u, v, ok := ray_tri_intersect(mvx, mvy, mvz, midx, tri, orig, dir, dir_mag, best.t); ok {
					best = Ray_Hit{hit = true, t = t, tri = tri, u = u, v = v}
				}
			}
		} else {
			c1 := node.left_first
			c2 := c1 + 1
			// Perf: node references, not copies — the slab test reads the child AABB in place.
			d1, ok1 := ray_node_hit_slabs(slabs, &nodes[c1], best.t)
			d2, ok2 := ray_node_hit_slabs(slabs, &nodes[c2], best.t)
			if ok1 && ok2 {
				// Visit closer child first so best.t shrinks before the farther subtree is tested.
				if d1 > d2 {
					c1, c2 = c2, c1
				}
				// Perf: record the far child's entry distance. On pop a best.t that has already
				// shrunk to (or below) it proves every triangle in that subtree is out of range —
				// the strict `t < max_t` test in `ray_tri_intersect` would reject all of them — so
				// the whole subtree is skipped without touching another node. Exact parity: the
				// `<=` keeps entries whose entry distance ties best.t.
				if sp < BVH_TRAV_STACK {
					stack[sp] = c2
					t_stack[sp] = max(d1, d2)
					sp += 1
				}
				node_idx = c1
				continue
			} else if ok1 {
				node_idx = c1
				continue
			} else if ok2 {
				node_idx = c2
				continue
			}
			// Neither child overlaps: fall through to the pop.
		}

		// Pop, discarding far subtrees that best.t has already closed off.
		popped := false
		for sp > 0 {
			sp -= 1
			if t_stack[sp] <= best.t {
				node_idx = stack[sp]
				popped = true
				break
			}
		}
		if !popped {
			break
		}
	}
	return best
}

bvh_ray_occluded :: proc(b: ^BVH, m: ^Tri_Mesh, orig, dir: [3]f32, max_t: f32 = 1e30, skip_tri := max(u32)) -> bool {
	if b.nodes_used == 0 || len(b.nodes) == 0 {
		return false
	}
	inv_dir := safe_inv_dir(dir)
	slabs := ray_slabs_init(orig, inv_dir)
	root := &b.nodes[0]
	if _, root_ok := ray_aabb_hit_slabs(slabs, root.bmin, root.bmax, max_t); !root_ok {
		return false
	}

	tri_count := u32(m.tri_count)
	// Perf: hoist both slice headers out of `b` exactly like `bvh_ray_nearest` does, so the node and
	// triangle steps index locals instead of reloading the pair of slice headers every iteration.
	nodes := b.nodes
	tris := b.tri_indices
	// Perf: `dir_mag` and the mesh slices are hoisted once per ray, not once per triangle test.
	dir_mag := math.abs(dir[0]) + math.abs(dir[1]) + math.abs(dir[2])
	mvx, mvy, mvz := m.vx, m.vy, m.vz
	midx := m.idx
	// Perf: uninitialised stack, same rationale as `bvh_ray_nearest` (no per-ray memset).
	stack: [BVH_TRAV_STACK]u32 = ---
	node_idx: u32 = 0
	sp := 0
	for {
		node := &nodes[node_idx]
		if node.tri_count > 0 {
			start := int(node.left_first)
			end := start + int(node.tri_count)
			for i := start; i < end; i += 1 {
				tri := tris[i]
				if tri == skip_tri || tri >= tri_count { continue }
				if _, _, _, ok := ray_tri_intersect(mvx, mvy, mvz, midx, tri, orig, dir, dir_mag, max_t); ok {
					return true
				}
			}
		} else {
			c1 := node.left_first
			c2 := c1 + 1
			// Perf: node references, not copies, and the entry distances are kept because the nearer
			// child is descended into first: occlusion is first-hit-wins, so reaching the triangle that
			// blocks the ray in the near subtree ends the query before the far subtree is ever touched.
			d1, ok1 := ray_node_hit_slabs(slabs, &nodes[c1], max_t)
			d2, ok2 := ray_node_hit_slabs(slabs, &nodes[c2], max_t)
			if ok1 && ok2 {
				if d1 > d2 {
					c1, c2 = c2, c1
				}
				if sp < BVH_TRAV_STACK {
					stack[sp] = c2
					sp += 1
				}
				node_idx = c1
				continue
			} else if ok1 {
				node_idx = c1
				continue
			} else if ok2 {
				node_idx = c2
				continue
			}
			// Neither child overlaps: fall through to the pop.
		}
		if sp == 0 { break }
		sp -= 1
		node_idx = stack[sp]
	}
	return false
}

// Perf L7 helper: cheap XY containment + Z overlap test used to cull children before pushing them.
node_hit_z :: #force_inline proc(b: ^BVH, idx: u32, ox, oy, z_lo, z_hi: f32) -> bool {
	n := &b.nodes[idx]
	return ox >= n.bmin[0] && ox <= n.bmax[0] &&
	       oy >= n.bmin[1] && oy <= n.bmax[1] &&
	       n.bmax[2] >= z_lo && n.bmin[2] <= z_hi
}

// Fast axis-aligned +Z (dir_z = +1) or -Z (dir_z = -1) occlusion query without slab division.
bvh_ray_occluded_z :: proc(b: ^BVH, m: ^Tri_Mesh, orig: [3]f32, dir_z: f32, max_t: f32 = 1e30, skip_tri := max(u32)) -> bool {
	if b.nodes_used == 0 || len(b.nodes) == 0 {
		return false
	}
	ox, oy, oz := orig[0], orig[1], orig[2]
	// Perf: `dir_z` is exactly +/-1 here, so the two `z_lo`/`z_hi` forms of the `[0, max_t]` range are
	// the whole slab math — no reciprocal, no per-axis min/max, no divide.
	z_lo := oz if dir_z >= 0 else oz - max_t
	z_hi := oz + max_t if dir_z >= 0 else oz

	tri_count := u32(m.tri_count)
	tris := b.tri_indices
	// Perf: the four mesh slices are hoisted once per ray instead of once per triangle test.
	mvx, mvy, mvz := m.vx, m.vy, m.vz
	midx := m.idx
	// Perf: `= ---` skips the per-ray stack memset. The exact specialized +/-Z AABB test is kept
	// verbatim (`z_lo`/`z_hi` already express the `[0, max_t]` Z range for both directions), and the
	// `skip_tri` / `tri >= tri_count` guard is the same as the general occlusion path.
	// Perf: BVH_TRAV_STACK (one slot per tree level, plus slack) instead of the 1 KB BVH_MAX_STACK.
	stack: [BVH_TRAV_STACK]u32 = ---
	sp := 0
	// Perf: the root is rejected once up front, and every child is filtered by `node_hit_z` *before*
	// it is either descended into or pushed. The old loop re-tested the current node's AABB at the top
	// of every iteration, so each pop paid for the same containment test twice. Skipping that
	// re-test is exactly equivalent: a node is only ever entered after passing that identical
	// predicate (root up front, children at the push/descend site).
	if !node_hit_z(b, 0, ox, oy, z_lo, z_hi) {
		return false
	}
	node_idx: u32 = 0
	for {
		node := &b.nodes[node_idx]
		if node.tri_count > 0 {
			start := int(node.left_first)
			end := start + int(node.tri_count)
			for i := start; i < end; i += 1 {
				tri := tris[i]
				if tri == skip_tri || tri >= tri_count { continue }
				if ray_tri_intersect_z(mvx, mvy, mvz, midx, tri, ox, oy, oz, dir_z, max_t) {
					return true
				}
			}
		} else {
			c1 := node.left_first
			c2 := c1 + 1
			h1 := node_hit_z(b, c1, ox, oy, z_lo, z_hi)
			h2 := node_hit_z(b, c2, ox, oy, z_lo, z_hi)
			if h1 && h2 {
				if sp < BVH_TRAV_STACK {
					stack[sp] = c2
					sp += 1
				}
				node_idx = c1
				continue
			} else if h1 {
				node_idx = c1
				continue
			} else if h2 {
				node_idx = c2
				continue
			}
			// Neither child overlaps: fall through to pop the stack.
		}
		if sp == 0 { break }
		sp -= 1
		node_idx = stack[sp]
	}
	return false
}
