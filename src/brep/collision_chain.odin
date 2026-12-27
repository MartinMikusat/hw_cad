package brep

import "hwcad:mesh"

// Role: Kinematic multi-link self-collision screening for articulated assemblies.
// Wiring: Reuses solve_kinematic_fk (mates.odin) for world poses, transform_mesh (patterns.odin) for
// posed link geometry, and mesh.bvh_interference (mesh/interference.odin) for exact dual-BVH
// triangle-triangle SAT. Every link mesh is transformed and BVH-built exactly once, so an n-link
// chain pays O(n) builds and O(n^2) cheap AABB tests instead of O(n^2) builds.
//
// Precision: the broad phase is an exact world-AABB reject on the posed meshes; the narrow phase is
// f64 SAT with the scale-relative epsilon chosen inside mesh.bvh_interference. AABB rejections are
// conservative, so a pair reported as clear is always clear.

// Per link pair saturation. Two fully interpenetrating meshes stop counting here so a degenerate
// link cannot exhaust memory or time; `intersect_tris` then reports the cap.
CHAIN_COLLISION_MAX_PAIRS :: 4096

Chain_Collision_Pair :: struct {
	link_a:         int,
	link_b:         int,
	intersect_tris: int, // clashing triangle pairs, saturated at CHAIN_COLLISION_MAX_PAIRS
}

Chain_Collision_Report :: struct {
	checked_pairs: int, // link pairs that survived adjacency/empty filtering (before the AABB test)
	colliding:     []Chain_Collision_Pair, // caller owns; call chain_collision_report_destroy
}

// chain_collision_report_destroy releases the pair slice. Pass the same allocator that produced the
// report: the slice carries no allocator of its own, and a mismatch would free with the wrong one.
// Safe on a zero report and idempotent.
chain_collision_report_destroy :: proc(r: ^Chain_Collision_Report, allocator := context.allocator) {
	if r == nil || allocator.procedure == nil { return }
	pairs := r.colliding
	r^ = {}
	delete(pairs, allocator)
}

// chain_posed_aabb_overlap is the broad phase: an inclusive overlap test on the posed mesh bounds.
// Touching boxes count as overlapping so the exact narrow phase makes the final call.
@(private = "file")
chain_posed_aabb_overlap :: proc(a: ^mesh.Tri_Mesh, b: ^mesh.Tri_Mesh) -> bool {
	for i in 0 ..< 3 {
		if a.bounds_min[i] > b.bounds_max[i] || b.bounds_min[i] > a.bounds_max[i] {
			return false
		}
	}
	return true
}

// chain_exact_pairs counts the clashing triangle pairs of two posed links. The result is saturated
// at `limit` so a garbage link cannot grow the buffer without bound.
@(private = "file")
chain_exact_pairs :: proc(
	mesh_a: ^mesh.Tri_Mesh,
	bvh_a: ^mesh.BVH,
	mesh_b: ^mesh.Tri_Mesh,
	bvh_b: ^mesh.BVH,
	limit: int,
	allocator: type_of(context.allocator),
) -> (count: int) {
	res := mesh.bvh_interference(bvh_a, mesh_a, bvh_b, mesh_b, [3]f32{0, 0, 0}, limit, 0.0, allocator)
	count = len(res.pairs)
	mesh.interference_destroy(&res)
	return count
}

// check_kinematic_chain_collisions poses each link mesh by its FK world transform and reports the
// link pairs whose triangles actually clash. `ignore_adjacent` drops pairs joined by a joint
// (parent/child), which always touch at the joint origin. Nil links and links without triangles
// take part in no pair. Error messages have static storage and name the concrete fix.
check_kinematic_chain_collisions :: proc(
	link_meshes: []^mesh.Tri_Mesh,
	joints: []Joint_Spec,
	ignore_adjacent := true,
	allocator := context.allocator,
) -> (report: Chain_Collision_Report, err_msg: string, ok: bool) {
	n := len(link_meshes)
	// One incoming joint per link is exactly the FK contract, so a count mismatch is the same typed
	// error the solver would raise, just before any geometry work.
	if len(joints) != n {
		return {}, "Joint count must equal link mesh count: supply one incoming joint per link", false
	}

	world, fk_msg, solved := solve_kinematic_fk(n, joints, allocator)
	if !solved {
		return {}, fk_msg, false
	}
	defer delete(world, allocator)

	if n < 2 {
		return report, "", true
	}

	// Posed copies and per-link BVHs, both released through their own destroy procs so a mid-build
	// failure cannot leak. mesh_destroy/bvh_destroy tolerate zero values.
	posed := make([]mesh.Tri_Mesh, n, allocator)
	defer {
		for &m in posed { mesh.mesh_destroy(&m) }
		delete(posed, allocator)
	}
	bvhs := make([]mesh.BVH, n, allocator)
	defer {
		for &b in bvhs { mesh.bvh_destroy(&b) }
		delete(bvhs, allocator)
	}

	for src, i in link_meshes {
		if src == nil || src.tri_count <= 0 || len(src.vx) == 0 {
			continue // empty or missing link participates in no pair
		}
		if !mat4_is_finite(world[i]) {
			return {}, "Kinematic pose is not finite: reduce joint translations or rotate by a finite angle", false
		}
		posed[i] = transform_mesh(src, world[i], allocator)
		if posed[i].tri_count > 0 {
			bvhs[i] = mesh.bvh_build(&posed[i], allocator)
		}
	}

	// parent_of[child] = parent for joint-connected links; -1 means "no parent link". A pair is
	// adjacent when either link is the other's parent, which is O(1) per pair.
	parent_of := make([]int, n, allocator)
	defer delete(parent_of, allocator)
	for &p in parent_of { p = -1 }
	if ignore_adjacent {
		for &j in joints {
			if j.parent_idx >= 0 {
				parent_of[j.child_idx] = j.parent_idx
			}
		}
	}

	hits := make([dynamic]Chain_Collision_Pair, 0, 8, allocator)
	defer {
		if !ok { delete(hits) }
	}

	for i in 0 ..< n {
		if len(bvhs[i].nodes) == 0 { continue }
		for k in i + 1 ..< n {
			if len(bvhs[k].nodes) == 0 { continue }
			if ignore_adjacent && (parent_of[i] == k || parent_of[k] == i) { continue }
			report.checked_pairs += 1
			if !chain_posed_aabb_overlap(&posed[i], &posed[k]) { continue }
			count := chain_exact_pairs(&posed[i], &bvhs[i], &posed[k], &bvhs[k], CHAIN_COLLISION_MAX_PAIRS, allocator)
			if count == 0 { continue }
			append(&hits, Chain_Collision_Pair{link_a = i, link_b = k, intersect_tris = count})
		}
	}

	report.colliding = hits[:]
	return report, "", true
}
