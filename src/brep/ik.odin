package brep

import "core:math"

// Role: Position-only damped-least-squares (Levenberg-Marquardt) inverse kinematics: a 3-DOF
//       translation target for one link, central-difference Jacobian, 3x3 normal equations,
//       adaptive step backtracking, and per-joint limit clamping. Orientation is not solved.
// Wiring: Consumes mates.odin Joint_Spec/Mat4_F64/mate_build_graph/joint_local_transform and
//        evaluates poses in place; feeds desktop task-space posing and the MCP joint-solve tools.
//        Callers own IK_Result.joint_values.

// Hard ceiling on solver iterations, so a hostile or default-drifting options struct can never
// stall a UI frame or a batch tool call.
IK_MAX_ITERS :: 1024

// Largest single-iteration motion committed to one joint. A near-singular damped step can
// otherwise propose metres of travel or a whole radian of rotation in one go.
IK_MAX_STEP_RAD :: 0.5
IK_MIN_STEP_MM :: 50.0

IK_Options :: struct {
	max_iters:  int, // default 128, clamped to IK_MAX_ITERS
	pos_tol_mm: f64, // default 1e-3
	damping:    f64, // relative Levenberg-Marquardt lambda, default 1.0
	step_size:  f64, // max per-iteration scale in (0, 1], default 1.0
	fd_eps:     f64, // finite-difference perturbation (rad or mm), default 1e-5
}

DEFAULT_IK_OPTIONS :: IK_Options{
	max_iters  = 128,
	pos_tol_mm = 1e-3,
	damping    = 1.0,
	step_size  = 1.0,
	fd_eps     = 1e-5,
}

IK_Result :: struct {
	converged:    bool,
	iters:        int,
	err_mm:       f64,
	// Caller owns this slice when len > 0. For Revolute/Cylindrical holds angle_rad;
	// for Prismatic holds offset_mm; for Fixed holds 0.
	joint_values: []f64,
}

@(private = "file")
ik_norm :: proc(v: [3]f64) -> f64 {
	return math.sqrt(v[0]*v[0] + v[1]*v[1] + v[2]*v[2])
}

// Non-positive or non-finite options fall back to the documented defaults, the iteration count is
// capped at IK_MAX_ITERS, and the step scale stays inside (0, 1] so a single iteration can never
// overshoot the whole residual.
@(private = "file")
ik_tuned_options :: proc(opts: IK_Options) -> IK_Options {
	o := opts
	if o.max_iters <= 0 { o.max_iters = DEFAULT_IK_OPTIONS.max_iters }
	if o.max_iters > IK_MAX_ITERS { o.max_iters = IK_MAX_ITERS }
	if !asm_finite(o.pos_tol_mm) || o.pos_tol_mm <= 0 { o.pos_tol_mm = DEFAULT_IK_OPTIONS.pos_tol_mm }
	if !asm_finite(o.damping) || o.damping <= 0 { o.damping = DEFAULT_IK_OPTIONS.damping }
	if !asm_finite(o.step_size) || o.step_size <= 0 { o.step_size = DEFAULT_IK_OPTIONS.step_size }
	if o.step_size > 1 { o.step_size = 1 }
	if !asm_finite(o.fd_eps) || o.fd_eps <= 0 { o.fd_eps = DEFAULT_IK_OPTIONS.fd_eps }
	return o
}

@(private = "file")
ik_joint_value :: proc(j: ^Joint_Spec) -> (v: f64) {
	switch j.kind {
	case .Prismatic:
		v = j.offset_mm
	case .Fixed:
		v = 0
	case .Revolute, .Cylindrical:
		v = j.angle_rad
	}
	return v
}

@(private = "file")
ik_joint_assign :: proc(j: ^Joint_Spec, v: f64) {
	switch j.kind {
	case .Prismatic:
		j.offset_mm = v
	case .Fixed:
		return
	case .Revolute, .Cylindrical:
		j.angle_rad = v
	}
}

@(private = "file")
ik_limited :: proc(j: ^Joint_Spec) -> bool {
	return j.limit_max > j.limit_min
}

@(private = "file")
ik_clamped :: proc(j: ^Joint_Spec, v: f64) -> f64 {
	if ik_limited(j) { return clamp(v, j.limit_min, j.limit_max) }
	return v
}

// Translation column of a world pose.
@(private = "file")
ik_world_pos :: proc(w: Mat4_F64) -> [3]f64 {
	return {w.m[0][3], w.m[1][3], w.m[2][3]}
}

// Poses the whole chain into caller-owned scratch using a topological order that was validated
// once up front. No allocation happens here, so the solver can call it several times per
// iteration (Jacobian probes, backtracking) without heap churn.
@(private = "file")
ik_fk_with_order :: proc(joints: []Joint_Spec, order: []int, world: []Mat4_F64) -> bool {
	if len(order) == 0 || len(world) < len(order) { return false }
	// `order` is topological, so a parent's world pose always precedes its child.
	for idx in order {
		if idx < 0 || idx >= len(joints) { return false }
		j := &joints[idx]
		if j.child_idx < 0 || j.child_idx >= len(world) { return false }
		local, valid := joint_local_transform(j)
		if !valid { return false }
		if j.parent_idx == -1 {
			world[j.child_idx] = local
		} else {
			if j.parent_idx < 0 || j.parent_idx >= len(world) { return false }
			world[j.child_idx] = mat4_mul(world[j.parent_idx], local)
			if !mat4_is_finite(world[j.child_idx]) { return false }
		}
	}
	return true
}

// Caps one damped-least-squares step before it reaches the joints. Rotating kinds are limited to
// IK_MAX_STEP_RAD and prismatic travel to half the remaining residual distance (never below
// IK_MIN_STEP_MM), which keeps a singular pose from demanding metres in a single iteration.
@(private = "file")
ik_clamp_joint_step :: proc(kind: Joint_Kind, v: f64, target_dist_mm: f64) -> f64 {
	if !asm_finite(v) { return 0 }
	if kind == .Prismatic {
		lim := max(IK_MIN_STEP_MM, 0.5*max(target_dist_mm, 0))
		return clamp(v, -lim, lim)
	}
	return clamp(v, -IK_MAX_STEP_RAD, IK_MAX_STEP_RAD)
}

// Applies q = clamp(q_old + scale * dq). Limits are honored per joint, using mm for prismatic
// travel and radians for the rotating kinds, matching joint_local_transform.
@(private = "file")
ik_apply_step :: proc(work: []Joint_Spec, q_old: []f64, dq: []f64, scale: f64) {
	k := 0
	for &j in work {
		if j.kind == .Fixed { continue }
		if k >= len(dq) || k >= len(q_old) { break }
		ik_joint_assign(&j, ik_clamped(&j, q_old[k] + scale*dq[k]))
		k += 1
	}
}

@(private = "file")
ik_restore :: proc(work: []Joint_Spec, q_old: []f64) {
	k := 0
	for &j in work {
		if j.kind == .Fixed { continue }
		if k >= len(q_old) { break }
		ik_joint_assign(&j, q_old[k])
		k += 1
	}
}

// Exact 3x3 solve with partial pivoting. The singularity test is relative to the largest matrix
// entry, so a well-conditioned system in mm^2 units is not mistaken for a singular one (and a
// genuinely collapsed one is still rejected) regardless of the chain's scale.
@(private = "file")
ik_solve3 :: proc(a_in: [3][3]f64, b_in: [3]f64) -> (x: [3]f64, ok: bool) {
	a := a_in
	b := b_in
	max_abs_a := 0.0
	for i := 0; i < 3; i += 1 {
		for j := 0; j < 3; j += 1 { max_abs_a = max(max_abs_a, abs(a[i][j])) }
	}
	if !asm_finite(max_abs_a) || max_abs_a <= 0 { return {}, false }
	pivot_tol := 1e-14 * max_abs_a
	for col := 0; col < 3; col += 1 {
		pivot := col
		best := abs(a[col][col])
		for row := col + 1; row < 3; row += 1 {
			if v := abs(a[row][col]); v > best {
				best = v
				pivot = row
			}
		}
		if !asm_finite(best) || best <= pivot_tol { return {}, false }
		if pivot != col {
			a[col], a[pivot] = a[pivot], a[col]
			b[col], b[pivot] = b[pivot], b[col]
		}
		inv := 1.0 / a[col][col]
		for row := col + 1; row < 3; row += 1 {
			f := a[row][col] * inv
			if f == 0 { continue }
			for k := col; k < 3; k += 1 { a[row][k] -= f*a[col][k] }
			b[row] -= f*b[col]
		}
	}
	x[2] = b[2] / a[2][2]
	x[1] = (b[1] - a[1][2]*x[2]) / a[1][1]
	x[0] = (b[0] - a[0][1]*x[1] - a[0][2]*x[2]) / a[0][0]
	if !asm_triple_finite(x) { return {}, false }
	return x, true
}

// Solves position-only IK for target_link_idx. The caller's joint slice is never mutated: a
// working copy receives every trial update and is released before return.
solve_kinematic_ik :: proc(
	num_links: int,
	joints: []Joint_Spec,
	target_link_idx: int,
	target_pos_mm: [3]f64,
	opts := DEFAULT_IK_OPTIONS,
	allocator := context.allocator,
) -> (res: IK_Result, err_msg: string, ok: bool) {
	if num_links <= 0 { return {}, "Link count must be positive", false }
	if target_link_idx < 0 || target_link_idx >= num_links {
		return {}, "Target link index out of bounds", false
	}
	if !asm_triple_finite(target_pos_mm) { return {}, "Target position must be finite", false }
	if len(joints) == 0 { return {}, "Joint list is empty: attach each link with one joint", false }
	o := ik_tuned_options(opts)

	work := make([]Joint_Spec, len(joints), allocator)
	defer delete(work, allocator)
	copy(work, joints)

	// Clamp the seed values so the reported joint_values always agree with the pose the caller
	// gets, even when the solver converges at iteration 0 or every backtracked step is rejected.
	for &j in work {
		if j.kind == .Fixed { continue }
		if ik_limited(&j) { ik_joint_assign(&j, ik_clamped(&j, ik_joint_value(&j))) }
	}

	m := 0
	for &j in work {
		if j.kind != .Fixed { m += 1 }
	}

	// Every scratch slice is allocated once here and reused by the pose/Jacobian evaluations
	// below, so the iteration loop itself performs no allocation.
	nodes := make([]Mate_Node, num_links, allocator)
	defer delete(nodes, allocator)
	order := make([]int, num_links, allocator)
	defer delete(order, allocator)
	world := make([]Mat4_F64, num_links, allocator)
	defer delete(world, allocator)

	jac := make([][3]f64, m, allocator)
	defer delete(jac, allocator)
	dq := make([]f64, m, allocator)
	defer delete(dq, allocator)
	q_old := make([]f64, m, allocator)
	defer delete(q_old, allocator)

	// Validate topology (cycles, bounds, duplicates) exactly once; `order` then drives every pose
	// evaluation without rebuilding the graph, and the validated pose doubles as iteration 0.
	if msg, graph_ok := mate_build_graph(num_links, work, nodes, order); !graph_ok { return {}, msg, false }
	if !ik_fk_with_order(work, order, world) {
		return {}, "Invalid joint transform: use finite values and a nonzero motion axis", false
	}
	have_pose := true // `world` currently holds the pose of the current `work` joint values

	k := 0
	for &j in work {
		if j.kind == .Fixed { continue }
		q_old[k] = ik_joint_value(&j)
		k += 1
	}

	// Convergence is tested before any update, so an already-solved pose reports iters = 0.
	for iter := 0; iter < o.max_iters; iter += 1 {
		if !have_pose {
			if !ik_fk_with_order(work, order, world) {
				return {}, "Forward kinematics failed during solve: check joint values", false
			}
			have_pose = true
		}
		p := ik_world_pos(world[target_link_idx])
		delta := target_pos_mm - p
		err := ik_norm(delta)
		if !asm_finite(err) { return {}, "Residual overflow: reduce link scales", false }
		if err <= o.pos_tol_mm {
			res.converged = true
			break
		}
		res.iters = iter + 1 // this iteration runs, whatever the solver does with its step

		// Central-difference columns; a joint pinned by its own limits contributes a zero column.
		col := 0
		for &j in work {
			if j.kind == .Fixed { continue }
			base := ik_joint_value(&j)
			plus := ik_clamped(&j, base + o.fd_eps)
			minus := ik_clamped(&j, base - o.fd_eps)
			denom := plus - minus
			jac[col] = {}
			if denom != 0 {
				ik_joint_assign(&j, plus)
				ok_plus := ik_fk_with_order(work, order, world)
				p_plus := ik_world_pos(world[target_link_idx])
				ik_joint_assign(&j, minus)
				ok_minus := ik_fk_with_order(work, order, world)
				p_minus := ik_world_pos(world[target_link_idx])
				ik_joint_assign(&j, base)
				if ok_plus && ok_minus { jac[col] = (p_plus - p_minus) / denom }
			}
			col += 1
		}
		have_pose = false // the probes above left `world` on a perturbed configuration

		// Damped normal equations: (J J^T + lambda^2 I) y = e, then dq = J^T y. lambda^2 is scaled
		// by the mean diagonal of J J^T, so the damping stays a proportional perturbation on a
		// 200 mm arm instead of vanishing (or swamping) the geometry.
		a: [3][3]f64
		for i := 0; i < 3; i += 1 {
			for jj := 0; jj < 3; jj += 1 {
				s := 0.0
				for c in jac { s += c[i]*c[jj] }
				a[i][jj] = s
			}
		}
		// Damped normal equations: scale lambda^2 as a small relative fraction of mean(diag(J J^T))
		// so default damping=1.0 stabilizes singularities without turning well-conditioned Newton steps
		// into sluggish steepest descent.
		mean_diag := (a[0][0] + a[1][1] + a[2][2]) / 3.0
		lambda2 := 1e-4 * o.damping * o.damping * max(mean_diag, 1e-12)
		for i := 0; i < 3; i += 1 { a[i][i] += lambda2 }
		y, lin_ok := ik_solve3(a, delta)
		if !lin_ok { break }

		// Compute raw DLS step dq = J^T y, then scale the ENTIRE vector uniformly if any joint
		// exceeds its per-iteration bound so the Newton descent direction is preserved.
		step_scale := 1.0
		k = 0
		for &j in work {
			if j.kind == .Fixed { continue }
			if k >= m { break }
			raw := jac[k][0]*y[0] + jac[k][1]*y[1] + jac[k][2]*y[2]
			dq[k] = raw
			clamped := ik_clamp_joint_step(j.kind, raw, err)
			if abs(raw) > 1e-12 && abs(clamped) < abs(raw) {
				step_scale = min(step_scale, abs(clamped) / abs(raw))
			}
			k += 1
		}
		if step_scale < 1.0 {
			for i := 0; i < m; i += 1 { dq[i] *= step_scale }
		}

		// Adaptive backtracking: halve the step up to four times while the residual grows.
		step := o.step_size
		accepted := false
		for attempt := 0; attempt < 5; attempt += 1 {
			ik_apply_step(work, q_old, dq, step)
			if ik_fk_with_order(work, order, world) {
				err_try := ik_norm(target_pos_mm - ik_world_pos(world[target_link_idx]))
				if asm_finite(err_try) && err_try < err {
					accepted = true
					have_pose = true
					break
				}
			}
			ik_restore(work, q_old)
			step *= 0.5
		}
		if !accepted { break }

		// Re-seed the restore point from the accepted (post-clamp) configuration.
		k = 0
		for &j in work {
			if j.kind == .Fixed { continue }
			q_old[k] = ik_joint_value(&j)
			k += 1
		}
	}

	if !have_pose {
		if !ik_fk_with_order(work, order, world) { return {}, "Forward kinematics failed after solve", false }
	}
	final_err := ik_norm(target_pos_mm - ik_world_pos(world[target_link_idx]))
	if !asm_finite(final_err) { return {}, "Residual overflow after solve", false }
	res.err_mm = final_err
	if final_err <= o.pos_tol_mm { res.converged = true }

	values := make([]f64, len(work), allocator)
	for j, i in work {
		switch j.kind {
		case .Fixed:
			values[i] = 0
		case .Prismatic:
			values[i] = j.offset_mm
		case .Revolute, .Cylindrical:
			values[i] = j.angle_rad
		}
	}
	res.joint_values = values
	return res, "", true
}

ik_result_destroy :: proc(res: ^IK_Result, allocator := context.allocator) {
	if res == nil { return }
	if len(res.joint_values) > 0 { delete(res.joint_values, allocator) }
	res^ = {}
}
