package brep

import "core:math"
import "core:mem"

// Role: Damped-least-squares (Levenberg-Marquardt) inverse kinematics layered directly on
//       solve_kinematic_fk: 3-DOF position targets, central-difference Jacobian, 3x3 normal
//       equations, adaptive step backtracking, and per-joint limit clamping.
// Wiring: Consumes mates.odin Joint_Spec/Mat4_F64/solve_kinematic_fk; feeds desktop task-space
//        posing and the MCP joint-solve tools. Callers own IK_Result.joint_values.

IK_Options :: struct {
	max_iters:  int, // default 64
	pos_tol_mm: f64, // default 1e-3
	damping:    f64, // Levenberg-Marquardt lambda, default 5.0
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

// Non-positive or non-finite options fall back to the documented defaults, and the step scale
// stays inside (0, 1] so a single iteration can never overshoot the whole residual.
@(private = "file")
ik_tuned_options :: proc(opts: IK_Options) -> IK_Options {
	o := opts
	if o.max_iters <= 0 { o.max_iters = DEFAULT_IK_OPTIONS.max_iters }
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

// World translation of the target link, recomputed from scratch so every call sees the current
// joint values. The FK world slice is released immediately; only the 3x1 position escapes.
@(private = "file")
ik_forward_pos :: proc(num_links: int, joints: []Joint_Spec, link_idx: int, allocator: mem.Allocator) -> (p: [3]f64, ok: bool) {
	if link_idx < 0 || link_idx >= num_links { return {}, false }
	world, _, solved := solve_kinematic_fk(num_links, joints, allocator)
	if !solved { return {}, false }
	defer delete(world, allocator)
	w := world[link_idx]
	p = {w.m[0][3], w.m[1][3], w.m[2][3]}
	return p, asm_triple_finite(p)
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

// Exact 3x3 solve with partial pivoting; a near-zero pivot means the damped system is still
// singular, so the caller stops instead of returning a poisoned step.
@(private = "file")
ik_solve3 :: proc(a_in: [3][3]f64, b_in: [3]f64) -> (x: [3]f64, ok: bool) {
	a := a_in
	b := b_in
	for col := 0; col < 3; col += 1 {
		pivot := col
		best := abs(a[col][col])
		for row := col + 1; row < 3; row += 1 {
			if v := abs(a[row][col]); v > best {
				best = v
				pivot = row
			}
		}
		if !asm_finite(best) || best < 1e-14 { return {}, false }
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

	// Validate topology (cycles, bounds, duplicates) and every joint transform up front so the
	// solver never iterates on a chain that cannot produce a pose.
	world0, fk_msg, chain_ok := solve_kinematic_fk(num_links, work, allocator)
	if !chain_ok { return {}, fk_msg, false }
	delete(world0, allocator)

	m := 0
	for &j in work {
		if j.kind != .Fixed { m += 1 }
	}

	jac := make([][3]f64, m, allocator)
	defer delete(jac, allocator)
	dq := make([]f64, m, allocator)
	defer delete(dq, allocator)
	q_old := make([]f64, m, allocator)
	defer delete(q_old, allocator)

	k := 0
	for &j in work {
		if j.kind == .Fixed { continue }
		q_old[k] = ik_joint_value(&j)
		k += 1
	}

	// Convergence is tested before any update, so an already-solved pose reports iters = 0.
	for iter := 0; iter < o.max_iters; iter += 1 {
		p, pose_ok := ik_forward_pos(num_links, work, target_link_idx, allocator)
		if !pose_ok { return {}, "Forward kinematics failed during solve: check joint values", false }
		delta := target_pos_mm - p
		err := ik_norm(delta)
		if !asm_finite(err) { return {}, "Residual overflow: reduce link scales", false }
		if err <= o.pos_tol_mm {
			res.converged = true
			break
		}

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
				p_plus, ok_plus := ik_forward_pos(num_links, work, target_link_idx, allocator)
				ik_joint_assign(&j, minus)
				p_minus, ok_minus := ik_forward_pos(num_links, work, target_link_idx, allocator)
				ik_joint_assign(&j, base)
				if ok_plus && ok_minus { jac[col] = (p_plus - p_minus) / denom }
			}
			col += 1
		}

		// Damped normal equations: (J J^T + lambda^2 I) y = e, then dq = J^T y.
		lambda2 := o.damping*o.damping
		a: [3][3]f64
		for i := 0; i < 3; i += 1 {
			for jj := 0; jj < 3; jj += 1 {
				s := 0.0
				for c in jac { s += c[i]*c[jj] }
				a[i][jj] = s
			}
			a[i][i] += lambda2
		}
		y, lin_ok := ik_solve3(a, delta)
		if !lin_ok { break }
		for c, i in jac {
			dq[i] = c[0]*y[0] + c[1]*y[1] + c[2]*y[2]
		}

		// Adaptive backtracking: halve the step up to four times while the residual grows.
		step := o.step_size
		accepted := false
		for attempt := 0; attempt < 5; attempt += 1 {
			ik_apply_step(work, q_old, dq, step)
			p_try, try_ok := ik_forward_pos(num_links, work, target_link_idx, allocator)
			if try_ok {
				err_try := ik_norm(target_pos_mm - p_try)
				if asm_finite(err_try) && err_try < err {
					accepted = true
					break
				}
			}
			ik_restore(work, q_old)
			step *= 0.5
		}
		if !accepted { break }
		res.iters = iter + 1

		// Re-seed the restore point from the accepted (post-clamp) configuration.
		k = 0
		for &j in work {
			if j.kind == .Fixed { continue }
			q_old[k] = ik_joint_value(&j)
			k += 1
		}
	}

	p_final, final_ok := ik_forward_pos(num_links, work, target_link_idx, allocator)
	if !final_ok { return {}, "Forward kinematics failed after solve", false }
	final_err := ik_norm(target_pos_mm - p_final)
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
