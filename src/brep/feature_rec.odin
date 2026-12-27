package brep

import "core:fmt"
import "core:math"
import "core:mem"
import "hwcad:mesh"

// Role: Topological feature recognition over any triangle mesh. Coplanar faces
//       are flood-filled from welded vertex adjacency and the remaining smooth
//       strips are fitted as cylinders (candidate axis + Kasa circle radius), so
//       the viewer can pick by feature and DFM v2 can reason about real holes
//       and bosses instead of raw triangles.
// Wiring: Reads mesh.Tri_Mesh only (from brep/features.odin,
//         brep/pattern_holes.odin or the STL importer). The caller owns the mesh
//         and destroys the returned Feature_Recognition with
//         feature_recognition_destroy; every scratch slice is freed in place, so
//         a tracking allocator reports zero leaks.

Rec_Feature_Kind :: enum u8 {
	Unknown,
	Plane,
	Cylinder_Hole,
	Cylinder_Boss,
}

Rec_Feature :: struct {
	kind:     Rec_Feature_Kind,
	area_mm2: f64,
	centroid: [3]f64,
	normal:   [3]f64, // plane normal or cylinder axis (unit)
	radius:   f64,    // cylinder fitted radius (mm)
	depth:    f64,    // cylinder axial span (mm)
	tri_count: int,
}

Feature_Recognition :: struct {
	features:  []Rec_Feature,
	tri_to_id: []int, // maps triangle index -> feature index (-1 if unassigned)
	allocator: mem.Allocator,
}

// Weld grid in quantized units per mm (micron), matching mesh.mesh_check_watertight
// so two triangles that share a vertex there share an adjacency edge here.
REC_WELD_INV :: 1000.0

// Two triangles belong to one planar face only when their centroids sit this
// close to the shared plane; f32 vertices of a tessellated cap drift by < 1e-4.
REC_COPLANAR_TOL_MM :: 1.0e-2

// Faces smaller than this (in mm^2, after summation) are slivers, not features.
REC_MIN_AREA_MM2 :: 1.0e-6

// A fitted radius at or below this is numerically meaningless.
REC_MIN_RADIUS_MM :: 1.0e-4

// Cylinder acceptance: RMS radial residual below
// min(max(REC_FIT_ABS_MM, r * REC_FIT_REL), REC_FIT_TOL_MAX_MM) and at least
// REC_MIN_COVERAGE_DEG of arc swept, so a flat rectangular facet can never
// masquerade as a bore.
REC_FIT_ABS_MM :: 0.05
REC_FIT_REL :: 0.08
REC_MIN_COVERAGE_DEG :: 90.0

// The relative tolerance alone grows without bound with the radius, so a huge
// curved panel would accept an enormous circle. Half a millimetre of radial error
// is the hard ceiling for a face that still deserves to be called a cylinder.
REC_FIT_TOL_MAX_MM :: 0.5

// Draft/cone rejection: a cone fits a circle at its mid-height with a small RMS, so
// the fitted radius is refit in the two axial halves and the drift between them may
// not exceed max(REC_TAPER_ABS_MM, REC_TAPER_REL * r). A 5 degree draft over a 20 mm
// wall already drifts ~0.9 mm, far past this gate, while a real bore drifts by ~0.
REC_TAPER_ABS_MM :: 0.05
REC_TAPER_REL :: 0.05

// Weld quantization is i32 micron, so |mm| beyond 2e6 would wrap the key and merge
// unrelated vertices; such corners are left unwelded instead.
REC_WELD_MAX_MM :: 2.0e6

// A cylinder needs at least this many triangles and a real axial span.
REC_MIN_CYL_TRIS :: 2

// Every normal of a cylinder wall is perpendicular to the axis; a mean |dot| above
// this means the strip is not cylindrical at all (a bent or twisted band).
REC_AXIAL_MAX :: 0.35

// 10 degree angular bins for the sweep-coverage test.
REC_ANGLE_BINS :: 36

// Canonical axes plus pairwise normal cross products; 20 is well past the 3 + 15
// needed by the six representative normals.
REC_MAX_AXES :: 20

REC_DEG_TO_RAD :: math.PI / 180.0

// Sentinel weld id for a triangle corner whose index escapes the vertex arrays.
REC_NO_WELD :: u32(0xFFFF_FFFF)

Rec_Key :: struct {
	x, y, z: i32,
}

Rec_Edge :: struct {
	a, b: u32,
}

Rec_Fit :: struct {
	axis:     [3]f64,
	center:   [3]f64,
	radius:   f64,
	depth:    f64,
	rms:      f64,
	max_dev:  f64,
	coverage: f64,
}

Rec_Ctx :: struct {
	m:     ^mesh.Tri_Mesh,
	nrm:   [][3]f64,
	cen:   [][3]f64,
	areas: []f64,
	pts:   [][3]f64,
	xs:    []f64,
	ys:    []f64,
	ns:    [][3]f64,
	pts_n: int, // valid point count in `pts` from the last rec_fit_region call
}

rec_dot :: proc(a, b: [3]f64) -> f64 {
	return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

rec_add :: proc(a, b: [3]f64) -> [3]f64 {
	return [3]f64{a[0] + b[0], a[1] + b[1], a[2] + b[2]}
}

rec_sub :: proc(a, b: [3]f64) -> [3]f64 {
	return [3]f64{a[0] - b[0], a[1] - b[1], a[2] - b[2]}
}

rec_scale :: proc(a: [3]f64, s: f64) -> [3]f64 {
	return [3]f64{a[0] * s, a[1] * s, a[2] * s}
}

rec_cross :: proc(a, b: [3]f64) -> [3]f64 {
	return [3]f64{
		a[1] * b[2] - a[2] * b[1],
		a[2] * b[0] - a[0] * b[2],
		a[0] * b[1] - a[1] * b[0],
	}
}

rec_len :: proc(a: [3]f64) -> f64 {
	return math.sqrt(rec_dot(a, a))
}

rec_normalize :: proc(a: [3]f64) -> ([3]f64, bool) {
	l := rec_len(a)
	if !(l > 1.0e-18) {
		return [3]f64{}, false
	}
	return rec_scale(a, 1.0 / l), true
}

// Algebraic (Kasa) circle fit: x^2 + y^2 = a*x + b*y + c solved on the 3x3 normal
// equations with partial pivoting. Centering the points first keeps the system well
// conditioned for small radii far from the origin.
rec_kasa_fit :: proc(xs, ys: []f64) -> (cx: f64, cy: f64, radius: f64, ok: bool) {
	n := min(len(xs), len(ys))
	if n < 3 {
		return 0, 0, 0, false
	}
	mx, my := 0.0, 0.0
	for i in 0 ..< n {
		mx += xs[i]
		my += ys[i]
	}
	mx /= f64(n)
	my /= f64(n)

	sxx, sxy, syy, sx, sy, sxz, syz, sz := 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0
	for i in 0 ..< n {
		x := xs[i] - mx
		y := ys[i] - my
		z := x * x + y * y
		sxx += x * x
		sxy += x * y
		syy += y * y
		sx += x
		sy += y
		sxz += x * z
		syz += y * z
		sz += z
	}

	m := [3][4]f64{
		{sxx, sxy, sx, sxz},
		{sxy, syy, sy, syz},
		{sx, sy, f64(n), sz},
	}
	for col in 0 ..< 3 {
		piv := col
		best := math.abs(m[col][col])
		for row in (col + 1) ..< 3 {
			v := math.abs(m[row][col])
			if v > best {
				best = v
				piv = row
			}
		}
		if !(best > 1.0e-12) {
			return 0, 0, 0, false // collinear points: no circle
		}
		if piv != col {
			m[col], m[piv] = m[piv], m[col]
		}
		inv := 1.0 / m[col][col]
		for row in (col + 1) ..< 3 {
			f := m[row][col] * inv
			if f == 0 {
				continue
			}
			for k in col ..< 4 {
				m[row][k] -= f * m[col][k]
			}
		}
	}

	sol: [3]f64
	for i in 0 ..< 3 {
		row := 2 - i
		acc := m[row][3]
		for k in (row + 1) ..< 3 {
			acc -= m[row][k] * sol[k]
		}
		den := m[row][row]
		if !(math.abs(den) > 1.0e-12) {
			return 0, 0, 0, false
		}
		sol[row] = acc / den
	}

	a, b, c := sol[0], sol[1], sol[2]
	ox := a * 0.5
	oy := b * 0.5
	r2 := c + ox * ox + oy * oy
	if !(r2 > 0) {
		return 0, 0, 0, false
	}
	return ox + mx, oy + my, math.sqrt(r2), true
}

// Fits a circle to the region vertices projected onto the plane perpendicular to
// `axis`, and reports the RMS radial residual, the swept angular coverage and the
// axial span. Everything the acceptance test needs comes out of this one call.
rec_fit_axis :: proc(axis: [3]f64, pts: [][3]f64, xs: []f64, ys: []f64) -> (fit: Rec_Fit, ok: bool) {
	n := len(pts)
	if n < 3 || len(xs) < n || len(ys) < n {
		return fit, false
	}
	ref := [3]f64{0.0, 0.0, 1.0}
	if math.abs(axis[2]) > 0.9 {
		ref = [3]f64{1.0, 0.0, 0.0}
	}
	u, uok := rec_normalize(rec_cross(ref, axis))
	if !uok {
		return fit, false
	}
	v := rec_cross(axis, u)

	zmin, zmax := 0.0, 0.0
	for p, i in pts {
		xs[i] = rec_dot(p, u)
		ys[i] = rec_dot(p, v)
		z := rec_dot(p, axis)
		if i == 0 {
			zmin, zmax = z, z
		} else {
			zmin = min(zmin, z)
			zmax = max(zmax, z)
		}
	}

	cx, cy, radius, cok := rec_kasa_fit(xs[:n], ys[:n])
	if !cok {
		return fit, false
	}

	sq := 0.0
	max_dev := 0.0
	hit := 0
	bins: [REC_ANGLE_BINS]bool
	for i in 0 ..< n {
		dx := xs[i] - cx
		dy := ys[i] - cy
		d := math.sqrt(dx * dx + dy * dy)
		e := d - radius
		sq += e * e
		max_dev = max(max_dev, math.abs(e))
		ang := math.atan2(dy, dx)
		bin := int((ang + math.PI) / (2.0 * math.PI) * f64(REC_ANGLE_BINS))
		bin = min(max(bin, 0), REC_ANGLE_BINS - 1)
		if !bins[bin] {
			bins[bin] = true
			hit += 1
		}
	}

	fit.axis = axis
	fit.radius = radius
	fit.depth = zmax - zmin
	fit.rms = math.sqrt(sq / f64(n))
	fit.max_dev = max_dev
	fit.coverage = f64(hit) * (360.0 / f64(REC_ANGLE_BINS))
	fit.center = rec_add(
		rec_add(rec_scale(u, cx), rec_scale(v, cy)),
		rec_scale(axis, (zmin + zmax) * 0.5),
	)
	return fit, true
}

// Refits the radius in the two axial halves of the region (split at the mid-height
// along `axis`) and reports both, so `recognize_mesh_features` can reject cones and
// drafted walls that a single mid-height circle fits suspiciously well. The scratch
// slices are reused sequentially (low half, then high half), so they only need room
// for the full region rather than twice that.
rec_taper_radii :: proc(axis: [3]f64, pts: [][3]f64, xs: []f64, ys: []f64) -> (r_lo: f64, r_hi: f64, ok: bool) {
	n := len(pts)
	if n < 6 || len(xs) < n || len(ys) < n {
		return 0, 0, false
	}
	ref := [3]f64{0.0, 0.0, 1.0}
	if math.abs(axis[2]) > 0.9 {
		ref = [3]f64{1.0, 0.0, 0.0}
	}
	u, uok := rec_normalize(rec_cross(ref, axis))
	if !uok {
		return 0, 0, false
	}
	v := rec_cross(axis, u)

	zmin, zmax := 0.0, 0.0
	for p, i in pts {
		z := rec_dot(p, axis)
		if i == 0 {
			zmin, zmax = z, z
		} else {
			zmin = min(zmin, z)
			zmax = max(zmax, z)
		}
	}
	if !(zmax - zmin > REC_MIN_RADIUS_MM) {
		return 0, 0, false
	}
	zmid := (zmin + zmax) * 0.5

	for pass in 0 ..< 2 {
		upper := pass == 1
		cnt := 0
		for p in pts {
			if (rec_dot(p, axis) > zmid) != upper {
				continue
			}
			xs[cnt] = rec_dot(p, u)
			ys[cnt] = rec_dot(p, v)
			cnt += 1
		}
		if cnt < 3 {
			return 0, 0, false // one half cannot define a circle: no verdict
		}
		_, _, rad, kok := rec_kasa_fit(xs[:cnt], ys[:cnt])
		if !kok {
			return 0, 0, false
		}
		if upper {
			r_hi = rad
		} else {
			r_lo = rad
		}
	}
	return r_lo, r_hi, true
}

// Axis candidates: the three canonical axes cover vertical/horizontal holes, and
// pairwise cross products of distinct region normals recover tilted cylinders
// (any two wall normals span the axis). Near-duplicates are skipped so the same
// axis is not refit repeatedly.
rec_axis_candidates :: proc(normals: [][3]f64, out: [][3]f64) -> int {
	n := 0
	canon := [3][3]f64{{1.0, 0.0, 0.0}, {0.0, 1.0, 0.0}, {0.0, 0.0, 1.0}}
	for c in canon {
		if n >= len(out) {
			return n
		}
		out[n] = c
		n += 1
	}
	m := len(normals)
	cnt := min(m, 6)
	if cnt < 2 {
		return n
	}
	reps: [6][3]f64
	for i in 0 ..< cnt {
		reps[i] = normals[(i * m) / cnt]
	}
	for i in 0 ..< cnt {
		for j in (i + 1) ..< cnt {
			if n >= len(out) {
				return n
			}
			cr, cok := rec_normalize(rec_cross(reps[i], reps[j]))
			if !cok {
				continue
			}
			dup := false
			for k in 0 ..< n {
				if math.abs(rec_dot(out[k], cr)) > 0.999 {
					dup = true
					break
				}
			}
			if dup {
				continue
			}
			out[n] = cr
			n += 1
		}
	}
	return n
}

// Best cylinder fit over one region: every candidate axis is refit and the one
// with the smallest RMS radial residual wins, which handles vertical bores and
// arbitrary tilted cylinders with the same code path.
rec_fit_region :: proc(ctx: ^Rec_Ctx, tris: []i32) -> (best: Rec_Fit, ok: bool) {
	if len(tris) == 0 {
		return best, false
	}
	vc := len(ctx.m.vx)
	np := 0
	for tid in tris {
		base := int(tid) * 3
		for k in 0 ..< 3 {
			if np >= len(ctx.pts) {
				return best, false
			}
			oi := ctx.m.idx[base + k]
			if oi >= u32(vc) {
				continue
			}
			i := int(oi)
			ctx.pts[np] = [3]f64{f64(ctx.m.vx[i]), f64(ctx.m.vy[i]), f64(ctx.m.vz[i])}
			np += 1
		}
	}
	if np < 3 {
		return best, false
	}
	ctx.pts_n = np
	nn := 0
	for tid in tris {
		if nn >= len(ctx.ns) {
			break
		}
		ctx.ns[nn] = ctx.nrm[int(tid)]
		nn += 1
	}

	axes: [REC_MAX_AXES][3]f64
	axis_count := rec_axis_candidates(ctx.ns[:nn], axes[:])
	best_rms := 1.0e300
	for c in 0 ..< axis_count {
		fit, fok := rec_fit_axis(axes[c], ctx.pts[:np], ctx.xs, ctx.ys)
		if !fok {
			continue
		}
		if !(fit.radius > REC_MIN_RADIUS_MM) {
			continue
		}
		if fit.rms < best_rms {
			best_rms = fit.rms
			best = fit
			ok = true
			// A real cylinder axis lands at the seed normal cross a wall normal and
			// fits with a sub-half-percent residual; no remaining candidate can beat
			// that, so stop refitting the other axes.
			if best.rms < 0.005 * best.radius {
				break
			}
		}
	}
	return best, ok
}

// Area-weighted plane aggregate: one feature per coplanar face.
rec_plane_feature :: proc(nrm: [][3]f64, cen: [][3]f64, areas: []f64, tris: []i32) -> (f: Rec_Feature) {
	total := 0.0
	navg := [3]f64{}
	cavg := [3]f64{}
	for tid in tris {
		t := int(tid)
		a := areas[t]
		total += a
		navg = rec_add(navg, rec_scale(nrm[t], a))
		cavg = rec_add(cavg, rec_scale(cen[t], a))
	}
	f.kind = .Plane
	f.area_mm2 = total
	f.tri_count = len(tris)
	if total > 0 {
		f.centroid = rec_scale(cavg, 1.0 / total)
	}
	if nn, nok := rec_normalize(navg); nok {
		f.normal = nn
	} else if len(tris) > 0 {
		f.normal = nrm[int(tris[0])]
	}
	return f
}

// Counting sort of triangle indices by region label, so every region can be walked
// as one contiguous slice instead of rescanning the mesh per region.
rec_group_by_label :: proc(labels: []i32, group_count: int, allocator: mem.Allocator) -> (offsets: []int, flat: []i32) {
	if group_count <= 0 {
		return make([]int, 1, allocator), make([]i32, 0, allocator)
	}
	offsets = make([]int, group_count + 1, allocator)
	for l in labels {
		if l >= 0 && int(l) < group_count {
			offsets[int(l) + 1] += 1
		}
	}
	for g in 0 ..< group_count {
		offsets[g + 1] += offsets[g]
	}
	total := offsets[group_count]
	flat = make([]i32, total, allocator)
	if total == 0 {
		return offsets, flat
	}
	cursor := make([]int, group_count, allocator)
	defer delete(cursor, allocator)
	for l, t in labels {
		if l >= 0 && int(l) < group_count {
			g := int(l)
			flat[offsets[g] + cursor[g]] = i32(t)
			cursor[g] += 1
		}
	}
	return offsets, flat
}

feature_recognition_destroy :: proc(fr: ^Feature_Recognition) {
	if fr == nil {
		return
	}
	if fr.allocator.procedure != nil {
		if fr.features != nil {
			delete(fr.features, fr.allocator)
		}
		if fr.tri_to_id != nil {
			delete(fr.tri_to_id, fr.allocator)
		}
	}
	fr^ = {}
}

// recognize_mesh_features segments a Tri_Mesh into connected planar faces and
// cylindrical holes/bosses:
//   1. Weld vertices on a micron grid to build triangle adjacency.
//   2. Flood-fill coplanar regions (normal agreement plus distance from the plane
//      the region was seeded with, so a curved panel cannot creep across the whole
//      surface one tolerance step at a time).
//   3. Flood-fill smooth strips over the whole mesh (normal deviation below
//      smooth_deg) and fit each one as a cylinder; a strip that fits wins over the
//      planar facets it contains, so a tessellated bore is one hole and not 48
//      flat facets.
//   4. Strips that refuse a cylindrical fit fall back to their planar faces.
// Holes vs bosses come from the sign of the area-weighted dot between the surface
// normal and the outward radial direction from the fitted axis.
recognize_mesh_features :: proc(
	m: ^mesh.Tri_Mesh,
	planar_deg := 2.0,
	smooth_deg := 30.0,
	allocator := context.allocator,
) -> Feature_Recognition {
	fr := Feature_Recognition{allocator = allocator}
	if m == nil || m.tri_count <= 0 {
		return fr
	}
	tc := m.tri_count
	vc := len(m.vx)
	if vc <= 0 || len(m.vy) < vc || len(m.vz) < vc || len(m.idx) < tc * 3 {
		return fr
	}

	cos_planar := math.cos(min(max(planar_deg, 0.0), 179.0) * REC_DEG_TO_RAD)
	// A smooth strip must be at least as permissive as a planar face, otherwise a
	// cylinder wall that is only 1 degree away from flat would be split into
	// planar regions and never reach the circle fit.
	smooth_used := max(smooth_deg, planar_deg)
	cos_smooth := math.cos(min(max(smooth_used, 0.0), 179.0) * REC_DEG_TO_RAD)

	nrm := make([][3]f64, tc, allocator)
	defer delete(nrm, allocator)
	cen := make([][3]f64, tc, allocator)
	defer delete(cen, allocator)
	areas := make([]f64, tc, allocator)
	defer delete(areas, allocator)

	// --- per-triangle geometry: reuse the mesh's cached SoA when it is complete,
	// otherwise recompute, so importers that already derived it pay nothing.
	if len(m.nx) == tc && len(m.ny) == tc && len(m.nz) == tc &&
	   len(m.cx) == tc && len(m.cy) == tc && len(m.cz) == tc && len(m.tri_area) == tc {
		for t in 0 ..< tc {
			nrm[t] = [3]f64{f64(m.nx[t]), f64(m.ny[t]), f64(m.nz[t])}
			cen[t] = [3]f64{f64(m.cx[t]), f64(m.cy[t]), f64(m.cz[t])}
			areas[t] = f64(m.tri_area[t])
		}
	} else {
		for t in 0 ..< tc {
			oi0 := m.idx[t * 3 + 0]
			oi1 := m.idx[t * 3 + 1]
			oi2 := m.idx[t * 3 + 2]
			if oi0 >= u32(vc) || oi1 >= u32(vc) || oi2 >= u32(vc) {
				continue
			}
			i0, i1, i2 := int(oi0), int(oi1), int(oi2)
			p0 := [3]f64{f64(m.vx[i0]), f64(m.vy[i0]), f64(m.vz[i0])}
			p1 := [3]f64{f64(m.vx[i1]), f64(m.vy[i1]), f64(m.vz[i1])}
			p2 := [3]f64{f64(m.vx[i2]), f64(m.vy[i2]), f64(m.vz[i2])}
			cr := rec_cross(rec_sub(p1, p0), rec_sub(p2, p0))
			cl := rec_len(cr)
			areas[t] = cl * 0.5
			if cl > 1.0e-18 {
				nrm[t] = rec_scale(cr, 1.0 / cl)
			}
			cen[t] = rec_scale(rec_add(rec_add(p0, p1), p2), 1.0 / 3.0)
		}
	}

	// --- micron-grid weld, so independently stored corners become one vertex
	weld := make([]u32, tc * 3, allocator)
	defer delete(weld, allocator)
	keys := make(map[Rec_Key]u32, tc * 3 + 1, allocator)
	weld_count: u32 = 0
	for t in 0 ..< tc {
		for k in 0 ..< 3 {
			oi := m.idx[t * 3 + k]
			slot := t * 3 + k
			if oi >= u32(vc) {
				weld[slot] = REC_NO_WELD
				continue
			}
			i := int(oi)
			// Reject non-finite coordinates and coordinates whose micron key would wrap i32:
			// otherwise abs(NaN) > limit evaluates false and i32(NaN) welds to {0, 0, 0}.
			pv := [3]f64{f64(m.vx[i]), f64(m.vy[i]), f64(m.vz[i])}
			if math.is_nan(pv[0]) || math.is_inf(pv[0], 0) ||
			   math.is_nan(pv[1]) || math.is_inf(pv[1], 0) ||
			   math.is_nan(pv[2]) || math.is_inf(pv[2], 0) ||
			   math.abs(pv[0]) > REC_WELD_MAX_MM || math.abs(pv[1]) > REC_WELD_MAX_MM || math.abs(pv[2]) > REC_WELD_MAX_MM {
				weld[slot] = REC_NO_WELD
				continue
			}
			key := Rec_Key{
				x = i32(math.round(pv[0] * REC_WELD_INV)),
				y = i32(math.round(pv[1] * REC_WELD_INV)),
				z = i32(math.round(pv[2] * REC_WELD_INV)),
			}
			if id, found := keys[key]; found {
				weld[slot] = id
			} else {
				weld[slot] = weld_count
				keys[key] = weld_count
				weld_count += 1
			}
		}
	}
	// The key table is dead once every corner has an id; releasing it here instead of
	// at scope exit keeps the peak footprint at one map rather than map + adjacency.
	delete(keys)
	keys = nil

	// --- triangle adjacency through shared welded edges
	neigh := make([][3]i32, tc, allocator)
	defer delete(neigh, allocator)
	for t in 0 ..< tc {
		neigh[t] = [3]i32{-1, -1, -1}
	}
	rec_link_neighbour :: proc(slot: ^[3]i32, tri: i32) {
		for i in 0 ..< 3 {
			if slot[i] < 0 {
				slot[i] = tri
				return
			}
		}
	}
	edges := make(map[Rec_Edge]i32, tc * 2 + 1, allocator)
	for t in 0 ..< tc {
		for k in 0 ..< 3 {
			a := weld[t * 3 + k]
			b := weld[t * 3 + (k + 1) % 3]
			if a == REC_NO_WELD || b == REC_NO_WELD || a == b {
				continue
			}
			e := Rec_Edge{a, b} if a < b else Rec_Edge{b, a}
			if other, found := edges[e]; found {
				rec_link_neighbour(&neigh[t], other)
				rec_link_neighbour(&neigh[int(other)], i32(t))
				delete_key(&edges, e)
			} else {
				edges[e] = i32(t)
			}
		}
	}
	// Unmatched edges remaining after pairing indicate an open shell: volume sign is meaningless then.
	mesh_is_closed := len(edges) == 0 && tc > 0
	// Adjacency is fully materialized now; drop the half-edge table so the flood
	// fills and fits run with only the per-triangle arrays resident.
	delete(edges)
	edges = nil

	stack := make([]i32, tc, allocator)
	defer delete(stack, allocator)

	// --- pass 1: coplanar faces
	region := make([]i32, tc, allocator)
	defer delete(region, allocator)
	region_size := make([]int, tc, allocator)
	defer delete(region_size, allocator)
	// Seed plane per region: coplanarity is measured against the plane the region
	// started from, never against the current triangle, so a slowly curving panel
	// cannot ratchet around the tolerance and swallow a whole cylinder.
	plane_n := make([][3]f64, tc, allocator)
	defer delete(plane_n, allocator)
	plane_d := make([]f64, tc, allocator)
	defer delete(plane_d, allocator)
	region_count := 0
	for t in 0 ..< tc {
		region[t] = -1
	}
	for seed in 0 ..< tc {
		if region[seed] >= 0 || !(areas[seed] > 0) {
			continue
		}
		rid := i32(region_count)
		region_count += 1
		plane_n[rid] = nrm[seed]
		plane_d[rid] = rec_dot(nrm[seed], cen[seed])
		sp := 0
		stack[sp] = i32(seed)
		sp += 1
		region[seed] = rid
		size := 0
		for sp > 0 {
			sp -= 1
			t := int(stack[sp])
			size += 1
			for k in 0 ..< 3 {
				nb := neigh[t][k]
				if nb < 0 {
					continue
				}
				nt := int(nb)
				if region[nt] >= 0 || !(areas[nt] > 0) {
					continue
				}
				if !(rec_dot(plane_n[rid], nrm[nt]) >= cos_planar) {
					continue
				}
				if !(math.abs(rec_dot(plane_n[rid], cen[nt]) - plane_d[rid]) <= REC_COPLANAR_TOL_MM) {
					continue
				}
				region[nt] = rid
				stack[sp] = nb
				sp += 1
			}
		}
		region_size[int(rid)] = size
	}

	// --- pass 2: smooth strips, the candidates for a cylindrical fit
	smooth := make([]i32, tc, allocator)
	defer delete(smooth, allocator)
	smooth_size := make([]int, tc, allocator)
	defer delete(smooth_size, allocator)
	smooth_count := 0
	for t in 0 ..< tc {
		smooth[t] = -1
	}
	for seed in 0 ..< tc {
		if smooth[seed] >= 0 || !(areas[seed] > 0) {
			continue
		}
		sid := i32(smooth_count)
		smooth_count += 1
		sp := 0
		stack[sp] = i32(seed)
		sp += 1
		smooth[seed] = sid
		size := 0
		for sp > 0 {
			sp -= 1
			t := int(stack[sp])
			size += 1
			for k in 0 ..< 3 {
				nb := neigh[t][k]
				if nb < 0 {
					continue
				}
				nt := int(nb)
				if smooth[nt] >= 0 || !(areas[nt] > 0) {
					continue
				}
				if !(rec_dot(nrm[t], nrm[nt]) >= cos_smooth) {
					continue
				}
				smooth[nt] = sid
				stack[sp] = nb
				sp += 1
			}
		}
		smooth_size[int(sid)] = size
	}

	// A region can only contribute 3 points per triangle, so the scratch point
	// buffers are sized from the largest smooth strip that is even eligible for a
	// cylinder fit, not from the whole mesh.
	max_smooth_size := 0
	for sid in 0 ..< smooth_count {
		max_smooth_size = max(max_smooth_size, smooth_size[sid])
	}
	scratch_tris := tc
	if max_smooth_size >= REC_MIN_CYL_TRIS {
		scratch_tris = max_smooth_size
	}
	scratch_pts := scratch_tris * 3

	ctx := Rec_Ctx{
		m     = m,
		nrm   = nrm,
		cen   = cen,
		areas = areas,
		pts   = make([][3]f64, scratch_pts, allocator),
		xs    = make([]f64, scratch_pts, allocator),
		ys    = make([]f64, scratch_pts, allocator),
		ns    = make([][3]f64, tc, allocator),
	}
	defer delete(ctx.pts, allocator)
	defer delete(ctx.xs, allocator)
	defer delete(ctx.ys, allocator)
	defer delete(ctx.ns, allocator)

	plane_offsets, plane_flat := rec_group_by_label(region[:], region_count, allocator)
	defer delete(plane_offsets, allocator)
	defer delete(plane_flat, allocator)
	smooth_offsets, smooth_flat := rec_group_by_label(smooth[:], smooth_count, allocator)
	defer delete(smooth_offsets, allocator)
	defer delete(smooth_flat, allocator)

	// --- accept a strip as a cylinder only when the fit is tight, the sweep is
	// wide, the axis really is perpendicular to the wall, and the span is real.
	cyl_ok := make([]bool, smooth_count, allocator)
	defer delete(cyl_ok, allocator)
	cyls := make([]Rec_Fit, smooth_count, allocator)
	defer delete(cyls, allocator)
	for sid in 0 ..< smooth_count {
		if smooth_size[sid] < REC_MIN_CYL_TRIS {
			continue
		}
		tris := smooth_flat[smooth_offsets[sid]:smooth_offsets[sid + 1]]
		if len(tris) < REC_MIN_CYL_TRIS {
			continue
		}
		fit, fok := rec_fit_region(&ctx, tris)
		if !fok {
			continue
		}
		// Cap the radius-relative tolerance: without the ceiling a 200 mm panel would
		// be allowed a 16 mm radial error and pass as a bore.
		rms_tol := min(max(REC_FIT_ABS_MM, fit.radius * REC_FIT_REL), REC_FIT_TOL_MAX_MM)
		dev_tol := min(max(REC_FIT_ABS_MM * 2.0, fit.radius * REC_FIT_REL), REC_FIT_TOL_MAX_MM)
		if !(fit.rms < rms_tol) {
			continue
		}
		// A rounded square or a bent band can sneak under the RMS gate because the
		// tolerance grows with the radius; the worst single vertex cannot.
		if !(fit.max_dev < dev_tol) {
			continue
		}
		// A cone or a drafted wall fits one circle at mid-height; only the radius
		// drift between the two axial halves exposes it.
		if pts_n := ctx.pts_n; pts_n >= 6 {
			if r_lo, r_hi, tok := rec_taper_radii(fit.axis, ctx.pts[:pts_n], ctx.xs, ctx.ys); tok {
				if math.abs(r_hi - r_lo) > max(REC_TAPER_ABS_MM, REC_TAPER_REL * fit.radius) {
					continue
				}
			}
		}
		if !(fit.coverage >= REC_MIN_COVERAGE_DEG) {
			continue
		}
		if !(fit.depth > REC_MIN_RADIUS_MM) {
			continue
		}
		axial := 0.0
		for tid in tris {
			axial += math.abs(rec_dot(nrm[int(tid)], fit.axis))
		}
		axial /= f64(len(tris))
		if !(axial <= REC_AXIAL_MAX) {
			continue
		}
		cyl_ok[sid] = true
		cyls[sid] = fit
	}

	fr.tri_to_id = make([]int, tc, allocator)
	for i in 0 ..< tc {
		fr.tri_to_id[i] = -1
	}
	feats := make([dynamic]Rec_Feature, 0, 8, allocator)
	defer delete(feats)

	// --- planar features for every coplanar face outside an accepted cylinder
	for rid in 0 ..< region_count {
		if region_size[rid] < 1 {
			continue
		}
		tris := plane_flat[plane_offsets[rid]:plane_offsets[rid + 1]]
		if len(tris) == 0 {
			continue
		}
		sid := smooth[int(tris[0])]
		if sid >= 0 && cyl_ok[int(sid)] {
			continue
		}
		f := rec_plane_feature(nrm, cen, areas, tris)
		if !(f.area_mm2 > REC_MIN_AREA_MM2) {
			continue
		}
		append(&feats, f)
		id := len(feats) - 1
		for tid in tris {
			fr.tri_to_id[int(tid)] = id
		}
	}

	// --- cylindrical features, hole vs boss from the normal/radial sign
	// The winding only means something for a closed volume: use the exact edge-closure check from
	// the adjacency table so open shells never flip holes into bosses on arbitrary tetrahedron sums.
	sign_of_volume := 1.0
	if mesh_is_closed && m.volume_mm3 < 0 {
		sign_of_volume = -1.0 // inward-wound closed mesh: flip the inward/outward test
	}
	for sid in 0 ..< smooth_count {
		if !cyl_ok[sid] {
			continue
		}
		tris := smooth_flat[smooth_offsets[sid]:smooth_offsets[sid + 1]]
		fit := cyls[sid]
		f := Rec_Feature{
			kind      = .Cylinder_Boss,
			centroid  = fit.center,
			normal    = fit.axis,
			radius    = fit.radius,
			depth     = fit.depth,
			tri_count = len(tris),
		}
		radial_sum, area_sum := 0.0, 0.0
		for tid in tris {
			t := int(tid)
			rad := rec_sub(cen[t], fit.center)
			rad = rec_sub(rad, rec_scale(fit.axis, rec_dot(rad, fit.axis)))
			rl := rec_len(rad)
			f.area_mm2 += areas[t]
			if !(rl > 1.0e-9) {
				continue
			}
			radial_sum += rec_dot(nrm[t], rec_scale(rad, 1.0 / rl)) * areas[t]
			area_sum += areas[t]
		}
		if area_sum > 0 {
			s := sign_of_volume * (radial_sum / area_sum)
			f.kind = .Cylinder_Hole if s < 0 else .Cylinder_Boss
		}
		append(&feats, f)
		id := len(feats) - 1
		for tid in tris {
			fr.tri_to_id[int(tid)] = id
		}
	}

	fr.features = make([]Rec_Feature, len(feats), allocator)
	copy(fr.features, feats[:])
	return fr
}

// format_rec_feature renders one recognized feature as a single human-readable
// line for viewer overlays and DFM reports.
format_rec_feature :: proc(f: Rec_Feature, allocator := context.temp_allocator) -> string {
	switch f.kind {
	case .Plane:
		return fmt.aprintf(
			"plane: area=%.2f mm^2 centroid=(%.3f, %.3f, %.3f) normal=(%.3f, %.3f, %.3f) tris=%d",
			f.area_mm2,
			f.centroid[0],
			f.centroid[1],
			f.centroid[2],
			f.normal[0],
			f.normal[1],
			f.normal[2],
			f.tri_count,
			allocator = allocator,
		)
	case .Cylinder_Hole, .Cylinder_Boss:
		label := "hole" if f.kind == .Cylinder_Hole else "boss"
		return fmt.aprintf(
			"cylinder %s: r=%.3f mm depth=%.3f mm axis=(%.3f, %.3f, %.3f) area=%.2f mm^2 tris=%d",
			label,
			f.radius,
			f.depth,
			f.normal[0],
			f.normal[1],
			f.normal[2],
			f.area_mm2,
			f.tri_count,
			allocator = allocator,
		)
	case .Unknown:
	}
	return fmt.aprintf("unknown feature: area=%.2f mm^2 tris=%d", f.area_mm2, f.tri_count, allocator = allocator)
}
