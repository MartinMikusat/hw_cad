package brep

import "core:fmt"
import "core:math"
import "hwcad:mesh"

// Role:   Bridge from trimmed analytic/NURBS B-Rep solids (TBRep_Solid) to the
//         oriented half-edge topology (HE_BRep) and Euler/genus reporting.
// Wiring: tbrep_make_* -> tbrep_to_halfedge (tbrep_tessellate -> mesh_weld_vertices
//         -> he_from_mesh) -> he_validate -> TBRep_Euler_Summary.

TBRep_Euler_Summary :: struct {
	vertices:  int,
	edges:     int,
	faces:     int,
	euler_chi: int,
	genus:     int,
	valid:     bool,
	message:   string,
}

// Number of connected components is 1 exactly when every vertex shares one root.
@(private = "file")
tbhe_is_connected :: proc(b: ^HE_BRep) -> bool {
	if len(b.verts) == 0 {
		return false
	}
	parent := make([]u32, len(b.verts), context.temp_allocator)
	defer delete(parent, context.temp_allocator)
	sizes := make([]u32, len(b.verts), context.temp_allocator)
	defer delete(sizes, context.temp_allocator)
	for i in 0 ..< len(b.verts) {
		parent[i] = u32(i)
		sizes[i] = 1
	}
	for h in b.halfedges {
		if int(h.vertex) >= len(b.verts) || int(h.next) >= len(b.halfedges) {
			continue
		}
		w := b.halfedges[h.next].vertex
		if int(w) >= len(b.verts) {
			continue
		}
		mesh.repair_uf_union(parent, sizes, h.vertex, w)
	}
	root := mesh.repair_uf_find(parent, 0)
	for i in 1 ..< len(b.verts) {
		if mesh.repair_uf_find(parent, u32(i)) != root {
			return false
		}
	}
	return true
}

tbrep_to_halfedge :: proc(
	s: ^TBRep_Solid,
	grid_res := 16,
	weld_tol := 1e-4,
	allocator := context.allocator,
) -> (he: HE_BRep, ok: bool) {
	alloc := allocator
	if alloc.procedure == nil {
		alloc = context.allocator
	}
	if s == nil || len(s.faces) == 0 || grid_res < 4 || !(weld_tol > 0) || math.is_inf(weld_tol, 0) {
		return {}, false
	}
	raw, tess_ok := tbrep_tessellate(s, grid_res, alloc)
	defer mesh.mesh_destroy(&raw)
	if !tess_ok {
		return {}, false
	}
	welded := mesh.mesh_weld_vertices(&raw, weld_tol, alloc)
	defer mesh.mesh_destroy(&welded)
	he_init(&he, alloc)
	import_ok, _, _ := he_from_mesh(&he, &welded)
	if !import_ok {
		he_destroy(&he)
		return {}, false
	}
	return he, true
}

tbrep_euler_check :: proc(
	s: ^TBRep_Solid,
	grid_res := 16,
	weld_tol := 1e-4,
	allocator := context.allocator,
) -> TBRep_Euler_Summary {
	summary := TBRep_Euler_Summary{
		message = "tbrep_euler_check: tbrep_to_halfedge rejected the input solid",
	}
	he, ok := tbrep_to_halfedge(s, grid_res, weld_tol, allocator)
	if !ok {
		return summary
	}
	defer he_destroy(&he)

	r := he_validate(&he)
	summary.vertices = len(he.verts)
	summary.edges = len(he.edges)
	summary.faces = len(he.faces)
	summary.euler_chi = r.euler_chi
	summary.valid = r.valid
	if !r.valid {
		summary.message = fmt.tprintf(
			"tbrep_euler_check: invalid half-edge mesh (V=%d E=%d F=%d chi=%d, boundary_halfedges=%d, boundary_loops=%d, non_manifold_edges=%d, twin_mismatch=%d, loop_broken=%d, bad_geometry=%d, duplicate_edges=%d)",
			summary.vertices,
			summary.edges,
			summary.faces,
			summary.euler_chi,
			r.boundary_halfedges,
			r.boundary_loops,
			r.non_manifold_edges,
			r.twin_mismatch,
			r.loop_broken,
			r.bad_geometry,
			r.duplicate_edges,
		)
		return summary
	}
	closed := r.boundary_halfedges == 0 && r.boundary_loops == 0 &&
		r.non_manifold_edges == 0 && r.twin_mismatch == 0 && r.loop_broken == 0 &&
		r.bad_geometry == 0 && r.duplicate_edges == 0
	connected := tbhe_is_connected(&he)
	if r.euler_chi % 2 != 0 {
		summary.message = fmt.tprintf(
			"tbrep_euler_check: valid half-edge mesh has odd Euler characteristic %d",
			r.euler_chi,
		)
		return summary
	}
	if !closed {
		summary.message = "tbrep_euler_check: valid half-edge mesh is not closed; genus is undefined"
		return summary
	}
	if !connected {
		summary.message = "tbrep_euler_check: valid half-edge mesh has multiple components; genus is undefined"
		return summary
	}
	summary.genus = (2 - r.euler_chi) / 2
	summary.message = ""
	return summary
}
