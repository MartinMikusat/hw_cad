package ir

import "core:fmt"
import "core:mem"
import "core:testing"

// Role: Deterministic parity/guard coverage for the IR ID, provenance, hashing, and lifecycle contracts.
// Wiring: Test-only (package ir); every body helper owns its defers so the outer @(test) can assert
//         core:mem Tracking_Allocator zero-leak state only after all frees have actually happened.

irp_ROLES :: [5]u16{ROLE_BODY, ROLE_CAP_START, ROLE_CAP_END, ROLE_SIDE_WALL, ROLE_FILLET_BLEND}

irp_SCENE_FEATURES :: 240 // >= 200 generated entities per document

// Hamming weight without pulling in extra imports; used for avalanche bit-distance checks.
irp_popcount64 :: proc(x: u64) -> int {
	n := 0
	y := x
	for y != 0 {
		y &= y - 1
		n += 1
	}
	return n
}

irp_first_diff :: proc(a, b: []u64) -> int {
	n := min(len(a), len(b))
	for i in 0 ..< n {
		if a[i] != b[i] {
			return i
		}
	}
	if len(a) != len(b) {
		return n
	}
	return -1
}

// Reports the first mismatching slot of two u64 signatures; condition is true when identical.
irp_sig_equal :: proc(a, b: []u64) -> bool {
	return len(a) == len(b) && irp_first_diff(a, b) < 0
}

irp_assert_unique :: proc(t: ^testing.T, what: string, values: []u64) {
	seen := make(map[u64]bool, len(values), context.temp_allocator)
	defer delete(seen)
	for v, i in values {
		testing.expectf(t, !seen[v], "%s: duplicate value 0x%x at index %d", what, v, i)
		seen[v] = true
	}
	testing.expectf(t, len(seen) == len(values), "%s: expected %d distinct values, got %d", what, len(values), len(seen))
}

// ---------------------------------------------------------------------------
// Shared scene fixture: a deterministic document with params, a sketch, a
// feature chain (with the sketch linked into some cache keys), and assembly nodes.
// ---------------------------------------------------------------------------

irp_build_scene :: proc(t: ^testing.T, doc: ^Document, count: int, label_extra: string, param_delta: f64, feat_ids: ^[dynamic]Feature_Id) {
	document_init(doc, "irp_scene")

	_, err_w := document_add_param_float(doc, "irp_width", 40.0 + param_delta, 1.0, 1000.0, "mm")
	testing.expect_value(t, err_w.kind, Error_Kind.None)
	_, err_h := document_add_param_float(doc, "irp_height", 23.6, 0.5, 500.0, "mm")
	testing.expect_value(t, err_h.kind, Error_Kind.None)

	pts_quad := [4][2]f64{{0, 0}, {10, 0}, {10, 6}, {0, 6}}
	pts_span := document_add_pts_2d(doc, pts_quad[:])
	seg := Sketch_Seg{
		local_id = 1,
		kind     = .Line,
		pts      = pts_span,
		params   = {0, 0, 0, 0},
	}
	sk := document_add_sketch(doc, fmt.tprintf("irp_sketch%s", label_extra), PLANE_XY, true, []Sketch_Seg{seg}, nil)

	_ = document_add_material(doc, "irp_alu_6061", [4]f32{0.72, 0.73, 0.75, 1.0}, 2700.0, "cnc")

	for i in 0 ..< count {
		label := fmt.tprintf("irp_feat_%03d%s", i, label_extra)
		kind: Feature_Kind = .Box
		if i % 3 == 0 {
			kind = .Extrude // links the sketch hash into this feature's cache key
		}
		params := [6]f64{f64(i) * 0.5 + param_delta, 10.0, 20.0, 0.0, 0.0, 0.0}
		deps: []Feature_Id
		if len(feat_ids^) > 0 {
			deps = feat_ids^[len(feat_ids^) - 1:]
		}
		id := document_add_feature(doc, label, kind, params, deps, sk, "", 7)
		append(feat_ids, id)
	}

	n_nodes := count / 4
	for i in 0 ..< n_nodes {
		parent: u32 = 0
		if i > 0 {
			parent = u32(i)
		}
		_ = document_add_node(
			doc,
			fmt.tprintf("irp_node_%02d%s", i, label_extra),
			parent,
			feat_ids^[i],
			IDENTITY_MAT4,
			0,
			[3]f64{f64(i) * 0.25, 0, 0},
		)
	}
}

// Flattens every deterministic identifier / cache key of a document into an order-sensitive signature.
irp_signature :: proc(doc: ^Document, sig: ^[dynamic]u64) {
	append(sig, hash64_string(doc.name))
	append(sig, document_tolerance_hash(doc.tolerance))
	append(sig, u64(doc.tolerance.polygon_scale_inv))

	for p, i in doc.params {
		append(sig, u64(i))
		append(sig, hash64_string(p.key))
		append(sig, u64(p.kind))
		append(sig, hash64_f64(0, p.float_val))
		append(sig, hash64_f64(0, p.min_val))
		append(sig, hash64_f64(0, p.max_val))
		append(sig, hash64_string(p.unit))
	}

	for sk, i in doc.sketches {
		closed_flag: u64 = 0
		if sk.closed {
			closed_flag = 1
		}
		append(sig, u64(i))
		append(sig, hash64_string(sk.name))
		append(sig, closed_flag)
		append(sig, document_sketch_hash(doc, Sketch_Id(u32(i))))
	}

	for f in doc.features {
		append(sig, u64(f.id))
		append(sig, f.cache_key)
		append(sig, hash64_string(f.label))
		append(sig, u64(f.kind))
		append(sig, u64(f.sketch))
		append(sig, u64(f.deps.offset))
		append(sig, u64(f.deps.count))
		for role in irp_ROLES {
			for occ in 0 ..< 2 {
				append(sig, u64(derive_entity_id(f.id, role, 0, u32(occ))))
			}
		}
	}

	for n in doc.nodes {
		append(sig, u64(n.id))
		append(sig, hash64_string(n.label))
		append(sig, u64(n.body_feature))
	}
}

// ---------------------------------------------------------------------------
// 1. Entity / feature / node / cache-key determinism plus bit avalanching.
// ---------------------------------------------------------------------------

irp_entity_determinism_body :: proc(t: ^testing.T) {
	alloc := context.allocator

	doc_a: Document
	defer document_destroy(&doc_a)
	doc_b: Document
	defer document_destroy(&doc_b)
	doc_c: Document
	defer document_destroy(&doc_c)
	doc_d: Document
	defer document_destroy(&doc_d)

	sig_a := make([dynamic]u64, alloc)
	defer delete(sig_a)
	sig_b := make([dynamic]u64, alloc)
	defer delete(sig_b)
	sig_c := make([dynamic]u64, alloc)
	defer delete(sig_c)
	sig_d := make([dynamic]u64, alloc)
	defer delete(sig_d)

	ids_a := make([dynamic]Feature_Id, alloc)
	defer delete(ids_a)
	ids_b := make([dynamic]Feature_Id, alloc)
	defer delete(ids_b)
	ids_c := make([dynamic]Feature_Id, alloc)
	defer delete(ids_c)
	ids_d := make([dynamic]Feature_Id, alloc)
	defer delete(ids_d)

	irp_build_scene(t, &doc_a, irp_SCENE_FEATURES, "", 0.0, &ids_a)
	irp_build_scene(t, &doc_b, irp_SCENE_FEATURES, "", 0.0, &ids_b)
	irp_build_scene(t, &doc_c, irp_SCENE_FEATURES, "", 1.0, &ids_c) // param value perturbed
	irp_build_scene(t, &doc_d, irp_SCENE_FEATURES, "_x", 0.0, &ids_d) // one authored character perturbed

	testing.expect_value(t, len(ids_a), irp_SCENE_FEATURES)
	testing.expect_value(t, len(ids_b), irp_SCENE_FEATURES)
	testing.expect_value(t, len(doc_a.features), irp_SCENE_FEATURES)
	testing.expect_value(t, len(doc_a.sketches), 1)
	testing.expect_value(t, len(doc_a.nodes), irp_SCENE_FEATURES / 4)
	testing.expect_value(t, document_validate_spans(&doc_a).kind, Error_Kind.None)

	irp_signature(&doc_a, &sig_a)
	irp_signature(&doc_b, &sig_b)
	irp_signature(&doc_c, &sig_c)
	irp_signature(&doc_d, &sig_d)

	// Two independent allocations of the same authored document must agree bit-for-bit.
	testing.expectf(
		t,
		irp_sig_equal(sig_a[:], sig_b[:]),
		"identical documents diverged at signature slot %d",
		irp_first_diff(sig_a[:], sig_b[:]),
	)
	testing.expectf(t, !irp_sig_equal(sig_a[:], sig_c[:]), "a changed param value must change the signature")
	testing.expectf(t, !irp_sig_equal(sig_a[:], sig_d[:]), "a changed authored character must change the signature")

	n := min(len(doc_a.features), len(doc_b.features))
	for i in 0 ..< n {
		testing.expect_value(t, doc_a.features[i].id, doc_b.features[i].id)
		testing.expect_value(t, doc_a.features[i].cache_key, doc_b.features[i].cache_key)
		testing.expect_value(t, doc_a.features[i].label, doc_b.features[i].label)
	}
	for i in 0 ..< min(len(doc_a.nodes), len(doc_b.nodes)) {
		testing.expect_value(t, doc_a.nodes[i].id, doc_b.nodes[i].id)
	}
	for i in 0 ..< min(len(doc_a.params), len(doc_b.params)) {
		testing.expect_value(t, doc_a.params[i].key, doc_b.params[i].key)
		testing.expect_value(t, doc_a.params[i].float_val, doc_b.params[i].float_val)
	}
	testing.expect_value(t, document_sketch_hash(&doc_a, Sketch_Id(0)), document_sketch_hash(&doc_b, Sketch_Id(0)))

	// Perturbation must move downstream cache keys but not the authored-label identity.
	for i in 0 ..< min(len(doc_a.features), len(doc_c.features)) {
		testing.expect_value(t, doc_a.features[i].id, doc_c.features[i].id)
		testing.expectf(
			t,
			doc_a.features[i].cache_key != doc_c.features[i].cache_key,
			"cache_key must change when a param value changes (feature %d)",
			i,
		)
	}
	for i in 0 ..< min(len(doc_a.features), len(doc_d.features)) {
		testing.expectf(
			t,
			doc_a.features[i].id != doc_d.features[i].id,
			"a one-character label change must change Feature_Id (feature %d)",
			i,
		)
	}

	// No collisions across the whole generated entity universe.
	fids := make([dynamic]u64, alloc)
	defer delete(fids)
	ckeys := make([dynamic]u64, alloc)
	defer delete(ckeys)
	nids := make([dynamic]u64, alloc)
	defer delete(nids)
	eids := make([dynamic]u64, alloc)
	defer delete(eids)

	for f in doc_a.features {
		append(&fids, u64(f.id))
		append(&ckeys, f.cache_key)
		for role in irp_ROLES {
			for occ in 0 ..< 2 {
				append(&eids, u64(derive_entity_id(f.id, role, 0, u32(occ))))
			}
		}
	}
	for node in doc_a.nodes {
		append(&nids, u64(node.id))
	}

	testing.expect(t, len(eids) >= 200, "fixture must generate at least 200 entity ids")
	irp_assert_unique(t, "feature ids", fids[:])
	irp_assert_unique(t, "feature cache keys", ckeys[:])
	irp_assert_unique(t, "assembly node ids", nids[:])
	irp_assert_unique(t, "entity ids", eids[:])

	// Avalanche: varying only the occurrence index must scatter output bits, never collide.
	base_e := derive_entity_id(ids_a[0], ROLE_BODY, 0, 0)
	seen := make(map[u64]bool, 0, context.temp_allocator)
	defer delete(seen)
	seen[u64(base_e)] = true
	min_bits := 64
	for occ in 1 ..< 64 {
		e := derive_entity_id(ids_a[0], ROLE_BODY, 0, u32(occ))
		testing.expectf(t, !seen[u64(e)], "occurrence index %d collided with an earlier Entity_Id", occ)
		seen[u64(e)] = true
		d := irp_popcount64(u64(e) ~ u64(base_e))
		if d < min_bits {
			min_bits = d
		}
	}
	testing.expectf(t, min_bits >= 4, "Entity_Id derivation must avalanche (min bit distance was %d)", min_bits)

	// Same for source_key rotation: distinct roles/sources must not alias.
	for role in irp_ROLES {
		testing.expectf(
			t,
			derive_entity_id(ids_a[0], role, 0, 0) != derive_entity_id(ids_a[0], role, 1, 0),
			"distinct source_key must produce distinct Entity_Id (role %d)",
			role,
		)
	}
}

@(test)
test_ir_entity_id_determinism_and_avalanche :: proc(t: ^testing.T) {
	prev_alloc := context.allocator
	track: mem.Tracking_Allocator
	mem.tracking_allocator_init(&track, prev_alloc)
	defer mem.tracking_allocator_destroy(&track)
	defer context.allocator = prev_alloc
	context.allocator = mem.tracking_allocator(&track)

	irp_entity_determinism_body(t)

	for _, leak in track.allocation_map {
		fmt.printfln("irp determinism leak: %v bytes at %v", leak.size, leak.location)
	}
	for bad in track.bad_free_array {
		fmt.printfln("irp determinism bad free: %v at %v", bad.memory, bad.location)
	}
	testing.expect_value(t, len(track.allocation_map), 0)
	testing.expect_value(t, len(track.bad_free_array), 0)
}

// ---------------------------------------------------------------------------
// 2. Provenance lifecycle: Created / Modified / Deleted linkage, filtering, and
//    value preservation across document_destroy.
// ---------------------------------------------------------------------------

irp_provenance_body :: proc(t: ^testing.T) {
	doc: Document
	document_init(&doc, "irp_prov")
	defer document_destroy(&doc) // second call after the explicit destroy must be a silent no-op

	f1 := document_add_feature(&doc, "irp_base", .Box, {40, 23.6, 4, 0, 0, 0})
	f2 := document_add_feature(&doc, "irp_lug", .Extrude, {9, 7.5, 5.9, 0, 0, 0}, {f1})
	testing.expect(t, f1 != f2, "distinct labels must produce distinct Feature_Id")

	body1 := derive_entity_id(f1, ROLE_BODY, 0, 0)
	cap_id := derive_entity_id(f1, ROLE_CAP_END, 0, 0)
	wall0 := derive_entity_id(f1, ROLE_SIDE_WALL, 0, 0)
	wall1 := derive_entity_id(f1, ROLE_SIDE_WALL, 0, 1)
	cut_id := derive_entity_id(f2, ROLE_BOOLEAN_CUT, 0, 0)
	fin_id := derive_entity_id(f2, ROLE_CAP_START, 1, 0)

	// Created: pristine authored topology (no inputs).
	document_record_provenance(&doc, f1, .Created, .Body, body1, nil, ROLE_BODY)
	document_record_provenance(&doc, f1, .Created, .Face, cap_id, nil, ROLE_CAP_END)
	document_record_provenance(&doc, f1, .Created, .Face, wall0, nil, ROLE_SIDE_WALL)
	document_record_provenance(&doc, f1, .Created, .Face, wall1, nil, ROLE_SIDE_WALL)

	// Modified: explicit input -> output linkage (1-input and 2-input merges).
	document_record_provenance(&doc, f2, .Modified, .Face, cut_id, []Entity_Id{cap_id}, ROLE_BOOLEAN_CUT)
	document_record_provenance(&doc, f2, .Modified, .Face, fin_id, []Entity_Id{cap_id, cut_id}, ROLE_CAP_START)

	// Deleted: one entry marking a concrete id dead, one entry with out_id == 0 (consumed input only).
	document_record_provenance(&doc, f1, .Deleted, .Face, wall1, []Entity_Id{wall1}, ROLE_SIDE_WALL)
	document_record_provenance(&doc, f2, .Deleted, .Face, Entity_Id(0), []Entity_Id{cut_id}, ROLE_BOOLEAN_CUT)

	testing.expect_value(t, len(doc.provenance), 8)
	testing.expect_value(t, len(doc.prov_in_ids), 5)

	// Exact input-id layout: cap, cap, cut_id, wall1, cut_id.
	testing.expect_value(t, doc.prov_in_ids[0], cap_id)
	testing.expect_value(t, doc.prov_in_ids[1], cap_id)
	testing.expect_value(t, doc.prov_in_ids[2], cut_id)
	testing.expect_value(t, doc.prov_in_ids[3], wall1)
	testing.expect_value(t, doc.prov_in_ids[4], cut_id)

	// Entry-level span integrity.
	for entry in doc.provenance {
		end := int(entry.in_ids.offset) + int(entry.in_ids.count)
		testing.expectf(t, end <= len(doc.prov_in_ids), "provenance in_ids span escapes prov_in_ids")
	}
	merge_entry := doc.provenance[5]
	testing.expect_value(t, merge_entry.op, Prov_Op.Modified)
	testing.expect_value(t, merge_entry.kind, Entity_Kind.Face)
	testing.expect_value(t, merge_entry.feature_id, f2)
	testing.expect_value(t, merge_entry.out_id, fin_id)
	testing.expect_value(t, merge_entry.in_ids.offset, 1)
	testing.expect_value(t, merge_entry.in_ids.count, 2)
	testing.expect_value(t, doc.prov_in_ids[int(merge_entry.in_ids.offset) + 0], cap_id)
	testing.expect_value(t, doc.prov_in_ids[int(merge_entry.in_ids.offset) + 1], cut_id)

	n_created := 0
	n_modified := 0
	n_deleted := 0
	for entry in doc.provenance {
		switch entry.op {
		case .Created:
			n_created += 1
			testing.expect_value(t, entry.in_ids.count, 0)
		case .Modified:
			n_modified += 1
			testing.expect(t, entry.in_ids.count > 0, "Modified provenance must link at least one input")
		case .Deleted:
			n_deleted += 1
			testing.expect(t, entry.in_ids.count > 0, "Deleted provenance must name the consumed input")
		case .Split, .Merged:
			testing.expectf(t, false, "unexpected provenance op in fixture")
		}
	}
	testing.expect_value(t, n_created, 4)
	testing.expect_value(t, n_modified, 2)
	testing.expect_value(t, n_deleted, 2)

	// Filtering: provenance lookups honour feature + role + deletion filtering.
	sel_cap, err_cap := document_resolve_selector(&doc, Selector{
		kind       = .By_Provenance,
		feature_id = f1,
		role_tag   = ROLE_CAP_END,
		expect_one = true,
	})
	testing.expect_value(t, err_cap.kind, Error_Kind.None)
	testing.expect_value(t, len(sel_cap), 1)
	testing.expect_value(t, sel_cap[0], cap_id)

	// wall1 was deleted, so only wall0 survives even though two Created entries exist.
	sel_wall, err_wall := document_resolve_selector(&doc, Selector{
		kind       = .By_Provenance,
		feature_id = f1,
		role_tag   = ROLE_SIDE_WALL,
		expect_one = true,
	})
	testing.expect_value(t, err_wall.kind, Error_Kind.None)
	testing.expect_value(t, len(sel_wall), 1)
	testing.expect_value(t, sel_wall[0], wall0)

	sel_feature, err_feature := document_resolve_selector(&doc, Selector{
		kind       = .By_Provenance,
		feature_id = f2,
		role_tag   = ROLE_BOOLEAN_CUT,
	})
	testing.expect_value(t, err_feature.kind, Error_Kind.None)
	testing.expect_value(t, len(sel_feature), 1)
	testing.expect_value(t, sel_feature[0], cut_id)

	sel_body, err_body := document_resolve_selector(&doc, Selector{
		kind       = .By_Provenance,
		feature_id = f1,
		role_tag   = ROLE_BODY,
	})
	testing.expect_value(t, err_body.kind, Error_Kind.None)
	testing.expect_value(t, len(sel_body), 1)
	testing.expect_value(t, sel_body[0], body1)

	sel_direct, err_direct := document_resolve_selector(&doc, Selector{
		kind      = .By_Entity_Id,
		entity_id = fin_id,
	})
	testing.expect_value(t, err_direct.kind, Error_Kind.None)
	testing.expect_value(t, len(sel_direct), 1)
	testing.expect_value(t, sel_direct[0], fin_id)

	_, err_empty := document_resolve_selector(&doc, Selector{
		kind       = .By_Provenance,
		feature_id = f1,
		role_tag   = ROLE_FILLET_BLEND,
	})
	testing.expect_value(t, err_empty.kind, Error_Kind.Selector_Empty)

	testing.expect_value(t, document_validate_spans(&doc).kind, Error_Kind.None)

	// Snapshot every recorded value, then destroy and prove the copies survived intact.
	entries_before: [8]Provenance_Entry
	in_ids_before: [5]Entity_Id
	for entry, i in doc.provenance {
		if i < len(entries_before) {
			entries_before[i] = entry
		}
	}
	for id, i in doc.prov_in_ids {
		if i < len(in_ids_before) {
			in_ids_before[i] = id
		}
	}

	document_destroy(&doc)

	// Post-destroy invariants: the document is fully reset, not partially freed.
	testing.expect_value(t, len(doc.name), 0)
	testing.expect_value(t, len(doc.provenance), 0)
	testing.expect_value(t, len(doc.prov_in_ids), 0)
	testing.expect_value(t, len(doc.features), 0)
	testing.expect_value(t, len(doc.params), 0)
	testing.expect_value(t, cap(doc.provenance), 0)
	testing.expect_value(t, cap(doc.prov_in_ids), 0)

	// Values captured before the destroy are unchanged bit-for-bit.
	testing.expect_value(t, entries_before[0].op, Prov_Op.Created)
	testing.expect_value(t, entries_before[0].out_id, body1)
	testing.expect_value(t, entries_before[3].out_id, wall1)
	testing.expect_value(t, entries_before[5].out_id, fin_id)
	testing.expect_value(t, entries_before[5].in_ids.offset, 1)
	testing.expect_value(t, entries_before[5].in_ids.count, 2)
	testing.expect_value(t, entries_before[6].op, Prov_Op.Deleted)
	testing.expect_value(t, entries_before[7].out_id, Entity_Id(0))
	testing.expect_value(t, in_ids_before[0], cap_id)
	testing.expect_value(t, in_ids_before[2], cut_id)
	testing.expect_value(t, in_ids_before[3], wall1)
	testing.expect_value(t, in_ids_before[4], cut_id)
}

@(test)
test_ir_provenance_lifecycle_tracking :: proc(t: ^testing.T) {
	prev_alloc := context.allocator
	track: mem.Tracking_Allocator
	mem.tracking_allocator_init(&track, prev_alloc)
	defer mem.tracking_allocator_destroy(&track)
	defer context.allocator = prev_alloc
	context.allocator = mem.tracking_allocator(&track)

	irp_provenance_body(t)

	for _, leak in track.allocation_map {
		fmt.printfln("irp provenance leak: %v bytes at %v", leak.size, leak.location)
	}
	for bad in track.bad_free_array {
		fmt.printfln("irp provenance bad free: %v at %v", bad.memory, bad.location)
	}
	testing.expect_value(t, len(track.allocation_map), 0)
	testing.expect_value(t, len(track.bad_free_array), 0)
}

// ---------------------------------------------------------------------------
// 3. hash64_bytes determinism, single-bit sensitivity, empty input, prefix/suffix
//    independence over 64+ cases.
// ---------------------------------------------------------------------------

irp_hash_bytes_body :: proc(t: ^testing.T) {
	IRP_FNV_SEED :: 0xcbf29ce484222325

	base: [8]byte = {0x00, 0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 0x77}
	h0 := hash64_bytes(base[:])

	// Determinism: repeated calls are bit-identical.
	testing.expect_value(t, hash64_bytes(base[:]), h0)
	testing.expect_value(t, hash64_bytes(base[:], IRP_FNV_SEED), h0)

	// Empty slice handling: nil and empty are the same input, and equal seed folding.
	testing.expect_value(t, hash64_bytes(nil), hash64_bytes([]byte{}))
	testing.expect_value(t, hash64_bytes(nil), hash64_mix(u64(IRP_FNV_SEED)))
	testing.expect(t, hash64_bytes(nil) != h0, "empty input must not hash like a payload")
	testing.expect(t, hash64_bytes(base[:], 1) != h0, "seed must feed the hash")

	// hash64_string must agree with hash64_bytes over the same octets.
	testing.expect_value(t, hash64_string("irp"), hash64_bytes([]byte{'i', 'r', 'p'}))

	seen := make(map[u64]bool, 0, context.temp_allocator)
	defer delete(seen)
	seen[h0] = true

	// Single-bit flips: never collide, and always move at least a few output bits.
	min_bits := 64
	for bit in 0 ..< 64 {
		flip_buf := base
		flip_buf[bit / 8] ~= byte(1) << uint(bit % 8)
		flipped := hash64_bytes(flip_buf[:])
		testing.expectf(t, flipped != h0, "flipping input bit %d must change the hash", bit)
		testing.expectf(t, !seen[flipped], "flipping input bit %d collided with an earlier hash", bit)
		seen[flipped] = true
		d := irp_popcount64(flipped ~ h0)
		if d < min_bits {
			min_bits = d
		}
	}
	testing.expectf(t, min_bits >= 4, "single-bit input flips must avalanche (min bit distance was %d)", min_bits)

	// Prefix/suffix independence: 8 x 8 = 64 distinct (prefix, suffix) cases, all unique.
	empty_p := []byte{}
	p0 := []byte{0x00}
	p1 := []byte{0xFF}
	p2 := []byte{0x00, 0x00}
	p3 := []byte{0xAB, 0xCD}
	p4 := []byte{0xDE, 0xAD, 0xBE, 0xEF}
	p5 := []byte{'a', 'b'}
	p6 := []byte{0x7F, 0x80}
	p7 := []byte{0x01, 0x02, 0x03}
	prefixes := [?][]byte{empty_p, p0, p1, p2, p3, p4, p5, p6}
	suffixes := [?][]byte{p7, p6, p5, p4, p3, p2, p1, empty_p}

	cat_buf: [16]byte
	n_cases := 0
	combo: [8][8]u64
	for prefix, pi in prefixes {
		for suffix, si in suffixes {
			nc := 0
			for b in prefix {
				cat_buf[nc] = b
				nc += 1
			}
			for b in suffix {
				cat_buf[nc] = b
				nc += 1
			}
			case_hash := hash64_bytes(cat_buf[:nc])
			testing.expect_value(t, hash64_bytes(cat_buf[:nc]), case_hash)
			combo[pi][si] = case_hash
			n_cases += 1
		}
	}
	testing.expect(t, n_cases >= 64, "fixture must cover at least 64 hashing cases")

	// Prefix independence: with the suffix pinned, every prefix must yield a distinct hash.
	for si in 0 ..< 8 {
		col := make(map[u64]bool, 8, context.temp_allocator)
		for pi in 0 ..< 8 {
			testing.expectf(t, !col[combo[pi][si]], "prefix %d / suffix %d repeated an earlier hash", pi, si)
			col[combo[pi][si]] = true
		}
		delete(col)
	}
	// Suffix independence: with the prefix pinned, every suffix must yield a distinct hash.
	for pi in 0 ..< 8 {
		row := make(map[u64]bool, 8, context.temp_allocator)
		for si in 0 ..< 8 {
			testing.expectf(t, !row[combo[pi][si]], "prefix %d / suffix %d repeated an earlier hash", pi, si)
			row[combo[pi][si]] = true
		}
		delete(row)
	}
}

@(test)
test_ir_hash64_bytes_consistency :: proc(t: ^testing.T) {
	prev_alloc := context.allocator
	track: mem.Tracking_Allocator
	mem.tracking_allocator_init(&track, prev_alloc)
	defer mem.tracking_allocator_destroy(&track)
	defer context.allocator = prev_alloc
	context.allocator = mem.tracking_allocator(&track)

	irp_hash_bytes_body(t)

	for _, leak in track.allocation_map {
		fmt.printfln("irp hash leak: %v bytes at %v", leak.size, leak.location)
	}
	for bad in track.bad_free_array {
		fmt.printfln("irp hash bad free: %v at %v", bad.memory, bad.location)
	}
	testing.expect_value(t, len(track.allocation_map), 0)
	testing.expect_value(t, len(track.bad_free_array), 0)
}

// ---------------------------------------------------------------------------
// 4. Lifecycle guards: init/destroy idempotency, empty-document invariants, and
//    clean rejection of malformed / duplicate lookups.
// ---------------------------------------------------------------------------

irp_guards_body :: proc(t: ^testing.T) {
	// Destroying an uninitialized document must be a silent no-op, not a crash or a free of garbage.
	blank: Document
	document_destroy(&blank)
	testing.expect_value(t, len(blank.name), 0)
	testing.expect_value(t, len(blank.params), 0)
	testing.expect_value(t, len(blank.provenance), 0)
	testing.expect_value(t, len(blank.nodes), 0)

	doc: Document
	document_init(&doc, "irp_guards")

	// Empty-document invariants.
	testing.expect_value(t, doc.name, "irp_guards")
	testing.expect_value(t, doc.tolerance.linear_mm, DEFAULT_TOLERANCE.linear_mm)
	testing.expect_value(t, doc.tolerance.angular_rad, DEFAULT_TOLERANCE.angular_rad)
	testing.expect_value(t, doc.tolerance.chordal_mm, DEFAULT_TOLERANCE.chordal_mm)
	testing.expect_value(t, doc.tolerance.polygon_scale_inv, DEFAULT_TOLERANCE.polygon_scale_inv)
	testing.expect_value(t, len(doc.params), 0)
	testing.expect_value(t, len(doc.expr_ops), 0)
	testing.expect_value(t, len(doc.pts_2d), 0)
	testing.expect_value(t, len(doc.sketch_segs), 0)
	testing.expect_value(t, len(doc.sketch_ops), 0)
	testing.expect_value(t, len(doc.sketches), 0)
	testing.expect_value(t, len(doc.feature_deps), 0)
	testing.expect_value(t, len(doc.features), 0)
	testing.expect_value(t, len(doc.prov_in_ids), 0)
	testing.expect_value(t, len(doc.provenance), 0)
	testing.expect_value(t, len(doc.materials), 0)
	testing.expect_value(t, len(doc.nodes), 0)
	testing.expect_value(t, document_validate_spans(&doc).kind, Error_Kind.None)
	testing.expect_value(t, document_tolerance_hash(doc.tolerance), document_tolerance_hash(DEFAULT_TOLERANCE))

	// Missing-symbol lookups report "not found" instead of aliasing slot 0 silently.
	missing_param, param_ok := document_find_param(&doc, "irp_missing")
	testing.expect_value(t, param_ok, false)
	testing.expect_value(t, missing_param, Param_Id(0))
	missing_idx, feature_ok := document_find_feature(&doc, Feature_Id(0xDEAD_BEEF))
	testing.expect_value(t, feature_ok, false)
	testing.expect_value(t, missing_idx, -1)

	// Malformed expression spans are rejected, never read out of bounds.
	_, err_empty_span := document_eval_expr(&doc, Span_U32{offset = 0, count = 0})
	testing.expect_value(t, err_empty_span.kind, Error_Kind.Expr_Invalid)
	_, err_wide_span := document_eval_expr(&doc, Span_U32{offset = 4, count = 8})
	testing.expect_value(t, err_wide_span.kind, Error_Kind.Expr_Invalid)

	// Out-of-range sketch hashing falls back to the bare id deterministically.
	testing.expect_value(t, document_sketch_hash(&doc, Sketch_Id(99)), u64(99))
	testing.expect_value(t, document_sketch_hash(&doc, Sketch_Id(0)), u64(0))

	// Selectors reject empty / unknown inputs without panicking.
	_, err_zero_id := document_resolve_selector(&doc, Selector{kind = .By_Entity_Id})
	testing.expect_value(t, err_zero_id.kind, Error_Kind.Selector_Empty)
	_, err_unknown_feature := document_resolve_selector(&doc, Selector{
		kind       = .By_Provenance,
		feature_id = Feature_Id(0x1234),
		role_tag   = ROLE_BODY,
	})
	testing.expect_value(t, err_unknown_feature.kind, Error_Kind.Selector_Empty)

	// Duplicate authored labels collapse onto one deterministic Feature_Id, and the validator says so.
	dup_a := document_add_feature(&doc, "irp_dup", .Box, {1, 2, 3, 0, 0, 0})
	dup_b := document_add_feature(&doc, "irp_dup", .Box, {1, 2, 3, 0, 0, 0})
	testing.expect_value(t, dup_a, dup_b)
	testing.expect_value(t, len(doc.features), 2)
	testing.expect_value(t, document_validate_spans(&doc).kind, Error_Kind.Topology_Invalid)
	first_idx, first_ok := document_find_feature(&doc, dup_a)
	testing.expect(t, first_ok, "duplicate label must still resolve")
	testing.expect_value(t, first_idx, 0)

	// A finite, positive param lookup round-trips through its dense slot.
	pw, err_w := document_add_param_float(&doc, "irp_width", 12.5, 1.0, 100.0, "mm")
	testing.expect_value(t, err_w.kind, Error_Kind.None)
	found_w, found_ok := document_find_param(&doc, "irp_width")
	testing.expect_value(t, found_ok, true)
	testing.expect_value(t, found_w, pw)
	testing.expect_value(t, doc.params[int(pw)].float_val, 12.5)

	// Destroy resets everything; a second destroy is still a no-op.
	document_destroy(&doc)
	testing.expect_value(t, len(doc.name), 0)
	testing.expect_value(t, len(doc.params), 0)
	testing.expect_value(t, len(doc.features), 0)
	testing.expect_value(t, len(doc.nodes), 0)
	testing.expect_value(t, cap(doc.params), 0)
	testing.expect_value(t, cap(doc.features), 0)
	document_destroy(&doc)
	testing.expect_value(t, len(doc.params), 0)
	testing.expect_value(t, document_validate_spans(&doc).kind, Error_Kind.Topology_Invalid) // zero tolerance after reset

	// Re-initializing a destroyed document must produce a clean, usable document again.
	document_init(&doc, "irp_guards_again")
	testing.expect_value(t, doc.name, "irp_guards_again")
	testing.expect_value(t, len(doc.params), 0)
	testing.expect_value(t, doc.tolerance.linear_mm, DEFAULT_TOLERANCE.linear_mm)
	testing.expect_value(t, document_validate_spans(&doc).kind, Error_Kind.None)
	_, err_reinit := document_add_param_float(&doc, "irp_width", 12.5, 1.0, 100.0, "mm")
	testing.expect_value(t, err_reinit.kind, Error_Kind.None)
	document_destroy(&doc)
	testing.expect_value(t, len(doc.params), 0)
}

@(test)
test_ir_document_guards_and_reset :: proc(t: ^testing.T) {
	prev_alloc := context.allocator
	track: mem.Tracking_Allocator
	mem.tracking_allocator_init(&track, prev_alloc)
	defer mem.tracking_allocator_destroy(&track)
	defer context.allocator = prev_alloc
	context.allocator = mem.tracking_allocator(&track)

	irp_guards_body(t)

	for _, leak in track.allocation_map {
		fmt.printfln("irp guards leak: %v bytes at %v", leak.size, leak.location)
	}
	for bad in track.bad_free_array {
		fmt.printfln("irp guards bad free: %v at %v", bad.memory, bad.location)
	}
	testing.expect_value(t, len(track.allocation_map), 0)
	testing.expect_value(t, len(track.bad_free_array), 0)
}
