package ir

// Role: Deterministic 64-bit identifiers and canonical hashing for hw_cad entities, features, and memo keys.
// Wiring: Imported by ir/document.odin, hwcb, hwcad_text, and future B-rep/evaluation kernels.

Param_Id   :: distinct u32 // Dense internal slot in Document.params
Sketch_Id  :: distinct u32 // Dense internal slot in Document.sketches
Feature_Id :: distinct u64 // Deterministic hash of (scope_id, authored_key)
Entity_Id  :: distinct u64 // Deterministic topological identity (never raw array index)
Node_Id    :: distinct u64 // Deterministic assembly instance ID

Span_U32 :: struct {
	offset: u32,
	count:  u32,
}

HASH_TAG_FEATURE :: u64(0x4645_4154_5552_4531) // "FEATURE1"
HASH_TAG_ENTITY  :: u64(0x454E_5449_5459_3031) // "ENTITY01"
HASH_TAG_NODE    :: u64(0x4E4F_4445_5F49_4431) // "NODE_ID1"
HASH_TAG_CACHE   :: u64(0x4341_4348_454B_4559) // "CACHEKEY"

// Canonical SplitMix64 finalizer (zero global state, deterministic across runs).
hash64_mix :: proc(x: u64) -> u64 {
	z := x + 0x9e3779b97f4a7c15
	z = (z ~ (z >> 30)) * 0xbf58476d1ce4e5b9
	z = (z ~ (z >> 27)) * 0x94d049bb133111eb
	return z ~ (z >> 31)
}

hash64_combine :: proc(h, v: u64) -> u64 {
	return hash64_mix(h ~ (v + 0x9e3779b97f4a7c15 + (h << 6) + (h >> 2)))
}

hash64_bytes :: proc(data: []byte, seed: u64 = 0xcbf29ce484222325) -> u64 {
	h := seed
	for b in data {
		h ~= u64(b)
		h *= 0x100000001b3
	}
	return hash64_mix(h)
}

hash64_string :: proc(s: string, seed: u64 = 0xcbf29ce484222325) -> u64 {
	return hash64_bytes(transmute([]byte)s, seed)
}

hash64_f64 :: proc(h: u64, v: f64) -> u64 {
	// Normalize -0.0 to +0.0 so canonical cache keys never diverge on signed zero.
	norm := 0.0 if v == 0.0 else v
	return hash64_combine(h, transmute(u64)norm)
}

derive_feature_id :: proc(scope_id: u64, authored_key: string) -> Feature_Id {
	h := hash64_combine(HASH_TAG_FEATURE, scope_id)
	h = hash64_combine(h, hash64_string(authored_key))
	if h == 0 {
		h = 1
	}
	return Feature_Id(h)
}

derive_entity_id :: proc(
	feature_id: Feature_Id,
	role_tag: u16,
	source_key: u64,
	occurrence_index: u32,
) -> Entity_Id {
	h := hash64_combine(HASH_TAG_ENTITY, u64(feature_id))
	h = hash64_combine(h, u64(role_tag))
	h = hash64_combine(h, source_key)
	h = hash64_combine(h, u64(occurrence_index))
	if h == 0 {
		h = 1
	}
	return Entity_Id(h)
}

derive_node_id :: proc(parent_id: Node_Id, label: string, occurrence_index: u32 = 0) -> Node_Id {
	h := hash64_combine(HASH_TAG_NODE, u64(parent_id))
	h = hash64_combine(h, hash64_string(label))
	h = hash64_combine(h, u64(occurrence_index))
	if h == 0 {
		h = 1
	}
	return Node_Id(h)
}
