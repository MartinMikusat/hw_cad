package ir

// Role: Flat arena-backed parametric IR, provenance, assembly, and typed error schema (docs/ir.md v0).
// Wiring: Core data model shared by hwcb, hwcad_text, sketch2d, and future B-rep/Metal subsystems.

Tolerance_Config :: struct {
	linear_mm:         f64, // B-rep coincidence & sewing tolerance (default 1e-4 mm)
	angular_rad:       f64, // Tangency & plane alignment tolerance (default 1e-6 rad)
	chordal_mm:        f64, // Tessellation & arc discretization deflection (default 0.05 mm)
	polygon_scale_inv: i64, // Integer snap grid multiplier for hw_polygon (default 1_000_000 = 1 nm)
}

DEFAULT_TOLERANCE :: Tolerance_Config{
	linear_mm         = 1e-4,
	angular_rad       = 1e-6,
	chordal_mm        = 0.05,
	polygon_scale_inv = 1_000_000,
}

Param_Kind :: enum u8 {
	Float,
	Int,
	Bool,
	String,
	Color,
}

Param :: struct {
	key:       string,
	kind:      Param_Kind,
	float_val: f64,
	int_val:   i64,
	bool_val:  bool,
	str_val:   string,
	color_val: [4]f32,
	min_val:   f64, // NaN when unset
	max_val:   f64, // NaN when unset
	unit:      string,
}

Expr_Op_Kind :: enum u8 {
	Push_Lit,
	Push_Param,
	Add,
	Sub,
	Mul,
	Div,
	Neg,
	Abs,
	Min,
	Max,
	Sqrt,
	Sin,
	Cos,
	Tan,
}

Expr_Op :: struct {
	kind:     Expr_Op_Kind,
	lit:      f64,
	param_id: Param_Id,
}

Plane_Ref :: struct {
	origin: [3]f64,
	x_dir:  [3]f64,
	y_dir:  [3]f64,
	z_dir:  [3]f64,
	anchor: Entity_Id, // 0 = datum plane; otherwise planar face Entity_Id
}

PLANE_XY :: Plane_Ref{
	origin = {0, 0, 0},
	x_dir  = {1, 0, 0},
	y_dir  = {0, 1, 0},
	z_dir  = {0, 0, 1},
}

PLANE_XZ :: Plane_Ref{
	origin = {0, 0, 0},
	x_dir  = {1, 0, 0},
	y_dir  = {0, 0, 1},
	z_dir  = {0, -1, 0},
}

PLANE_YZ :: Plane_Ref{
	origin = {0, 0, 0},
	x_dir  = {0, 1, 0},
	y_dir  = {0, 0, 1},
	z_dir  = {1, 0, 0},
}

Sketch_Seg_Kind :: enum u8 {
	Line,
	Arc,    // params: [0]=radius, [1]=start_rad, [2]=sweep_rad (pts: center)
	Spline, // pts: control points; optional tangents: [start, end]
}

Sketch_Seg :: struct {
	local_id: u32,
	kind:     Sketch_Seg_Kind,
	pts:      Span_U32, // Indices into Document.pts_2d
	tangents: Span_U32, // Indices into Document.pts_2d (0 or 2 entries)
	params:   [4]f64,
}

Sketch_Op_Kind :: enum u8 {
	Fillet_Vertex,
	Chamfer_Vertex,
	Boolean_Union,
	Boolean_Subtract,
	Boolean_Intersect,
	Offset_2D,
}

Sketch_Op :: struct {
	kind:        Sketch_Op_Kind,
	target_id:   u32,
	amount:      f64,
	other_index: u32, // Secondary sketch index for boolean ops
}

Sketch :: struct {
	name:   string,
	plane:  Plane_Ref,
	closed: bool,
	segs:   Span_U32, // Indices into Document.sketch_segs
	ops:    Span_U32, // Indices into Document.sketch_ops
}

Feature_Kind :: enum u8 {
	Box,
	Cylinder,
	Cone,
	Sphere,
	Torus,
	Extrude,
	Revolve,
	Sweep,
	Loft,
	Boolean_Union,
	Boolean_Subtract,
	Boolean_Intersect,
	Fillet,
	Chamfer,
	Shell,
	Transform,
	Linear_Pattern,
	Circular_Pattern,
	Mirror,
	Import_Ref,
}

ROLE_NONE         :: u16(0)
ROLE_BODY         :: u16(1)
ROLE_CAP_START    :: u16(2)
ROLE_CAP_END      :: u16(3)
ROLE_SIDE_WALL    :: u16(4)
ROLE_FILLET_BLEND :: u16(5)
ROLE_CHAMFER_FACE :: u16(6)
ROLE_BOOLEAN_CUT  :: u16(7)

Feature :: struct {
	id:        Feature_Id,
	label:     string,
	kind:      Feature_Kind,
	deps:      Span_U32, // Indices into Document.feature_deps (Feature_Id)
	params:    [6]f64,   // Compact inline numeric payload (dims, depth, angle, radius, ...)
	sketch:    Sketch_Id,
	ref_path:  string,   // Optional Import_Ref path
	cache_key: u64,
}

Prov_Op :: enum u8 {
	Created,
	Modified,
	Split,
	Merged,
	Deleted,
}

Entity_Kind :: enum u8 {
	Body,
	Shell,
	Face,
	Loop,
	Edge,
	Vertex,
}

Provenance_Entry :: struct {
	feature_id: Feature_Id,
	op:         Prov_Op,
	kind:       Entity_Kind,
	out_id:     Entity_Id, // 0 when op == Deleted
	in_ids:     Span_U32,  // Indices into Document.prov_in_ids
	role_tag:   u16,
}

Selector_Kind :: enum u8 {
	By_Entity_Id,
	By_Provenance, // Matches feature_id + role_tag (+ optional source_key)
}

Selector :: struct {
	kind:       Selector_Kind,
	entity_id:  Entity_Id,
	feature_id: Feature_Id,
	role_tag:   u16,
	expect_one: bool,
}

Material_Spec :: struct {
	key:           string,
	color_rgba:    [4]f32,
	density_kg_m3: f64,
	process_hint:  string, // "fdm", "cnc", "sheet", "molding"
}

Assembly_Node :: struct {
	id:           Node_Id,
	label:        string,
	parent:       u32,        // 0 = root
	body_feature: Feature_Id, // 0 = compound/group node
	transform:    [16]f64,    // Column-major 4x4 transform (mm)
	material_idx: u32,
	explode_vec:  [3]f64,
}

IDENTITY_MAT4 :: [16]f64{
	1, 0, 0, 0,
	0, 1, 0, 0,
	0, 0, 1, 0,
	0, 0, 0, 1,
}

Error_Kind :: enum u8 {
	None,
	Param_Out_Of_Range,
	Expr_Invalid,
	Sketch_Open_Profile,
	Sketch_Self_Intersection,
	Selector_Empty,
	Selector_Ambiguous,
	Boolean_Non_Manifold,
	Fillet_Radius_Exceeded,
	Topology_Invalid,
	IO_Failed,
	Parse_Failed,
	Checksum_Mismatch,
}

Eval_Error :: struct {
	kind:       Error_Kind,
	feature_id: Feature_Id,
	entity_id:  Entity_Id,
	measured:   f64,
	limit:      f64,
	line:       u32,
	col:        u32,
	message:    string,
}

// Flat contiguous arena-friendly document container.
Document :: struct {
	name:      string,
	tolerance: Tolerance_Config,

	params:       [dynamic]Param,
	expr_ops:     [dynamic]Expr_Op,
	pts_2d:       [dynamic][2]f64,
	sketch_segs:  [dynamic]Sketch_Seg,
	sketch_ops:   [dynamic]Sketch_Op,
	sketches:     [dynamic]Sketch,
	feature_deps: [dynamic]Feature_Id,
	features:     [dynamic]Feature,
	prov_in_ids:  [dynamic]Entity_Id,
	provenance:   [dynamic]Provenance_Entry,
	materials:    [dynamic]Material_Spec,
	nodes:        [dynamic]Assembly_Node,
}
