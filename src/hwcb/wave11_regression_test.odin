package hwcb

import "core:testing"
import ir "hwcad:ir"

// Wave 11 regression: escaped LF ('\n') labels must survive encode -> decode cleanly.
@(test)
test_hwcb_multiline_label_round_trip :: proc(t: ^testing.T) {
	src: ir.Document
	ir.document_init(&src, "line1\nline2")
	defer ir.document_destroy(&src)

	f1 := ir.document_add_feature(&src, "feat\nbody", .Extrude, {2.0, 0, 0, 0, 0, 0}, nil, 0)
	_ = ir.document_add_node(&src, "node\nname", 0, f1, ir.IDENTITY_MAT4, 0)

	blob := encode(&src)
	defer delete(blob)

	dst: ir.Document
	dec_err := decode(blob, &dst)
	testing.expect_value(t, dec_err.kind, ir.Error_Kind.None)
	defer ir.document_destroy(&dst)

	testing.expect_value(t, dst.name, "line1\nline2")
	testing.expect_value(t, dst.features[0].label, "feat\nbody")
	testing.expect_value(t, dst.nodes[0].label, "node\nname")
}
