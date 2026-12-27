package render

import "core:fmt"
import "core:os"
import "core:sync"

@(private = "file")
g_render_tmp_seq: u64

// Atomically write data to path via a unique per-process, per-call sibling temp file
// and rename, so concurrent exports to the same path cannot truncate or unlink each other.
@(private = "package")
render_write_file_atomic :: proc(path: string, data: string) -> bool {
	if len(path) == 0 {
		return false
	}
	seq := sync.atomic_add(&g_render_tmp_seq, 1)
	tmp_path := fmt.tprintf("%s.%d.%d.tmp", path, os.get_pid(), seq)
	defer delete(tmp_path, context.temp_allocator)
	if os.write_entire_file_from_string(tmp_path, data) != nil {
		_ = os.remove(tmp_path)
		return false
	}
	if os.rename(tmp_path, path) != nil {
		_ = os.remove(tmp_path)
		return false
	}
	return true
}
