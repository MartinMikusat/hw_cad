package dfm

import "core:math"
import "core:sync"
import NS "core:sys/darwin/Foundation"
import MTL "vendor:darwin/Metal"
import "hwcad:mesh"

when ODIN_OS == .Darwin {

	@(private = "file")
	GPU_DFM_Params :: struct {
		count:       u32,
		z_floor:     f32,
		overhang_nz: f32,
		draft_nz:    f32,
		bed_z_max:   f32,
	}

	@(private = "file")
	GPU_DFM_SOURCE :: `
#include <metal_stdlib>
using namespace metal;

struct Params {
    uint count;
    float z_floor, overhang_nz, draft_nz, bed_z_max;
};

kernel void classify_dfm(
    device const float *nz        [[buffer(0)]],
    device const float *cz        [[buffer(1)]],
    device const float *area      [[buffer(2)]],
    device atomic_uint *counts    [[buffer(3)]],
    device float2 *areas          [[buffer(4)]],
    constant Params &p            [[buffer(5)]],
    uint i                        [[thread_position_in_grid]],
    uint lane                     [[thread_index_in_threadgroup]],
    uint group                    [[threadgroup_position_in_grid]])
{
    threadgroup uint4 hits[256];
    threadgroup float2 sums[256];
    // Padded lanes contribute zero and participate in every barrier.
    uint4 flags = uint4(0);
    float2 parts = float2(0.0f);
    if (i < p.count) {
        float n = nz[i], z = cz[i];
        bool overhang = z > p.z_floor && n < p.overhang_nz;
        bool vertical = abs(n) < p.draft_nz;
        bool bed = z <= p.bed_z_max && n < -0.9f;
        flags = uint4(uint(overhang), uint(vertical), uint(bed), 1u);
        parts = float2(overhang ? area[i] : 0.0f, bed ? area[i] : 0.0f);
    }
    hits[lane] = flags;
    sums[lane] = parts;
    for (uint stride = 128; stride > 0; stride >>= 1) {
        threadgroup_barrier(mem_flags::mem_threadgroup);
        if (lane < stride) {
            hits[lane] += hits[lane + stride];
            sums[lane] += sums[lane + stride];
        }
    }
    if (lane == 0) {
        for (uint j = 0; j < 4; ++j) {
            atomic_fetch_add_explicit(&counts[j], hits[0][j], memory_order_relaxed);
        }
        areas[group] = sums[0];
    }
}
`

	// Compiled-once Metal objects. A cold `newLibraryWithSource` shader compile costs
	// ~30-100 ms, so caching device/pipeline/queue keeps repeated calls sub-millisecond.
	@(private = "file")
	GPU_DFM_Cache :: struct {
		device: ^MTL.Device,
		pso:    ^MTL.ComputePipelineState,
		queue:  ^MTL.CommandQueue,
	}

	@(private = "file")
	gpu_dfm_cache: GPU_DFM_Cache

	// Returns the cached device/pipeline/queue, building them on first use. The returned
	// objects remain owned by the cache: callers must never release them.
	@(private = "file")
	gpu_dfm_cache_ensure :: proc() -> (
		device: ^MTL.Device,
		pso: ^MTL.ComputePipelineState,
		queue: ^MTL.CommandQueue,
		ok: bool,
	) {
		sync.lock(&gpu_dfm_cache_mutex)
		defer sync.unlock(&gpu_dfm_cache_mutex)
		if gpu_dfm_cache.device != nil && gpu_dfm_cache.pso != nil && gpu_dfm_cache.queue != nil {
			return gpu_dfm_cache.device, gpu_dfm_cache.pso, gpu_dfm_cache.queue, true
		}
		dev := MTL.CreateSystemDefaultDevice()
		if dev == nil {
			return nil, nil, nil, false
		}
		// The library and function only seed pipeline compilation, so they are released as
		// soon as the pipeline state exists; only device/pso/queue are kept resident.
		lib, _ := dev->newLibraryWithSource(NS.AT(GPU_DFM_SOURCE), nil)
		if lib == nil {
			dev->release()
			return nil, nil, nil, false
		}
		defer lib->release()
		fn := lib->newFunctionWithName(NS.AT("classify_dfm"))
		if fn == nil {
			dev->release()
			return nil, nil, nil, false
		}
		defer fn->release()
		state, _ := dev->newComputePipelineStateWithFunction(fn)
		if state == nil {
			dev->release()
			return nil, nil, nil, false
		}
		q := dev->newCommandQueue()
		if q == nil {
			state->release()
			dev->release()
			return nil, nil, nil, false
		}
		gpu_dfm_cache = GPU_DFM_Cache {
			device = dev,
			pso    = state,
			queue  = q,
		}
		return dev, state, q, true
	}
}

// Guards the package-scope Metal cache. Declared for every platform so the `core:sync`
// import stays used when the Metal path compiles out.
@(private = "file")
gpu_dfm_cache_mutex: sync.Mutex

// True when `x` is neither NaN nor infinite, i.e. safe to feed into GPU thresholds.
@(private = "file")
gpu_dfm_finite :: proc(x: f64) -> bool {
	return !(math.is_nan(x) || math.is_inf(x, 0))
}

// Releases the cached Metal device, pipeline state and command queue. Repeated calls are
// safe, and it is a no-op when nothing is cached or the Metal path is unavailable.
gpu_dfm_release_cache :: proc() {
	when ODIN_OS == .Darwin {
		sync.lock(&gpu_dfm_cache_mutex)
		defer sync.unlock(&gpu_dfm_cache_mutex)
		if gpu_dfm_cache.pso != nil {
			gpu_dfm_cache.pso->release()
			gpu_dfm_cache.pso = nil
		}
		if gpu_dfm_cache.queue != nil {
			gpu_dfm_cache.queue->release()
			gpu_dfm_cache.queue = nil
		}
		if gpu_dfm_cache.device != nil {
			gpu_dfm_cache.device->release()
			gpu_dfm_cache.device = nil
		}
	}
}

GPU_DFM_Stats :: struct {
	overhang_tris:     u32,
	zero_draft_tris:   u32,
	bed_contact_tris:  u32,
	overhang_area_mm2: f64,
	bed_area_mm2:      f64,
	gpu_ms:            f64,
}

gpu_dfm_classify :: proc(m: ^mesh.Tri_Mesh, cfg := DEFAULT_CONFIG) -> (stats: GPU_DFM_Stats, ok: bool) {
	// Reject thresholds that would produce a NaN/±Inf cosine or Z window on the GPU.
	if !gpu_dfm_finite(f64(cfg.overhang_max_deg)) || cfg.overhang_max_deg < 0 || cfg.overhang_max_deg > 90 {
		return {}, false
	}
	when ODIN_OS == .Darwin {
		if m == nil || m.tri_count <= 0 || m.tri_count > 0xffff_ffff {
			return {}, false
		}
		n := m.tri_count
		if len(m.nz) < n || len(m.cz) < n || len(m.tri_area) < n {
			return {}, false
		}
		if !gpu_dfm_finite(f64(m.bounds_min[2])) {
			return {}, false
		}

		// The command buffer and encoder are autoreleased by Metal.
		NS.scoped_autoreleasepool()
		device, pso, queue, pipeline_ok := gpu_dfm_cache_ensure()
		if !pipeline_ok {
			return {}, false
		}

		WIDTH :: 256
		groups := (n + WIDTH - 1) / WIDTH
		options := MTL.ResourceOptions{}
		bytes := NS.UInteger(n * size_of(f32))
		nz := device->newBufferWithBytes(raw_data(m.nz), bytes, options)
		if nz == nil { return {}, false }
		defer nz->release()
		cz := device->newBufferWithBytes(raw_data(m.cz), bytes, options)
		if cz == nil { return {}, false }
		defer cz->release()
		area := device->newBufferWithBytes(raw_data(m.tri_area), bytes, options)
		if area == nil { return {}, false }
		defer area->release()
		counts := device->newBufferWithLength(size_of([4]u32), options)
		if counts == nil { return {}, false }
		defer counts->release()
		hits := cast(^[4]u32)counts->contents()
		hits^ = {}
		areas := device->newBufferWithLength(NS.UInteger(groups * size_of([2]f32)), options)
		if areas == nil { return {}, false }
		defer areas->release()

		params := GPU_DFM_Params{
			count       = u32(n),
			z_floor     = m.bounds_min[2] + 0.05,
			overhang_nz = -math.sin(cfg.overhang_max_deg * math.PI / 180.0),
			draft_nz    = 0.005, // Zero draft precedes the configurable low-draft check.
			bed_z_max   = m.bounds_min[2] + V1_BED_CONTACT_Z_MM,
		}
		cmd := queue->commandBuffer()
		if cmd == nil { return {}, false }
		enc := cmd->computeCommandEncoder()
		if enc == nil { return {}, false }
		enc->setComputePipelineState(pso)
		enc->setBuffer(nz, 0, 0)
		enc->setBuffer(cz, 0, 1)
		enc->setBuffer(area, 0, 2)
		enc->setBuffer(counts, 0, 3)
		enc->setBuffer(areas, 0, 4)
		enc->setBytes(&params, size_of(params), 5)
		enc->dispatchThreadgroups(MTL.Size{NS.UInteger(groups), 1, 1}, MTL.Size{WIDTH, 1, 1})
		enc->endEncoding()
		cmd->commit()
		cmd->waitUntilCompleted()
		if cmd->status() != .Completed || hits[3] != params.count {
			return {}, false
		}

		stats.overhang_tris = hits[0]
		stats.zero_draft_tris = hits[1]
		stats.bed_contact_tris = hits[2]
		stats.gpu_ms = f64(cmd->GPUEndTime() - cmd->GPUStartTime()) * 1000
		// Read shared partials in grid order without quantizing areas to integers.
		partials := cast([^][2]f32)areas->contents()
		for i in 0 ..< groups {
			stats.overhang_area_mm2 += f64(partials[i][0])
			stats.bed_area_mm2 += f64(partials[i][1])
		}
		if !gpu_dfm_finite(stats.overhang_area_mm2) || !gpu_dfm_finite(stats.bed_area_mm2) {
			return {}, false
		}
		return stats, true
	} else {
		return {}, false
	}
}
