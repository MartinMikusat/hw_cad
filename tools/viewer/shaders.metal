#include <metal_stdlib>
using namespace metal;

struct VertexIn {
    packed_float3 pos;
    packed_float3 normal;
};

struct Uniforms {
    float4x4 mvp;
    float4   key_overhang; // xyz = key_dir, w = overhang_thresh
    float4   fill_zfloor;  // xyz = fill_dir, w = z_floor
    float4   rim_mode;     // xyz = rim_dir, w = mode (as float: 0/1/2)
    float4   cam_pos;      // xyz = cam_pos
    float4   base_color;   // xyz = albedo
};

struct Varyings {
    float4 clip_pos [[position]];
    float3 world_pos;
    float3 world_normal;
};

vertex Varyings cad_vs(
    const device VertexIn* verts [[buffer(0)]],
    constant Uniforms& u         [[buffer(1)]],
    uint vid                     [[vertex_id]])
{
    float3 p = float3(verts[vid].pos);
    float3 n = float3(verts[vid].normal);
    Varyings out;
    out.clip_pos = u.mvp * float4(p, 1.0);
    out.world_pos = p;
    out.world_normal = normalize(n);
    return out;
}

fragment float4 cad_fs(
    Varyings in                  [[stage_in]],
    constant Uniforms& u         [[buffer(1)]],
    bool is_front                [[front_facing]])
{
    float3 n = normalize(in.world_normal);
    if (!is_front) {
        n = -n;
    }
    uint mode = uint(u.rim_mode.w + 0.5);
    if (mode == 1u) {
        return float4(n * 0.5 + 0.5, 1.0);
    }

    float3 view_dir = normalize(u.cam_pos.xyz - in.world_pos);
    float3 albedo = u.base_color.xyz;
    if (mode == 2u && in.world_pos.z > u.fill_zfloor.w && in.world_normal.z < u.key_overhang.w) {
        albedo = float3(0.92, 0.16, 0.12);
    }

    float3 key_d = normalize(u.key_overhang.xyz);
    float3 fill_d = normalize(u.fill_zfloor.xyz);
    float3 rim_d = normalize(u.rim_mode.xyz);
    float ndotl_k = max(dot(n, key_d), 0.0);
    float ndotl_f = max(dot(n, fill_d), 0.0);
    float ndotl_r = max(dot(n, rim_d), 0.0);
    float3 h = normalize(key_d + view_dir);
    float spec = pow(max(dot(n, h), 0.0), 32.0) * 0.28;
    float lit = 0.14 + 0.72 * ndotl_k + 0.24 * ndotl_f + 0.22 * ndotl_r;
    float3 color = albedo * lit + float3(spec);
    return float4(color, 1.0);
}
