#include <metal_stdlib>
using namespace metal;

struct VertexIn {
    packed_float3 pos;
    packed_float3 normal;
    packed_float3 color;
};

struct Uniforms {
    float4x4 mvp;
    float4   key_overhang; // xyz = key_dir, w = overhang_thresh
    float4   fill_zfloor;  // xyz = fill_dir, w = z_floor
    float4   rim_mode;     // xyz = rim_dir, w = mode (as float: 0/1/2)
    float4   cam_pos;      // xyz = cam_pos, w = grid_step_mm
    float4   base_color;   // xyz = albedo, w = grid_radius_mm
    float4   clip_params;  // x = clip_z_mm, y = clip_enabled (0/1), z = band_mm, w = use_vert_color (0/1)
};

// Zero-length vectors (degenerate vertex normals, camera sitting exactly on a fragment)
// would otherwise produce NaN pixels from the 0/0 inside normalize(). Fall back to +Z.
static float3 safe_normalize(float3 v) {
    float len_sq = dot(v, v);
    return (len_sq > 1e-12) ? v * rsqrt(len_sq) : float3(0.0, 0.0, 1.0);
}

struct Varyings {
    float4 clip_pos [[position]];
    float3 world_pos;
    float3 world_normal;
    float3 vert_color;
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
    out.world_normal = safe_normalize(n);
    out.vert_color = float3(verts[vid].color);
    return out;
}

fragment float4 cad_fs(
    Varyings in                  [[stage_in]],
    constant Uniforms& u         [[buffer(1)]],
    bool is_front                [[front_facing]])
{
    if (u.clip_params.y > 0.5 && in.world_pos.z > u.clip_params.x) {
        discard_fragment();
    }
    float3 n = safe_normalize(in.world_normal);
    if (!is_front) {
        n = -n;
    }
    uint mode = uint(u.rim_mode.w + 0.5);
    if (mode == 1u) {
        return float4(n * 0.5 + 0.5, 1.0);
    }

    float3 view_dir = safe_normalize(u.cam_pos.xyz - in.world_pos);
    float3 albedo = (u.clip_params.w > 0.5) ? in.vert_color : u.base_color.xyz;
    if (u.clip_params.y > 0.5 && (u.clip_params.x - in.world_pos.z) < u.clip_params.z) {
        albedo = float3(0.95, 0.58, 0.14); // Section-cut amber highlight band
    } else if (!is_front && u.clip_params.y > 0.5) {
        albedo = float3(0.28, 0.34, 0.42); // Distinct cool interior wall tone
    } else if (mode == 2u && in.world_pos.z > u.fill_zfloor.w && in.world_normal.z < u.key_overhang.w) {
        albedo = float3(0.92, 0.16, 0.12);
    }

    float3 key_d = safe_normalize(u.key_overhang.xyz);
    float3 fill_d = safe_normalize(u.fill_zfloor.xyz);
    float3 rim_d = safe_normalize(u.rim_mode.xyz);
    float ndotl_k = max(dot(n, key_d), 0.0);
    float ndotl_f = max(dot(n, fill_d), 0.0);
    float ndotl_r = max(dot(n, rim_d), 0.0);
    float3 h = safe_normalize(key_d + view_dir);
    float spec = pow(max(dot(n, h), 0.0), 32.0) * 0.28;
    float lit = 0.14 + 0.72 * ndotl_k + 0.24 * ndotl_f + 0.22 * ndotl_r;
    float3 color = albedo * lit + float3(spec);
    return float4(color, 1.0);
}

// === Swiss Grid Dark anti-aliased build-plate ground plane ===
struct GridVaryings {
    float4 clip_pos [[position]];
    float3 world_pos;
};

vertex GridVaryings grid_vs(
    constant Uniforms& u [[buffer(1)]],
    uint vid             [[vertex_id]])
{
    const float2 corners[6] = {
        float2(-1.0, -1.0), float2( 1.0, -1.0), float2( 1.0,  1.0),
        float2(-1.0, -1.0), float2( 1.0,  1.0), float2(-1.0,  1.0)
    };
    float2 c = corners[vid];
    float rad = max(u.base_color.w, 10.0);
    float z = u.fill_zfloor.w - 0.06;
    float3 wp = float3(c.x * rad, c.y * rad, z);
    GridVaryings out;
    out.clip_pos = u.mvp * float4(wp, 1.0);
    out.world_pos = wp;
    return out;
}

static float grid_line(float2 coord, float step_mm, float width_px) {
    float2 uv = coord / max(step_mm, 1e-4);
    float2 g = abs(fract(uv - 0.5) - 0.5) / max(fwidth(uv), float2(1e-4));
    float d = min(g.x, g.y);
    return 1.0 - saturate(d / max(width_px, 0.5));
}

fragment float4 grid_fs(
    GridVaryings in      [[stage_in]],
    constant Uniforms& u [[buffer(1)]])
{
    float step_minor = max(u.cam_pos.w, 1.0);
    float step_major = step_minor * 5.0;
    float rad = max(u.base_color.w, 10.0);
    float dist = length(in.world_pos.xy);
    float fade = 1.0 - smoothstep(rad * 0.35, rad * 0.96, dist);
    if (fade <= 0.002) {
        discard_fragment();
    }

    float l_minor = grid_line(in.world_pos.xy, step_minor, 1.0) * 0.16;
    float l_major = grid_line(in.world_pos.xy, step_major, 1.2) * 0.30;
    float3 col = float3(0.32, 0.36, 0.42);
    float alpha = max(l_minor, l_major);

    // Subtle X (red-amber) and Y (teal-green) datum axes.
    float ax_w = max(fwidth(in.world_pos.y), 1e-4);
    float ay_w = max(fwidth(in.world_pos.x), 1e-4);
    float ax = 1.0 - saturate(abs(in.world_pos.y) / (ax_w * 1.4));
    float ay = 1.0 - saturate(abs(in.world_pos.x) / (ay_w * 1.4));
    if (ax > alpha) {
        col = float3(0.75, 0.24, 0.22);
        alpha = ax * 0.55;
    }
    if (ay > alpha) {
        col = float3(0.22, 0.65, 0.38);
        alpha = ay * 0.55;
    }

    alpha *= fade;
    if (alpha <= 0.004) {
        discard_fragment();
    }
    return float4(col, alpha);
}

// === Selection highlight & caliper overlay ===
struct OverlayVertex {
    packed_float3 pos;
    packed_float4 color;
};

struct OverlayVaryings {
    float4 clip_pos [[position]];
    float4 color;
    float3 world_pos;
};

vertex OverlayVaryings overlay_vs(
    const device OverlayVertex* verts [[buffer(0)]],
    constant Uniforms& u              [[buffer(1)]],
    uint vid                          [[vertex_id]])
{
    float3 p = float3(verts[vid].pos);
    OverlayVaryings out;
    float4 clip = u.mvp * float4(p, 1.0);
    // Metal NDC depth is [0, 1]; bias slightly toward the camera so coplanar
    // selection triangles never z-fight the base mesh. Only meaningful for
    // vertices in front of the camera (clip.w > 0): for clip.w <= 0 the sign of
    // the bias flips and would push geometry the wrong way.
    if (clip.w > 0.0) {
        clip.z = max(0.0, clip.z - 0.0002 * clip.w);
    }
    out.clip_pos = clip;
    out.color = verts[vid].color;
    out.world_pos = p;
    return out;
}

fragment float4 overlay_fs(
    OverlayVaryings in   [[stage_in]],
    constant Uniforms& u [[buffer(1)]])
{
    if (u.clip_params.y > 0.5 && in.world_pos.z > u.clip_params.x) {
        discard_fragment();
    }
    return in.color;
}

// === Swiss Grid Dark 2D screen-space HUD overlay ===
struct HudVertex {
    packed_float2 pos;
    packed_float4 color;
};

struct HudVaryings {
    float4 clip_pos [[position]];
    float4 color;
};

vertex HudVaryings hud_vs(
    const device HudVertex* verts [[buffer(0)]],
    uint vid                      [[vertex_id]])
{
    HudVaryings out;
    out.clip_pos = float4(float2(verts[vid].pos), 0.0, 1.0);
    out.color = float4(verts[vid].color);
    return out;
}

fragment float4 hud_fs(HudVaryings in [[stage_in]])
{
    // HUD palette constants are authored as sRGB hex; convert to linear for the sRGB render target.
    float3 lin = pow(max(in.color.rgb, float3(0.0)), float3(2.2));
    return float4(lin, in.color.a);
}
