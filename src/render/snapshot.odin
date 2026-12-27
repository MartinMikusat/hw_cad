package render

import "core:image"
import "core:image/png"
import "core:math"
import "hwcad:mesh"

// Role: Deterministic headless BVH ray-cast CAD snapshot renderer outputting PNG via core:image/png.
// Wiring: Consumes mesh.Tri_Mesh + mesh.BVH; shares camera/shading model with upcoming Metal viewport.

Shade_Mode :: enum u8 {
	Studio,
	Normal,
	DFM_Overhang,
}

Snapshot_Config :: struct {
	width:            int,
	height:           int,
	azimuth_deg:      f32,    // Camera horizontal angle around target (default 38 deg)
	elevation_deg:    f32,    // Camera elevation above XY plane (default 28 deg)
	fov_deg:          f32,    // Vertical field of view (default 35 deg)
	mode:             Shade_Mode,
	overhang_max_deg: f32,    // Red highlight threshold in DFM_Overhang mode (default 45 deg)
	base_rgb:         [3]f32, // Clean CAD clay/aluminum color
	bg_rgb:           [3]f32, // Top/studio background gradient base
}

DEFAULT_SNAPSHOT :: Snapshot_Config{
	width            = 640,
	height           = 480,
	azimuth_deg      = 38.0,
	elevation_deg    = 28.0,
	fov_deg          = 35.0,
	mode             = .Studio,
	overhang_max_deg = 45.0,
	base_rgb         = {0.72, 0.71, 0.68},
	bg_rgb           = {0.016, 0.019, 0.024},
}

v3_dot :: proc(a, b: [3]f32) -> f32 { return a[0]*b[0] + a[1]*b[1] + a[2]*b[2] }

v3_cross :: proc(a, b: [3]f32) -> [3]f32 {
	return {a[1]*b[2] - a[2]*b[1], a[2]*b[0] - a[0]*b[2], a[0]*b[1] - a[1]*b[0]}
}

v3_norm :: proc(v: [3]f32) -> [3]f32 {
	l := math.sqrt(v3_dot(v, v))
	if l < 1e-12 { return {0, 0, 1} }
	return {v[0]/l, v[1]/l, v[2]/l}
}

linear_to_srgb_u8 :: proc(x: f32) -> u8 {
	c := clamp(x, 0.0, 1.0)
	s := 12.92 * c if c <= 0.0031308 else 1.055 * math.pow(c, 1.0 / 2.4) - 0.055
	return u8(clamp(s * 255.0 + 0.5, 0.0, 255.0))
}

// Render Tri_Mesh + BVH into a tightly packed RGB8 byte buffer (width * height * 3).
render_rgb :: proc(
	m: ^mesh.Tri_Mesh,
	b: ^mesh.BVH,
	cfg := DEFAULT_SNAPSHOT,
	allocator := context.allocator,
) -> []u8 {
	w := max(cfg.width, 16)
	h := max(cfg.height, 16)
	pixels := make([]u8, w * h * 3, allocator)

	center := [3]f32{
		(m.bounds_min[0] + m.bounds_max[0]) * 0.5,
		(m.bounds_min[1] + m.bounds_max[1]) * 0.5,
		(m.bounds_min[2] + m.bounds_max[2]) * 0.5,
	}
	ext := [3]f32{
		m.bounds_max[0] - m.bounds_min[0],
		m.bounds_max[1] - m.bounds_min[1],
		m.bounds_max[2] - m.bounds_min[2],
	}
	diag := math.sqrt(ext[0]*ext[0] + ext[1]*ext[1] + ext[2]*ext[2])
	radius := max(diag * 0.5, 1.0)

	az := cfg.azimuth_deg * math.PI / 180.0
	el := cfg.elevation_deg * math.PI / 180.0
	fov := clamp(cfg.fov_deg, 10.0, 90.0) * math.PI / 180.0
	half_h := math.tan(fov * 0.5)
	aspect := f32(w) / f32(h)
	half_w := half_h * aspect

	dist := radius / math.sin(fov * 0.5) * 1.25
	cam_dir := [3]f32{math.cos(el) * math.cos(az), math.cos(el) * math.sin(az), math.sin(el)}
	cam_pos := [3]f32{center[0] + cam_dir[0]*dist, center[1] + cam_dir[1]*dist, center[2] + cam_dir[2]*dist}

	forward := v3_norm({center[0] - cam_pos[0], center[1] - cam_pos[1], center[2] - cam_pos[2]})
	right := v3_norm(v3_cross(forward, {0, 0, 1}))
	up := v3_cross(right, forward)

	// Studio 3-point lighting anchored in camera/world frame.
	key_l := v3_norm({right[0]*0.55 + up[0]*0.65 - forward[0]*0.55,
	                  right[1]*0.55 + up[1]*0.65 - forward[1]*0.55,
	                  right[2]*0.55 + up[2]*0.65 - forward[2]*0.55})
	fill_l := v3_norm({-right[0]*0.7 + up[0]*0.25 - forward[0]*0.4,
	                   -right[1]*0.7 + up[1]*0.25 - forward[1]*0.4,
	                   -right[2]*0.7 + up[2]*0.25 - forward[2]*0.4})
	rim_l := v3_norm({forward[0]*0.6 + up[0]*0.7,
	                  forward[1]*0.6 + up[1]*0.7,
	                  forward[2]*0.6 + up[2]*0.7})

	overhang_thresh := -math.sin(cfg.overhang_max_deg * math.PI / 180.0)
	z_floor := m.bounds_min[2] + 0.05

	for py := 0; py < h; py += 1 {
		ny := (1.0 - 2.0 * (f32(py) + 0.5) / f32(h)) * half_h
		grad := 1.0 - f32(py) / f32(max(h - 1, 1))
		bg := [3]f32{
			cfg.bg_rgb[0] * (0.75 + 0.5 * grad),
			cfg.bg_rgb[1] * (0.75 + 0.5 * grad),
			cfg.bg_rgb[2] * (0.75 + 0.5 * grad),
		}
		for px := 0; px < w; px += 1 {
			nx := (2.0 * (f32(px) + 0.5) / f32(w) - 1.0) * half_w
			dir := v3_norm({
				forward[0] + right[0]*nx + up[0]*ny,
				forward[1] + right[1]*nx + up[1]*ny,
				forward[2] + right[2]*nx + up[2]*ny,
			})
			hit := mesh.bvh_ray_nearest(b, m, cam_pos, dir, dist + diag * 2.0)
			rgb := bg
			if hit.hit {
				n := [3]f32{m.nx[hit.tri], m.ny[hit.tri], m.nz[hit.tri]}
				if v3_dot(n, dir) > 0 {
					n = {-n[0], -n[1], -n[2]}
				}
				switch cfg.mode {
				case .Normal:
					rgb = {n[0]*0.5 + 0.5, n[1]*0.5 + 0.5, n[2]*0.5 + 0.5}
				case .Studio, .DFM_Overhang:
					albedo := cfg.base_rgb
					if cfg.mode == .DFM_Overhang && m.cz[hit.tri] > z_floor && m.nz[hit.tri] < overhang_thresh {
						albedo = {0.92, 0.22, 0.16}
					}
					ndotl_k := max(v3_dot(n, key_l), 0.0)
					ndotl_f := max(v3_dot(n, fill_l), 0.0)
					ndotl_r := max(v3_dot(n, rim_l), 0.0)
					// Half-vector specular for machined/PLA sheen.
					hv := v3_norm({key_l[0] - dir[0], key_l[1] - dir[1], key_l[2] - dir[2]})
					spec := math.pow(max(v3_dot(n, hv), 0.0), 28.0) * 0.22
					lit := 0.16 + 0.72 * ndotl_k + 0.24 * ndotl_f + 0.18 * ndotl_r
					rgb = {
						albedo[0] * lit + spec,
						albedo[1] * lit + spec,
						albedo[2] * lit + spec,
					}
				}
			}
			off := (py * w + px) * 3
			pixels[off + 0] = linear_to_srgb_u8(rgb[0])
			pixels[off + 1] = linear_to_srgb_u8(rgb[1])
			pixels[off + 2] = linear_to_srgb_u8(rgb[2])
		}
	}
	return pixels
}

save_png :: proc(
	path: string,
	m: ^mesh.Tri_Mesh,
	b: ^mesh.BVH,
	cfg := DEFAULT_SNAPSHOT,
) -> (err: image.Error) {
	w := max(cfg.width, 16)
	h := max(cfg.height, 16)
	pixels := render_rgb(m, b, cfg, context.allocator)
	defer delete(pixels)
	rgb_triples := (cast([^][3]u8)raw_data(pixels))[:w * h]
	img, ok := image.pixels_to_image(rgb_triples, w, h)
	if !ok {
		return .Invalid_Image_Dimensions
	}
	return png.save_to_file(path, &img)
}
