#include "render.h"

#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "synthetic_assets.h"
#include "vehicle.h"

#define RENDER_MAX_TRIS 32768
#define RENDER_PI 3.14159265358979323846f
#define CAMERA_LOW_SPEED 0.75f
#define CAMERA_FULL_SPEED 2.0f
#define CAMERA_REVERSE_SPEED 0.5f

typedef struct {
	float x, y, z;
} Vec3;

typedef struct {
	float x, y;
} Vec2;

typedef struct {
	float x, y, z;
} ViewVert;

typedef struct {
	float x0, y0, x1, y1, x2, y2;
	float inv_z0, inv_z1, inv_z2;
	uint32_t color;
	uint8_t alpha;
	uint8_t write_depth;
} DrawTri;

typedef struct {
	Vec3 eye;
	Vec3 right;
	Vec3 up;
	Vec3 forward;
	float focal;
	float near_z;
	float cx, cy;
} Camera;

struct Renderer {
	HWND window;
	int width;
	int height;
	HDC memory_dc;
	HBITMAP bitmap;
	HGDIOBJ old_bitmap;
	HGDIOBJ font;
	HGDIOBJ old_font;
	int owns_font;
	uint32_t *pixels;
	float *depth_pixels;
	DrawTri draw_tris[RENDER_MAX_TRIS];
	int draw_count;
	int geometry_overflow;
	int synthetic_scene;
	int camera_initialized;
	int have_previous_elapsed;
	Vec3 camera_anchor;
	float camera_yaw;
	float camera_boom_scale;
	float previous_elapsed_seconds;
	LARGE_INTEGER fps_frequency;
	LARGE_INTEGER fps_last_time;
	double fps_accum_seconds;
	int fps_frames;
	float fps_value;
};

static Vec3 vec3(float x, float y, float z)
{
	Vec3 v = { x, y, z };
	return v;
}

static Vec3 vec3_add(Vec3 a, Vec3 b)
{
	return vec3(a.x + b.x, a.y + b.y, a.z + b.z);
}

static Vec3 vec3_sub(Vec3 a, Vec3 b)
{
	return vec3(a.x - b.x, a.y - b.y, a.z - b.z);
}

static Vec3 vec3_mul(Vec3 a, float scale)
{
	return vec3(a.x * scale, a.y * scale, a.z * scale);
}

static float vec3_dot(Vec3 a, Vec3 b)
{
	return a.x * b.x + a.y * b.y + a.z * b.z;
}

static Vec3 vec3_cross(Vec3 a, Vec3 b)
{
	return vec3(
		a.y * b.z - a.z * b.y,
		a.z * b.x - a.x * b.z,
		a.x * b.y - a.y * b.x);
}

static Vec3 vec3_normalize(Vec3 v)
{
	float length = sqrtf(vec3_dot(v, v));
	if (length > 1e-20f)
		return vec3_mul(v, 1.0f / length);
	return vec3(0.0f, 1.0f, 0.0f);
}

static int vec3_is_finite(Vec3 v)
{
	return isfinite(v.x) && isfinite(v.y) && isfinite(v.z);
}

static Vec3 rotate_vector(const GmMat3 *rot, Vec3 local)
{
	return vec3(
		rot->m[0] * local.x + rot->m[1] * local.y + rot->m[2] * local.z,
		rot->m[3] * local.x + rot->m[4] * local.y + rot->m[5] * local.z,
		rot->m[6] * local.x + rot->m[7] * local.y + rot->m[8] * local.z);
}

static Vec3 state_transform_point(const CHmsStateDyna *state, Vec3 local)
{
	Vec3 rotated = rotate_vector(&state->rot, local);
	return vec3(
		rotated.x + state->pos.x,
		rotated.y + state->pos.y,
		rotated.z + state->pos.z);
}

static uint32_t rgb_color(unsigned r, unsigned g, unsigned b)
{
	if (r > 255) r = 255;
	if (g > 255) g = 255;
	if (b > 255) b = 255;
	return (r << 16) | (g << 8) | b;
}

static uint32_t shade_color(uint32_t base, float brightness)
{
	unsigned r = (unsigned)((float)((base >> 16) & 0xff) * brightness + 0.5f);
	unsigned g = (unsigned)((float)((base >> 8) & 0xff) * brightness + 0.5f);
	unsigned b = (unsigned)((float)(base & 0xff) * brightness + 0.5f);
	return rgb_color(r, g, b);
}

static void transform_to_view(
	const Camera *camera, Vec3 point, ViewVert *out)
{
	Vec3 rel = vec3_sub(point, camera->eye);
	out->x = vec3_dot(rel, camera->right);
	out->y = vec3_dot(rel, camera->up);
	out->z = vec3_dot(rel, camera->forward);
}

static ViewVert clip_intersect(ViewVert a, ViewVert b, float near_z)
{
	float denominator = b.z - a.z;
	float t = 1.0f;
	if (fabsf(denominator) > 1e-20f)
		t = (near_z - a.z) / denominator;
	ViewVert out;
	out.x = a.x + (b.x - a.x) * t;
	out.y = a.y + (b.y - a.y) * t;
	out.z = near_z;
	return out;
}

static void submit_triangle_ex(
	Renderer *renderer, const Camera *camera, Vec3 a, Vec3 b, Vec3 c,
	Vec3 normal, uint32_t base_color, float depth_bias,
	uint8_t alpha, uint8_t write_depth)
{
	if (!vec3_is_finite(a) || !vec3_is_finite(b) ||
		!vec3_is_finite(c) || !vec3_is_finite(normal))
		return;
	Vec3 centroid = vec3_mul(vec3_add(vec3_add(a, b), c), 1.0f / 3.0f);
	if (vec3_dot(normal, vec3_sub(camera->eye, centroid)) <= 0.0f)
		return;

	static const Vec3 light = { -0.42f, 0.80f, 0.42f };
	float diffuse = vec3_dot(normal, light);
	if (diffuse < 0.0f)
		diffuse = 0.0f;
	float brightness = 0.55f + 0.45f * diffuse;
	uint32_t color = shade_color(base_color, brightness);

	ViewVert input[3];
	transform_to_view(camera, a, &input[0]);
	transform_to_view(camera, b, &input[1]);
	transform_to_view(camera, c, &input[2]);
	for (int i = 0; i < 3; ++i) {
		if (!isfinite(input[i].x) || !isfinite(input[i].y) ||
			!isfinite(input[i].z))
			return;
	}

	const float near_z = camera->near_z;
	ViewVert clipped[6];
	int clipped_count = 0;
	for (int i = 0; i < 3; ++i) {
		ViewVert p = input[i];
		ViewVert q = input[(i + 1) % 3];
		int p_inside = p.z >= near_z;
		int q_inside = q.z >= near_z;
		if (p_inside && q_inside) {
			clipped[clipped_count++] = q;
		} else if (p_inside && !q_inside) {
			clipped[clipped_count++] = clip_intersect(p, q, near_z);
		} else if (!p_inside && q_inside) {
			clipped[clipped_count++] = clip_intersect(p, q, near_z);
			clipped[clipped_count++] = q;
		}
	}
	if (clipped_count < 3)
		return;
	Vec2 projected[6];
	for (int i = 0; i < clipped_count; ++i) {
		projected[i].x = camera->cx + camera->focal * clipped[i].x / clipped[i].z;
		projected[i].y = camera->cy - camera->focal * clipped[i].y / clipped[i].z;
		if (!isfinite(projected[i].x) || !isfinite(projected[i].y))
			return;
	}
	for (int i = 1; i + 1 < clipped_count; ++i) {
		if (renderer->draw_count >= RENDER_MAX_TRIS) {
			renderer->geometry_overflow = 1;
			return;
		}
		float z0 = clipped[0].z + depth_bias;
		float z1 = clipped[i].z + depth_bias;
		float z2 = clipped[i + 1].z + depth_bias;
		if (z0 <= 0.001f || z1 <= 0.001f || z2 <= 0.001f)
			return;
		DrawTri *tri = &renderer->draw_tris[renderer->draw_count++];
		tri->x0 = projected[0].x; tri->y0 = projected[0].y;
		tri->x1 = projected[i].x; tri->y1 = projected[i].y;
		tri->x2 = projected[i + 1].x; tri->y2 = projected[i + 1].y;
		tri->inv_z0 = 1.0f / z0;
		tri->inv_z1 = 1.0f / z1;
		tri->inv_z2 = 1.0f / z2;
		tri->color = color;
		tri->alpha = alpha;
		tri->write_depth = write_depth;
	}
}

static void submit_triangle(
	Renderer *renderer, const Camera *camera, Vec3 a, Vec3 b, Vec3 c,
	Vec3 normal, uint32_t base_color)
{
	submit_triangle_ex(renderer, camera, a, b, c, normal, base_color,
		0.0f, 255, 1);
}

static void submit_quad_ex(
	Renderer *renderer, const Camera *camera, Vec3 a, Vec3 b, Vec3 c,
	Vec3 d, Vec3 normal, uint32_t color, float depth_bias,
	uint8_t alpha, uint8_t write_depth)
{
	submit_triangle_ex(renderer, camera, a, b, c, normal, color,
		depth_bias, alpha, write_depth);
	submit_triangle_ex(renderer, camera, a, c, d, normal, color,
		depth_bias, alpha, write_depth);
}

static void submit_quad(
	Renderer *renderer, const Camera *camera, Vec3 a, Vec3 b, Vec3 c,
	Vec3 d, uint32_t color)
{
	Vec3 normal = vec3_normalize(vec3_cross(vec3_sub(b, a), vec3_sub(c, a)));
	submit_quad_ex(renderer, camera, a, b, c, d, normal, color,
		0.0f, 255, 1);
}

static uint32_t track_material_color(uint16_t material)
{
	switch (material) {
	case SYNTHETIC_MAT_FLOOR: return rgb_color(78, 88, 102);
	case SYNTHETIC_MAT_WALL: return rgb_color(176, 74, 58);
	case SYNTHETIC_MAT_RAMP: return rgb_color(202, 164, 66);
	case SYNTHETIC_MAT_START_PAD: return rgb_color(44, 160, 98);
	case SYNTHETIC_MAT_MARKER: return rgb_color(44, 114, 190);
	case 5: return rgb_color(76, 138, 78);
	case 6: return rgb_color(136, 104, 70);
	case 7: return rgb_color(118, 126, 146);
	default: return rgb_color(128, 128, 128);
	}
}

static void build_track_triangles(
	Renderer *renderer, const Camera *camera, const TmnfTrack *track)
{
	if (track == NULL || track->mesh_count == 0)
		return;
	for (uint32_t m = 0; m < track->mesh_count; ++m) {
		const GmSurfMesh *mesh = &track->meshes[m];
		for (uint32_t f = 0; f < mesh->face_count; ++f) {
			const GmSurfMeshFace *face = &mesh->faces[f];
			const GmVec3 *v0 = &mesh->vertices[face->vertex[0]];
			const GmVec3 *v1 = &mesh->vertices[face->vertex[1]];
			const GmVec3 *v2 = &mesh->vertices[face->vertex[2]];
			Vec3 a = vec3(v0->x, v0->y, v0->z);
			Vec3 b = vec3(v1->x, v1->y, v1->z);
			Vec3 c = vec3(v2->x, v2->y, v2->z);
			Vec3 normal = vec3_normalize(vec3(face->normal.x,
				face->normal.y, face->normal.z));
			submit_triangle(renderer, camera, a, b, c, normal,
				track_material_color(face->material_index));
		}
	}
}

static void submit_flat_marking(
	Renderer *renderer, const Camera *camera,
	float x0, float z0, float x1, float z1, float y, uint32_t color)
{
	Vec3 a = vec3(x0, y, z0);
	Vec3 b = vec3(x0, y, z1);
	Vec3 c = vec3(x1, y, z1);
	Vec3 d = vec3(x1, y, z0);
	submit_quad_ex(renderer, camera, a, b, c, d,
		vec3(0.0f, 1.0f, 0.0f), color, -0.003f, 255, 1);
}

static Vec3 ramp_marking_point(
	const SyntheticTrackLayout *layout, float x, float z)
{
	float slope = layout->ramp_height / (layout->ramp_z1 - layout->ramp_z0);
	return vec3(x, slope * (z - layout->ramp_z0) + 0.025f, z);
}

static void submit_ramp_line(
	Renderer *renderer, const Camera *camera,
	const SyntheticTrackLayout *layout,
	float x0, float z0, float x1, float z1, float width, uint32_t color)
{
	float dx = x1 - x0;
	float dz = z1 - z0;
	float length = sqrtf(dx * dx + dz * dz);
	if (length < 1e-5f)
		return;
	float px = -dz / length * width * 0.5f;
	float pz = dx / length * width * 0.5f;
	Vec3 a = ramp_marking_point(layout, x0 + px, z0 + pz);
	Vec3 b = ramp_marking_point(layout, x0 - px, z0 - pz);
	Vec3 c = ramp_marking_point(layout, x1 - px, z1 - pz);
	Vec3 d = ramp_marking_point(layout, x1 + px, z1 + pz);
	Vec3 normal = vec3_normalize(vec3(0.0f,
		layout->ramp_z1 - layout->ramp_z0, -layout->ramp_height));
	submit_quad_ex(renderer, camera, a, b, c, d, normal, color,
		-0.003f, 255, 1);
}

static void submit_vertical_panel(
	Renderer *renderer, const Camera *camera,
	Vec3 a, Vec3 b, Vec3 c, Vec3 d, Vec3 normal, uint32_t color)
{
	submit_quad_ex(renderer, camera, a, b, c, d, normal, color,
		-0.002f, 255, 1);
}

static void build_track_decorations(
	Renderer *renderer, const Camera *camera)
{
	if (!renderer->synthetic_scene)
		return;
	const SyntheticTrackLayout *layout = SyntheticAssets_GetTrackLayout();
	const float extent = layout->arena_half_extent;
	const uint32_t grid_color = rgb_color(94, 106, 120);
	const uint32_t stripe_color = rgb_color(224, 232, 236);
	const uint32_t warm_stripe = rgb_color(255, 224, 142);

	/* Subtle floor seams retain the scale of the 20 m collision grid. */
	for (int i = 1; i < layout->floor_grid_cells; ++i) {
		float p = -extent + (float)i * layout->floor_cell_size;
		submit_flat_marking(renderer, camera,
			p - 0.025f, -extent, p + 0.025f, extent, 0.006f, grid_color);
		submit_flat_marking(renderer, camera,
			-extent, p - 0.025f, extent, p + 0.025f, 0.006f, grid_color);
	}

	/* Dashed central and ramp-approach guides. */
	for (float z = -45.0f; z < 3.0f; z += 6.0f) {
		submit_flat_marking(renderer, camera,
			-0.07f, z, 0.07f, z + 3.0f, 0.008f, stripe_color);
	}
	for (int side = -1; side <= 1; side += 2) {
		float x = side * (layout->ramp_inner_x + layout->ramp_outer_x) * 0.5f;
		for (float z = -17.0f; z < 3.0f; z += 6.0f) {
			submit_flat_marking(renderer, camera,
				x - 0.07f, z, x + 0.07f, z + 3.0f, 0.008f, warm_stripe);
		}
	}

	/* Start-pad border and starting-grid slots. */
	{
		float hx = layout->start_pad_half_x;
		float hz = layout->start_pad_half_z;
		float cz = layout->start_pad_center_z;
		float y = layout->start_pad_y + 0.006f;
		submit_flat_marking(renderer, camera, -hx + 0.12f, cz - hz,
			-hx + 0.28f, cz + hz, y, warm_stripe);
		submit_flat_marking(renderer, camera, hx - 0.28f, cz - hz,
			hx - 0.12f, cz + hz, y, warm_stripe);
		submit_flat_marking(renderer, camera, -hx, cz - hz,
			hx, cz - hz + 0.14f, y, stripe_color);
		submit_flat_marking(renderer, camera, -hx, cz + hz - 0.14f,
			hx, cz + hz, y, stripe_color);
		for (int i = -1; i <= 1; ++i) {
			float z = cz + (float)i * 2.0f;
			submit_flat_marking(renderer, camera,
				-hx + 0.35f, z - 0.045f, hx - 0.35f, z + 0.045f,
				y, stripe_color);
		}
	}

	/* Ramp edge strips and three V-shaped chevrons per ramp. */
	for (int side = -1; side <= 1; side += 2) {
		float x0 = side < 0 ? -layout->ramp_outer_x : layout->ramp_inner_x;
		float x1 = side < 0 ? -layout->ramp_inner_x : layout->ramp_outer_x;
		float center = (x0 + x1) * 0.5f;
		float z0 = layout->ramp_z0 + 0.35f;
		float z1 = layout->ramp_z1 - 0.35f;
		submit_ramp_line(renderer, camera, layout,
			x0 + 0.20f, z0, x0 + 0.20f, z1, 0.28f, stripe_color);
		submit_ramp_line(renderer, camera, layout,
			x1 - 0.20f, z0, x1 - 0.20f, z1, 0.28f, stripe_color);
		for (int j = 0; j < 3; ++j) {
			float z = layout->ramp_z0 + 5.0f + (float)j * 5.0f;
			float reach = (x1 - x0) * 0.28f;
			submit_ramp_line(renderer, camera, layout,
				center - reach, z - 1.1f, center, z + 1.0f,
				0.30f, warm_stripe);
			submit_ramp_line(renderer, camera, layout,
				center, z + 1.0f, center + reach, z - 1.1f,
				0.30f, warm_stripe);
		}
	}

	/* Bright wall caps and alternating inward-facing panels. */
	{
		float outer = layout->wall_outer_extent;
		float top = layout->wall_height + 0.025f;
		uint32_t cap_color = rgb_color(232, 148, 104);
		submit_flat_marking(renderer, camera, -outer, -outer,
			-extent, outer, top, cap_color);
		submit_flat_marking(renderer, camera, extent, -outer,
			outer, outer, top, cap_color);
		submit_flat_marking(renderer, camera, -outer, extent,
			outer, outer, top, cap_color);
		submit_flat_marking(renderer, camera, -outer, -outer,
			outer, -extent, top, cap_color);

		for (int i = 0; i < layout->floor_grid_cells; ++i) {
			float p0 = -extent + (float)i * layout->floor_cell_size;
			float p1 = p0 + layout->floor_cell_size;
			float y0 = 0.35f;
			float y1 = layout->wall_height - 0.35f;
			uint32_t color = (i & 1) ? rgb_color(158, 66, 54) :
				rgb_color(198, 88, 68);
			float west = -extent + 0.03f;
			float east = extent - 0.03f;
			float south = -extent + 0.03f;
			float north = extent - 0.03f;
			submit_vertical_panel(renderer, camera,
				vec3(west, y0, p0), vec3(west, y0, p1),
				vec3(west, y1, p1), vec3(west, y1, p0),
				vec3(1.0f, 0.0f, 0.0f), color);
			submit_vertical_panel(renderer, camera,
				vec3(east, y0, p0), vec3(east, y0, p1),
				vec3(east, y1, p1), vec3(east, y1, p0),
				vec3(-1.0f, 0.0f, 0.0f), color);
			submit_vertical_panel(renderer, camera,
				vec3(p0, y0, south), vec3(p1, y0, south),
				vec3(p1, y1, south), vec3(p0, y1, south),
				vec3(0.0f, 0.0f, 1.0f), color);
			submit_vertical_panel(renderer, camera,
				vec3(p0, y0, north), vec3(p1, y0, north),
				vec3(p1, y1, north), vec3(p0, y1, north),
				vec3(0.0f, 0.0f, -1.0f), color);
		}
	}

	/* Marker top caps and a light band on all four sides. */
	for (uint32_t i = 0; i < 4; ++i) {
		float x = layout->marker_positions[i][0];
		float z = layout->marker_positions[i][1];
		float h = layout->marker_half_extent;
		float top = layout->marker_height;
		submit_flat_marking(renderer, camera,
			x - h, z - h, x + h, z + h, top + 0.025f,
			rgb_color(100, 174, 232));
		float y0 = top - 0.85f;
		float y1 = top - 0.50f;
		uint32_t band = rgb_color(222, 238, 248);
		submit_vertical_panel(renderer, camera,
			vec3(x - h - 0.02f, y0, z - h), vec3(x - h - 0.02f, y0, z + h),
			vec3(x - h - 0.02f, y1, z + h), vec3(x - h - 0.02f, y1, z - h),
			vec3(-1.0f, 0.0f, 0.0f), band);
		submit_vertical_panel(renderer, camera,
			vec3(x + h + 0.02f, y0, z - h), vec3(x + h + 0.02f, y0, z + h),
			vec3(x + h + 0.02f, y1, z + h), vec3(x + h + 0.02f, y1, z - h),
			vec3(1.0f, 0.0f, 0.0f), band);
		submit_vertical_panel(renderer, camera,
			vec3(x - h, y0, z - h - 0.02f), vec3(x + h, y0, z - h - 0.02f),
			vec3(x + h, y1, z - h - 0.02f), vec3(x - h, y1, z - h - 0.02f),
			vec3(0.0f, 0.0f, -1.0f), band);
		submit_vertical_panel(renderer, camera,
			vec3(x - h, y0, z + h + 0.02f), vec3(x + h, y0, z + h + 0.02f),
			vec3(x + h, y1, z + h + 0.02f), vec3(x - h, y1, z + h + 0.02f),
			vec3(0.0f, 0.0f, 1.0f), band);
	}
}

static void submit_car_box(
	Renderer *renderer, const Camera *camera, const CHmsStateDyna *state,
	Vec3 center, Vec3 half, uint32_t color)
{
	Vec3 p[8];
	int index = 0;
	for (int ix = -1; ix <= 1; ix += 2) {
		for (int iy = -1; iy <= 1; iy += 2) {
			for (int iz = -1; iz <= 1; iz += 2) {
				Vec3 local = vec3(
					center.x + (float)ix * half.x,
					center.y + (float)iy * half.y,
					center.z + (float)iz * half.z);
				p[index++] = state_transform_point(state, local);
			}
		}
	}
	/* Index bits: ix*4 + iy*2 + iz with -1 -> bit 0, +1 -> bit 1. */
	/* +X */
	submit_quad(renderer, camera, p[4], p[6], p[7], p[5], color);
	/* -X */
	submit_quad(renderer, camera, p[0], p[1], p[3], p[2], color);
	/* +Y */
	submit_quad(renderer, camera, p[2], p[3], p[7], p[6], color);
	/* -Y */
	submit_quad(renderer, camera, p[0], p[4], p[5], p[1], color);
	/* +Z */
	submit_quad(renderer, camera, p[1], p[5], p[7], p[3], color);
	/* -Z */
	submit_quad(renderer, camera, p[0], p[2], p[6], p[4], color);
}

static void submit_car_quad_hint(
	Renderer *renderer, const Camera *camera, const CHmsStateDyna *state,
	Vec3 a, Vec3 b, Vec3 c, Vec3 d, Vec3 outward_hint, uint32_t color)
{
	Vec3 normal = vec3_normalize(vec3_cross(vec3_sub(b, a), vec3_sub(c, a)));
	if (vec3_dot(normal, outward_hint) < 0.0f)
		normal = vec3_mul(normal, -1.0f);
	Vec3 world_normal = vec3_normalize(rotate_vector(&state->rot, normal));
	submit_quad_ex(renderer, camera,
		state_transform_point(state, a), state_transform_point(state, b),
		state_transform_point(state, c), state_transform_point(state, d),
		world_normal, color, 0.0f, 255, 1);
}

typedef struct {
	float z;
	float half_width;
	float bottom;
	float top;
} CarSection;

static void car_section_points(const CarSection *section, Vec3 points[4])
{
	points[0] = vec3(-section->half_width, section->bottom, section->z);
	points[1] = vec3(section->half_width, section->bottom, section->z);
	points[2] = vec3(section->half_width, section->top, section->z);
	points[3] = vec3(-section->half_width, section->top, section->z);
}

static void submit_car_hull(
	Renderer *renderer, const Camera *camera, const CHmsStateDyna *state,
	const SyntheticVehicleMetrics *metrics, uint32_t color)
{
	float rear = metrics->body_center_z[2] - metrics->body_radius_z;
	float front = metrics->body_center_z[0] + metrics->body_radius_z;
	float half_width = metrics->body_center_x[1] + metrics->body_radius_x;
	float bottom = metrics->body_center_y - metrics->body_radius_y;
	float top = metrics->body_center_y + metrics->body_radius_y;
	float length = front - rear;
	CarSection sections[6] = {
		{ rear, half_width * 0.58f, bottom + 0.08f, top - 0.08f },
		{ rear + length * 0.19f, half_width * 0.90f, bottom, top },
		{ rear + length * 0.45f, half_width, bottom, top },
		{ front - length * 0.45f, half_width, bottom, top },
		{ front - length * 0.19f, half_width * 0.90f, bottom, top },
		{ front, half_width * 0.58f, bottom + 0.08f, top - 0.08f },
	};
	for (int i = 0; i + 1 < 6; ++i) {
		Vec3 a[4], b[4];
		car_section_points(&sections[i], a);
		car_section_points(&sections[i + 1], b);
		submit_car_quad_hint(renderer, camera, state,
			a[3], b[3], b[2], a[2], vec3(0.0f, 1.0f, 0.0f), color);
		submit_car_quad_hint(renderer, camera, state,
			a[0], a[1], b[1], b[0], vec3(0.0f, -1.0f, 0.0f), color);
		submit_car_quad_hint(renderer, camera, state,
			a[0], b[0], b[3], a[3], vec3(-1.0f, 0.0f, 0.0f), color);
		submit_car_quad_hint(renderer, camera, state,
			a[1], a[2], b[2], b[1], vec3(1.0f, 0.0f, 0.0f), color);
	}
	Vec3 first[4], last[4];
	car_section_points(&sections[0], first);
	car_section_points(&sections[5], last);
	submit_car_quad_hint(renderer, camera, state,
		first[0], first[3], first[2], first[1],
		vec3(0.0f, 0.0f, -1.0f), color);
	submit_car_quad_hint(renderer, camera, state,
		last[0], last[1], last[2], last[3],
		vec3(0.0f, 0.0f, 1.0f), color);
}

static GmMat3 mat3_identity(void)
{
	GmMat3 result = { {
		1.0f, 0.0f, 0.0f,
		0.0f, 1.0f, 0.0f,
		0.0f, 0.0f, 1.0f,
	} };
	return result;
}

static int mat3_is_valid(const GmMat3 *matrix)
{
	for (int i = 0; i < 9; ++i) {
		if (!isfinite(matrix->m[i]))
			return 0;
	}
	float determinant =
		matrix->m[0] * (matrix->m[4] * matrix->m[8] - matrix->m[5] * matrix->m[7]) -
		matrix->m[1] * (matrix->m[3] * matrix->m[8] - matrix->m[5] * matrix->m[6]) +
		matrix->m[2] * (matrix->m[3] * matrix->m[7] - matrix->m[4] * matrix->m[6]);
	return isfinite(determinant) && fabsf(determinant) > 1e-6f;
}

static GmMat3 mat3_multiply(const GmMat3 *a, const GmMat3 *b)
{
	GmMat3 result;
	for (int row = 0; row < 3; ++row) {
		for (int column = 0; column < 3; ++column) {
			result.m[row * 3 + column] =
				a->m[row * 3] * b->m[column] +
				a->m[row * 3 + 1] * b->m[3 + column] +
				a->m[row * 3 + 2] * b->m[6 + column];
		}
	}
	return result;
}

static GmMat3 wheel_contact_basis(const CSceneVehicleCarWheelRealTimeState *real_time)
{
	Vec3 normal = vec3(real_time->field90.x,
		real_time->field90.y, real_time->field90.z);
	if (!vec3_is_finite(normal) || vec3_dot(normal, normal) < 1e-12f)
		return mat3_identity();
	normal = vec3_normalize(normal);
	Vec3 tangent_x = vec3(
		normal.y * normal.y + normal.z * normal.z,
		-normal.x * normal.y,
		-normal.x * normal.z);
	if (vec3_dot(tangent_x, tangent_x) < 1e-12f)
		return mat3_identity();
	tangent_x = vec3_normalize(tangent_x);
	Vec3 tangent_z = vec3_normalize(vec3_cross(tangent_x, normal));
	GmMat3 result = { {
		tangent_x.x, normal.x, tangent_z.x,
		tangent_x.y, normal.y, tangent_z.y,
		tangent_x.z, normal.z, tangent_z.z,
	} };
	return result;
}

typedef struct {
	Vec3 center;
	GmMat3 rotation;
} WheelTransform;

static WheelTransform make_wheel_transform(
	const CSceneVehicleCarWheel *wheel,
	const SyntheticVehicleMetrics *metrics)
{
	const CSceneVehicleCarWheelRealTimeState *real_time = &wheel->real_time;
	GmMat3 basis0 = mat3_is_valid(&real_time->basis0) ?
		real_time->basis0 : mat3_identity();
	GmMat3 basis1 = mat3_is_valid(&real_time->basis1) ?
		real_time->basis1 : wheel_contact_basis(real_time);
	float phase = isfinite(real_time->rotation_phase) ?
		real_time->rotation_phase : 0.0f;
	float cosine = cosf(phase);
	float sine = sinf(phase);
	GmMat3 spin = { {
		1.0f, 0.0f, 0.0f,
		0.0f, cosine, -sine,
		0.0f, sine, cosine,
	} };
	GmMat3 contact_and_steer = mat3_multiply(&basis0, &basis1);
	WheelTransform result;
	result.rotation = mat3_multiply(&contact_and_steer, &spin);
	float damper = isfinite(real_time->damper_absorb) ?
		real_time->damper_absorb : metrics->suspension_rest;
	result.center = vec3(wheel->offset_from_vehicle.x,
		wheel->offset_from_vehicle.y - damper, wheel->offset_from_vehicle.z);
	return result;
}

static Vec3 wheel_transform_point(
	const CHmsStateDyna *state, const WheelTransform *transform, Vec3 local)
{
	Vec3 rotated = rotate_vector(&transform->rotation, local);
	return state_transform_point(state, vec3_add(transform->center, rotated));
}

static Vec3 wheel_transform_normal(
	const CHmsStateDyna *state, const WheelTransform *transform,
	Vec3 local, Vec3 outward_hint)
{
	Vec3 normal = vec3_normalize(local);
	if (vec3_dot(normal, outward_hint) < 0.0f)
		normal = vec3_mul(normal, -1.0f);
	return vec3_normalize(rotate_vector(&state->rot,
		rotate_vector(&transform->rotation, normal)));
}

static void submit_wheel_quad(
	Renderer *renderer, const Camera *camera, const CHmsStateDyna *state,
	const WheelTransform *transform,
	Vec3 a, Vec3 b, Vec3 c, Vec3 d, Vec3 outward_hint, uint32_t color)
{
	Vec3 local_normal = vec3_cross(vec3_sub(b, a), vec3_sub(c, a));
	Vec3 normal = wheel_transform_normal(state, transform,
		local_normal, outward_hint);
	submit_quad_ex(renderer, camera,
		wheel_transform_point(state, transform, a),
		wheel_transform_point(state, transform, b),
		wheel_transform_point(state, transform, c),
		wheel_transform_point(state, transform, d),
		normal, color, 0.0f, 255, 1);
}

static void submit_wheel_triangle(
	Renderer *renderer, const Camera *camera, const CHmsStateDyna *state,
	const WheelTransform *transform,
	Vec3 a, Vec3 b, Vec3 c, Vec3 outward_hint, uint32_t color)
{
	Vec3 local_normal = vec3_cross(vec3_sub(b, a), vec3_sub(c, a));
	Vec3 normal = wheel_transform_normal(state, transform,
		local_normal, outward_hint);
	submit_triangle(renderer, camera,
		wheel_transform_point(state, transform, a),
		wheel_transform_point(state, transform, b),
		wheel_transform_point(state, transform, c), normal, color);
}

static Vec3 wheel_circle_point(
	float x, float radius, float cosine, float sine)
{
	return vec3(x, radius * cosine, radius * sine);
}

static void submit_wheel(
	Renderer *renderer, const Camera *camera, const CHmsStateDyna *state,
	const CSceneVehicleCarWheel *wheel,
	const SyntheticVehicleMetrics *metrics)
{
	float radius = isfinite(wheel->radius) && wheel->radius > 0.01f ?
		wheel->radius : metrics->wheel_radius;
	float half_width = radius * 0.72f;
	float rim_radius = radius * 0.58f;
	WheelTransform transform = make_wheel_transform(wheel, metrics);
	uint32_t tire_color = rgb_color(28, 30, 34);
	uint32_t tread_color = rgb_color(42, 44, 48);
	uint32_t rim_dark = rgb_color(65, 72, 82);
	uint32_t rim_light = rgb_color(190, 202, 214);
	const int segments = 16;
	float circle_cos[17], circle_sin[17];
	for (int i = 0; i <= segments; ++i) {
		float angle = (float)i * (2.0f * RENDER_PI) / segments;
		circle_cos[i] = cosf(angle);
		circle_sin[i] = sinf(angle);
	}
	float spoke_cos0[5], spoke_sin0[5], spoke_cos1[5], spoke_sin1[5];
	for (int i = 0; i < 5; ++i) {
		float a0 = (float)i * (2.0f * RENDER_PI) / 5.0f;
		float a1 = a0 + 0.20f;
		spoke_cos0[i] = cosf(a0); spoke_sin0[i] = sinf(a0);
		spoke_cos1[i] = cosf(a1); spoke_sin1[i] = sinf(a1);
	}

	for (int i = 0; i < segments; ++i) {
		Vec3 radial = vec3(0.0f,
			circle_cos[i] + circle_cos[i + 1],
			circle_sin[i] + circle_sin[i + 1]);
		Vec3 outer0 = wheel_circle_point(-half_width, radius,
			circle_cos[i], circle_sin[i]);
		Vec3 outer1 = wheel_circle_point(-half_width, radius,
			circle_cos[i + 1], circle_sin[i + 1]);
		Vec3 outer2 = wheel_circle_point(half_width, radius,
			circle_cos[i + 1], circle_sin[i + 1]);
		Vec3 outer3 = wheel_circle_point(half_width, radius,
			circle_cos[i], circle_sin[i]);
		submit_wheel_quad(renderer, camera, state, &transform,
			outer0, outer1, outer2, outer3, radial,
			(i & 1) ? tire_color : tread_color);

		for (int side = -1; side <= 1; side += 2) {
			float x = side * (half_width + 0.002f);
			Vec3 hint = vec3((float)side, 0.0f, 0.0f);
			Vec3 side_outer0 = wheel_circle_point(x, radius,
				circle_cos[i], circle_sin[i]);
			Vec3 side_outer1 = wheel_circle_point(x, radius,
				circle_cos[i + 1], circle_sin[i + 1]);
			Vec3 side_inner1 = wheel_circle_point(x, rim_radius,
				circle_cos[i + 1], circle_sin[i + 1]);
			Vec3 side_inner0 = wheel_circle_point(x, rim_radius,
				circle_cos[i], circle_sin[i]);
			submit_wheel_quad(renderer, camera, state, &transform,
				side_outer0, side_outer1, side_inner1, side_inner0,
				hint, tire_color);

			float disc_x = side * (half_width + 0.004f);
			submit_wheel_triangle(renderer, camera, state, &transform,
				vec3(disc_x, 0.0f, 0.0f),
				wheel_circle_point(disc_x, rim_radius,
					circle_cos[i], circle_sin[i]),
				wheel_circle_point(disc_x, rim_radius,
					circle_cos[i + 1], circle_sin[i + 1]), hint, rim_dark);
		}
	}

	/* Five contrasting spokes and a hub make phase and steering visible. */
	for (int side = -1; side <= 1; side += 2) {
		float x = side * (half_width + 0.006f);
		Vec3 hint = vec3((float)side, 0.0f, 0.0f);
		for (int spoke = 0; spoke < 5; ++spoke) {
			submit_wheel_quad(renderer, camera, state, &transform,
				wheel_circle_point(x, radius * 0.15f,
					spoke_cos0[spoke], spoke_sin0[spoke]),
				wheel_circle_point(x, rim_radius * 0.92f,
					spoke_cos0[spoke], spoke_sin0[spoke]),
				wheel_circle_point(x, rim_radius * 0.92f,
					spoke_cos1[spoke], spoke_sin1[spoke]),
				wheel_circle_point(x, radius * 0.15f,
					spoke_cos1[spoke], spoke_sin1[spoke]), hint, rim_light);
		}
		for (int i = 0; i < 8; ++i) {
			int next = (i + 1) * 2;
			submit_wheel_triangle(renderer, camera, state, &transform,
				vec3(x, 0.0f, 0.0f),
				wheel_circle_point(x, radius * 0.18f,
					circle_cos[i * 2], circle_sin[i * 2]),
				wheel_circle_point(x, radius * 0.18f,
					circle_cos[next], circle_sin[next]), hint, rim_light);
		}
	}
}

static void build_car_triangles(
	Renderer *renderer, const Camera *camera, const TmnfWorld *world)
{
	const CHmsStateDyna *state = World_GetPlayerState(world);
	const CSceneVehicleCar *vehicle =
		World_GetPlayerVehicle((TmnfWorld *)world);
	const SyntheticVehicleMetrics *metrics = SyntheticAssets_GetVehicleMetrics();
	float rear = metrics->body_center_z[2] - metrics->body_radius_z;
	float front = metrics->body_center_z[0] + metrics->body_radius_z;
	float half_width = metrics->body_center_x[1] + metrics->body_radius_x;
	float bottom = metrics->body_center_y - metrics->body_radius_y;
	float top = metrics->body_center_y + metrics->body_radius_y;
	uint32_t body_color = rgb_color(230, 78, 32);
	uint32_t hood_color = rgb_color(244, 108, 45);
	uint32_t cabin_frame = rgb_color(174, 52, 28);
	uint32_t glass_color = rgb_color(48, 100, 148);
	uint32_t trim_color = rgb_color(38, 42, 48);

	for (uint32_t i = 0; i < 4 && i < vehicle->wheel_count; ++i)
		submit_wheel(renderer, camera, state, &vehicle->wheels[i], metrics);

	submit_car_hull(renderer, camera, state, metrics, body_color);
	submit_car_quad_hint(renderer, camera, state,
		vec3(-half_width * 0.68f, top + 0.012f, 0.60f),
		vec3(-half_width * 0.68f, top + 0.012f, front - 0.25f),
		vec3(half_width * 0.68f, top + 0.012f, front - 0.25f),
		vec3(half_width * 0.68f, top + 0.012f, 0.60f),
		vec3(0.0f, 1.0f, 0.0f), hood_color);
	submit_car_quad_hint(renderer, camera, state,
		vec3(-half_width * 0.68f, top + 0.012f, rear + 0.25f),
		vec3(-half_width * 0.68f, top + 0.012f, -0.84f),
		vec3(half_width * 0.68f, top + 0.012f, -0.84f),
		vec3(half_width * 0.68f, top + 0.012f, rear + 0.25f),
		vec3(0.0f, 1.0f, 0.0f), hood_color);

	/* Framed cabin with separate windshield, rear glass, and side windows. */
	submit_car_box(renderer, camera, state,
		vec3(0.0f, top + 0.18f, -0.12f),
		vec3(0.58f, 0.18f, 0.68f), cabin_frame);
	submit_car_box(renderer, camera, state,
		vec3(0.0f, top + 0.40f, -0.12f),
		vec3(0.54f, 0.055f, 0.56f), body_color);
	submit_car_quad_hint(renderer, camera, state,
		vec3(-0.48f, top + 0.07f, 0.566f),
		vec3(0.48f, top + 0.07f, 0.566f),
		vec3(0.48f, top + 0.31f, 0.566f),
		vec3(-0.48f, top + 0.31f, 0.566f),
		vec3(0.0f, 0.0f, 1.0f), glass_color);
	submit_car_quad_hint(renderer, camera, state,
		vec3(-0.48f, top + 0.07f, -0.806f),
		vec3(0.48f, top + 0.07f, -0.806f),
		vec3(0.48f, top + 0.31f, -0.806f),
		vec3(-0.48f, top + 0.31f, -0.806f),
		vec3(0.0f, 0.0f, -1.0f), glass_color);
	for (int side = -1; side <= 1; side += 2) {
		float x = side * 0.586f;
		Vec3 hint = vec3((float)side, 0.0f, 0.0f);
		submit_car_quad_hint(renderer, camera, state,
			vec3(x, top + 0.07f, -0.70f), vec3(x, top + 0.07f, -0.18f),
			vec3(x, top + 0.31f, -0.18f), vec3(x, top + 0.31f, -0.70f),
			hint, glass_color);
		submit_car_quad_hint(renderer, camera, state,
			vec3(x, top + 0.07f, -0.06f), vec3(x, top + 0.07f, 0.46f),
			vec3(x, top + 0.31f, 0.46f), vec3(x, top + 0.31f, -0.06f),
			hint, glass_color);
	}

	/* Bumpers, lights, grille, mirrors, and a restrained rear spoiler. */
	submit_car_box(renderer, camera, state,
		vec3(0.0f, bottom + 0.12f, front - 0.03f),
		vec3(half_width * 0.72f, 0.07f, 0.10f), trim_color);
	submit_car_box(renderer, camera, state,
		vec3(0.0f, bottom + 0.12f, rear + 0.03f),
		vec3(half_width * 0.72f, 0.07f, 0.10f), trim_color);
	uint32_t headlight = rgb_color(255, 244, 190);
	uint32_t taillight = rgb_color(238, 42, 38);
	for (int side = -1; side <= 1; side += 2) {
		float x0 = side < 0 ? -0.48f : 0.20f;
		float x1 = side < 0 ? -0.20f : 0.48f;
		submit_car_quad_hint(renderer, camera, state,
			vec3(x0, bottom + 0.20f, front + 0.012f),
			vec3(x1, bottom + 0.20f, front + 0.012f),
			vec3(x1, top - 0.10f, front + 0.012f),
			vec3(x0, top - 0.10f, front + 0.012f),
			vec3(0.0f, 0.0f, 1.0f), headlight);
		submit_car_quad_hint(renderer, camera, state,
			vec3(x0, bottom + 0.20f, rear - 0.012f),
			vec3(x1, bottom + 0.20f, rear - 0.012f),
			vec3(x1, top - 0.10f, rear - 0.012f),
			vec3(x0, top - 0.10f, rear - 0.012f),
			vec3(0.0f, 0.0f, -1.0f), taillight);
		submit_car_box(renderer, camera, state,
			vec3(side * half_width * 0.88f, top + 0.17f, 0.38f),
			vec3(0.09f, 0.045f, 0.07f), body_color);
		submit_car_box(renderer, camera, state,
			vec3(side * 0.42f, top + 0.15f, rear + 0.38f),
			vec3(0.045f, 0.15f, 0.05f), trim_color);
		submit_car_box(renderer, camera, state,
			vec3(side * 0.35f, bottom + 0.02f, rear - 0.03f),
			vec3(0.07f, 0.04f, 0.08f), trim_color);
	}
	submit_car_quad_hint(renderer, camera, state,
		vec3(-0.16f, bottom + 0.16f, front + 0.014f),
		vec3(0.16f, bottom + 0.16f, front + 0.014f),
		vec3(0.16f, bottom + 0.25f, front + 0.014f),
		vec3(-0.16f, bottom + 0.25f, front + 0.014f),
		vec3(0.0f, 0.0f, 1.0f), trim_color);
	submit_car_box(renderer, camera, state,
		vec3(0.0f, top + 0.32f, rear + 0.32f),
		vec3(0.72f, 0.035f, 0.18f), cabin_frame);
}

static inline float edge_function(
	float ax, float ay, float bx, float by, float px, float py)
{
	return (bx - ax) * (py - ay) - (by - ay) * (px - ax);
}

static int edge_is_top_left(
	float ax, float ay, float bx, float by, float winding_sign)
{
	float dx = (bx - ax) * winding_sign;
	float dy = (by - ay) * winding_sign;
	return dy < 0.0f || (dy == 0.0f && dx > 0.0f);
}

static int draw_tri_is_finite(const DrawTri *tri)
{
	return isfinite(tri->x0) && isfinite(tri->y0) &&
		isfinite(tri->x1) && isfinite(tri->y1) &&
		isfinite(tri->x2) && isfinite(tri->y2) &&
		isfinite(tri->inv_z0) && isfinite(tri->inv_z1) &&
		isfinite(tri->inv_z2);
}

static uint32_t blend_color(uint32_t destination, uint32_t source, unsigned alpha)
{
	unsigned inverse = 255u - alpha;
	unsigned r = (((source >> 16) & 0xffu) * alpha +
		((destination >> 16) & 0xffu) * inverse + 127u) / 255u;
	unsigned g = (((source >> 8) & 0xffu) * alpha +
		((destination >> 8) & 0xffu) * inverse + 127u) / 255u;
	unsigned b = ((source & 0xffu) * alpha +
		(destination & 0xffu) * inverse + 127u) / 255u;
	return rgb_color(r, g, b);
}

static void fill_triangle(
	Renderer *renderer, const DrawTri *tri)
{
	if (renderer == NULL || tri == NULL || renderer->pixels == NULL ||
		renderer->depth_pixels == NULL || !draw_tri_is_finite(tri))
		return;
	float min_x = tri->x0 < tri->x1 ? tri->x0 : tri->x1;
	if (tri->x2 < min_x) min_x = tri->x2;
	float max_x = tri->x0 > tri->x1 ? tri->x0 : tri->x1;
	if (tri->x2 > max_x) max_x = tri->x2;
	float min_y = tri->y0 < tri->y1 ? tri->y0 : tri->y1;
	if (tri->y2 < min_y) min_y = tri->y2;
	float max_y = tri->y0 > tri->y1 ? tri->y0 : tri->y1;
	if (tri->y2 > max_y) max_y = tri->y2;

	if (max_x < 0.0f || max_y < 0.0f ||
		min_x > (float)(renderer->width - 1) ||
		min_y > (float)(renderer->height - 1))
		return;
	if (min_x < 0.0f) min_x = 0.0f;
	if (min_y < 0.0f) min_y = 0.0f;
	if (max_x > (float)(renderer->width - 1))
		max_x = (float)(renderer->width - 1);
	if (max_y > (float)(renderer->height - 1))
		max_y = (float)(renderer->height - 1);
	int x0 = (int)floorf(min_x);
	int x1 = (int)ceilf(max_x);
	int y0 = (int)floorf(min_y);
	int y1 = (int)ceilf(max_y);
	if (x0 > x1 || y0 > y1)
		return;

	float area = edge_function(
		tri->x0, tri->y0, tri->x1, tri->y1, tri->x2, tri->y2);
	if (!isfinite(area) || fabsf(area) < 1e-5f)
		return;
	float sign = area > 0.0f ? 1.0f : -1.0f;
	float inv_area = 1.0f / area;
	int own0 = edge_is_top_left(tri->x0, tri->y0, tri->x1, tri->y1, sign);
	int own1 = edge_is_top_left(tri->x1, tri->y1, tri->x2, tri->y2, sign);
	int own2 = edge_is_top_left(tri->x2, tri->y2, tri->x0, tri->y0, sign);

	float step_x0 = -(tri->y1 - tri->y0);
	float step_x1 = -(tri->y2 - tri->y1);
	float step_x2 = -(tri->y0 - tri->y2);

	uint32_t color = tri->color;
	for (int y = y0; y <= y1; ++y) {
		float py = (float)y + 0.5f;
		float px = (float)x0 + 0.5f;
		float e0 = edge_function(
			tri->x0, tri->y0, tri->x1, tri->y1, px, py);
		float e1 = edge_function(
			tri->x1, tri->y1, tri->x2, tri->y2, px, py);
		float e2 = edge_function(
			tri->x2, tri->y2, tri->x0, tri->y0, px, py);
		uint32_t *row = renderer->pixels + (size_t)y * renderer->width;
		for (int x = x0; x <= x1; ++x) {
			float w0 = sign * e0;
			float w1 = sign * e1;
			float w2 = sign * e2;
			int inside0 = w0 > 1e-4f || (own0 && w0 >= -1e-4f);
			int inside1 = w1 > 1e-4f || (own1 && w1 >= -1e-4f);
			int inside2 = w2 > 1e-4f || (own2 && w2 >= -1e-4f);
			if (inside0 && inside1 && inside2) {
				float inv_z = (e1 * tri->inv_z0 + e2 * tri->inv_z1 +
					e0 * tri->inv_z2) * inv_area;
				if (inv_z > 0.0f && isfinite(inv_z)) {
					size_t pixel_index = (size_t)y * renderer->width + x;
					if (inv_z > renderer->depth_pixels[pixel_index]) {
						if (tri->write_depth)
							renderer->depth_pixels[pixel_index] = inv_z;
						if (tri->alpha == 255)
							row[x] = color;
						else if (tri->alpha != 0)
							row[x] = blend_color(row[x], color, tri->alpha);
					}
				}
			}
			e0 += step_x0;
			e1 += step_x1;
			e2 += step_x2;
		}
	}
}

static void clear_frame(Renderer *renderer)
{
	int width = renderer->width;
	int height = renderer->height;
	for (int y = 0; y < height; ++y) {
		float t = (float)y / (float)(height > 1 ? height - 1 : 1);
		unsigned r = (unsigned)(55.0f + 130.0f * t);
		unsigned g = (unsigned)(130.0f + 100.0f * t);
		unsigned b = (unsigned)(210.0f + 35.0f * t);
		uint32_t color = rgb_color(r, g, b);
		uint32_t *row = renderer->pixels + (size_t)y * width;
		float *depth_row = renderer->depth_pixels + (size_t)y * width;
		for (int x = 0; x < width; ++x) {
			row[x] = color;
			depth_row[x] = 0.0f;
		}
	}
}

static void draw_text_shadow(
	HDC dc, int x, int y, const char *text, COLORREF color)
{
	SetTextColor(dc, RGB(10, 12, 16));
	TextOutA(dc, x + 2, y + 2, text, (int)strlen(text));
	SetTextColor(dc, color);
	TextOutA(dc, x, y, text, (int)strlen(text));
}

static void draw_hud(
	Renderer *renderer, const TmnfWorld *world, float elapsed_seconds)
{
	const CHmsStateDyna *state = World_GetPlayerState(world);
	const CSceneVehicleCar *vehicle =
		World_GetPlayerVehicle((TmnfWorld *)world);
	float forward_x = state->rot.m[2];
	float forward_y = state->rot.m[5];
	float forward_z = state->rot.m[8];
	float forward_speed =
		state->linVel.x * forward_x +
		state->linVel.y * forward_y +
		state->linVel.z * forward_z;
	float speed_kmh = fabsf(forward_speed) * 3.6f;
	char gear_text[16];
	if (vehicle->engine.reverse != 0)
		snprintf(gear_text, sizeof(gear_text), "R");
	else if (vehicle->engine.gear > 0)
		snprintf(gear_text, sizeof(gear_text), "%d",
			vehicle->engine.gear);
	else
		snprintf(gear_text, sizeof(gear_text), "N");

	char line1[160];
	snprintf(line1, sizeof(line1),
		"Speed: %5.1f km/h    Gear: %-2s    Time: %6.2f s",
		speed_kmh, gear_text, elapsed_seconds);
	SetBkMode(renderer->memory_dc, TRANSPARENT);
	draw_text_shadow(renderer->memory_dc, 18, 14, line1, RGB(245, 248, 252));
	char frame_text[64];
	if (renderer->fps_value > 0.0f)
		snprintf(frame_text, sizeof(frame_text),
			"TMNF-C   %.0f FPS", renderer->fps_value);
	else
		snprintf(frame_text, sizeof(frame_text), "TMNF-C   -- FPS");
	SIZE frame_size = { 0, 0 };
	GetTextExtentPoint32A(renderer->memory_dc, frame_text,
		(int)strlen(frame_text), &frame_size);
	draw_text_shadow(renderer->memory_dc,
		renderer->width - 18 - frame_size.cx, 14,
		frame_text, RGB(220, 235, 248));

	const char *controls =
		"W/Up accelerate   S/Down brake-reverse   A/D steer   R reset   Esc quit";
	draw_text_shadow(renderer->memory_dc, 18, renderer->height - 34,
		controls, RGB(225, 232, 240));
	if (renderer->geometry_overflow) {
		draw_text_shadow(renderer->memory_dc, 18, 42,
			"Warning: geometry buffer full; some details were omitted",
			RGB(255, 196, 92));
	}
}

typedef struct {
	int hit;
	float distance;
	Vec3 position;
	Vec3 normal;
} TrackRayHit;

static int ray_triangle_intersection(
	Vec3 origin, Vec3 direction, Vec3 a, Vec3 b, Vec3 c,
	float max_distance, float *out_distance)
{
	Vec3 edge1 = vec3_sub(b, a);
	Vec3 edge2 = vec3_sub(c, a);
	Vec3 p = vec3_cross(direction, edge2);
	float determinant = vec3_dot(edge1, p);
	if (!isfinite(determinant) || fabsf(determinant) < 1e-8f)
		return 0;
	float inverse = 1.0f / determinant;
	Vec3 t = vec3_sub(origin, a);
	float u = vec3_dot(t, p) * inverse;
	if (!(u >= -1e-5f && u <= 1.0001f))
		return 0;
	Vec3 q = vec3_cross(t, edge1);
	float v = vec3_dot(direction, q) * inverse;
	if (!(v >= -1e-5f && u + v <= 1.0001f))
		return 0;
	float distance = vec3_dot(edge2, q) * inverse;
	if (!(distance > 0.01f && distance < max_distance) || !isfinite(distance))
		return 0;
	*out_distance = distance;
	return 1;
}

static TrackRayHit trace_track(
	const TmnfTrack *track, Vec3 origin, Vec3 direction, float max_distance)
{
	TrackRayHit nearest;
	memset(&nearest, 0, sizeof(nearest));
	nearest.distance = max_distance;
	if (track == NULL)
		return nearest;
	for (uint32_t m = 0; m < track->mesh_count; ++m) {
		const GmSurfMesh *mesh = &track->meshes[m];
		for (uint32_t f = 0; f < mesh->face_count; ++f) {
			const GmSurfMeshFace *face = &mesh->faces[f];
			const GmVec3 *v0 = &mesh->vertices[face->vertex[0]];
			const GmVec3 *v1 = &mesh->vertices[face->vertex[1]];
			const GmVec3 *v2 = &mesh->vertices[face->vertex[2]];
			float distance;
			if (!ray_triangle_intersection(origin, direction,
				vec3(v0->x, v0->y, v0->z), vec3(v1->x, v1->y, v1->z),
				vec3(v2->x, v2->y, v2->z), nearest.distance, &distance))
				continue;
			nearest.hit = 1;
			nearest.distance = distance;
			nearest.position = vec3_add(origin, vec3_mul(direction, distance));
			nearest.normal = vec3_normalize(vec3(face->normal.x,
				face->normal.y, face->normal.z));
		}
	}
	if (nearest.hit && vec3_dot(nearest.normal, direction) > 0.0f)
		nearest.normal = vec3_mul(nearest.normal, -1.0f);
	return nearest;
}

static void build_contact_shadow(
	Renderer *renderer, const Camera *camera,
	const TmnfTrack *track, const TmnfWorld *world)
{
	const CHmsStateDyna *state = World_GetPlayerState(world);
	Vec3 origin = vec3(state->pos.x, state->pos.y, state->pos.z);
	Vec3 down = vec3(0.0f, -1.0f, 0.0f);
	TrackRayHit hit = trace_track(track, origin, down, 6.0f);
	float fade = 1.0f - (hit.distance - 0.45f) / 5.0f;
	if (!hit.hit || fade <= 0.0f)
		return;
	if (fade > 1.0f)
		fade = 1.0f;
	uint8_t alpha = (uint8_t)(72.0f * fade);
	if (alpha == 0)
		return;

	Vec3 normal = hit.normal;
	Vec3 forward = vec3(state->rot.m[2], state->rot.m[5], state->rot.m[8]);
	Vec3 tangent = vec3_sub(forward,
		vec3_mul(normal, vec3_dot(forward, normal)));
	if (vec3_dot(tangent, tangent) < 1e-8f)
		tangent = vec3_cross(normal, vec3(1.0f, 0.0f, 0.0f));
	if (vec3_dot(tangent, tangent) < 1e-8f)
		tangent = vec3_cross(normal, vec3(0.0f, 0.0f, 1.0f));
	tangent = vec3_normalize(tangent);
	Vec3 bitangent = vec3_normalize(vec3_cross(normal, tangent));
	Vec3 center = vec3_add(hit.position, vec3_mul(normal, 0.018f));
	uint32_t color = rgb_color(12, 18, 24);
	const int segments = 24;
	for (int i = 0; i < segments; ++i) {
		float a0 = (float)i * (2.0f * RENDER_PI) / segments;
		float a1 = (float)(i + 1) * (2.0f * RENDER_PI) / segments;
		Vec3 p0 = vec3_add(center, vec3_add(
			vec3_mul(tangent, cosf(a0) * 1.30f),
			vec3_mul(bitangent, sinf(a0) * 0.76f)));
		Vec3 p1 = vec3_add(center, vec3_add(
			vec3_mul(tangent, cosf(a1) * 1.30f),
			vec3_mul(bitangent, sinf(a1) * 0.76f)));
		submit_triangle_ex(renderer, camera, center, p0, p1, normal,
			color, -0.004f, alpha, 0);
	}
}

static float vec3_distance(Vec3 a, Vec3 b)
{
	Vec3 delta = vec3_sub(a, b);
	return sqrtf(vec3_dot(delta, delta));
}

static float camera_obstruction_distance(float hit_distance)
{
	/* Stay in front of the hit even for very close contacts. The margin is
	 * capped at half the hit distance, so it can never cross the surface. */
	float margin = fminf(0.30f, hit_distance * 0.5f);
	return hit_distance - margin;
}

static float camera_obstruction_scale(
	const TmnfTrack *track, Vec3 anchor, Vec3 desired_eye)
{
	Vec3 boom = vec3_sub(desired_eye, anchor);
	float length_sq = vec3_dot(boom, boom);
	if (!isfinite(length_sq) || length_sq <= 1e-8f)
		return 1.0f;
	float length = sqrtf(length_sq);
	Vec3 direction = vec3_mul(boom, 1.0f / length);
	TrackRayHit hit = trace_track(track, anchor, direction, length);
	if (!hit.hit)
		return 1.0f;
	float scale = camera_obstruction_distance(hit.distance) / length;
	return fmaxf(0.0f, fminf(1.0f, scale));
}

static Vec3 obstruct_camera_eye(
	const TmnfTrack *track, Vec3 anchor, Vec3 desired_eye)
{
	float scale = camera_obstruction_scale(track, anchor, desired_eye);
	return vec3_add(anchor,
		vec3_mul(vec3_sub(desired_eye, anchor), scale));
}

static Vec3 smooth_camera_obstruction(
	Renderer *renderer, const TmnfTrack *track, Vec3 anchor,
	Vec3 desired_eye, float dt)
{
	float desired_scale = camera_obstruction_scale(track, anchor, desired_eye);
	float scale = renderer->camera_boom_scale;
	if (!isfinite(scale))
		scale = desired_scale;
	scale = fmaxf(0.0f, fminf(1.0f, scale));
	if (desired_scale < scale) {
		/* Pull in immediately, but release the boom smoothly. */
		scale = desired_scale;
	} else {
		if (!isfinite(dt) || dt <= 0.0f)
			dt = 1.0f / 60.0f;
		if (dt > 0.1f)
			dt = 0.1f;
		float release_blend = 1.0f - expf(-8.0f * dt);
		scale += (desired_scale - scale) * release_blend;
	}
	renderer->camera_boom_scale = scale;
	return vec3_add(anchor,
		vec3_mul(vec3_sub(desired_eye, anchor), scale));
}

static float camera_wrap_angle(float angle)
{
	if (!isfinite(angle))
		return 0.0f;
	float wrapped = fmodf(angle, 2.0f * RENDER_PI);
	if (wrapped > RENDER_PI)
		wrapped -= 2.0f * RENDER_PI;
	else if (wrapped < -RENDER_PI)
		wrapped += 2.0f * RENDER_PI;
	return wrapped;
}

static float camera_lerp_angle(float from, float to, float blend)
{
	if (!isfinite(blend))
		return camera_wrap_angle(from);
	blend = fmaxf(0.0f, fminf(1.0f, blend));
	float delta = camera_wrap_angle(to - from);
	return camera_wrap_angle(from + delta * blend);
}

static float camera_desired_yaw(
	float car_yaw, float velocity_yaw, float horizontal_speed,
	float forward_speed, float current_yaw)
{
	car_yaw = camera_wrap_angle(car_yaw);
	current_yaw = camera_wrap_angle(current_yaw);
	if (!isfinite(horizontal_speed) || !isfinite(forward_speed) ||
		!isfinite(velocity_yaw))
		return car_yaw;
	/* Reversing must not swing the camera around to face the car's nose. */
	if (forward_speed < -CAMERA_REVERSE_SPEED)
		return current_yaw;
	float speed_blend = (horizontal_speed - CAMERA_LOW_SPEED) /
		(CAMERA_FULL_SPEED - CAMERA_LOW_SPEED);
	return camera_lerp_angle(car_yaw, velocity_yaw, speed_blend);
}

static void update_camera(
	Renderer *renderer, Camera *camera, const TmnfTrack *track,
	Vec3 car_pos, float car_yaw, float velocity_x, float velocity_z,
	int width, int height, float elapsed_seconds)
{
	int valid_position = vec3_is_finite(car_pos);
	int had_valid_anchor = renderer->camera_initialized &&
		vec3_is_finite(renderer->camera_anchor);
	if (!valid_position) {
		car_pos = had_valid_anchor ?
			renderer->camera_anchor : vec3(0.0f, 0.0f, 0.0f);
	}
	car_yaw = camera_wrap_angle(car_yaw);
	float car_forward_x = sinf(car_yaw);
	float car_forward_z = cosf(car_yaw);
	float horizontal_speed = sqrtf(velocity_x * velocity_x +
		velocity_z * velocity_z);
	float forward_speed = velocity_x * car_forward_x +
		velocity_z * car_forward_z;
	if (!isfinite(horizontal_speed))
		horizontal_speed = 0.0f;
	if (!isfinite(forward_speed))
		forward_speed = 0.0f;
	float velocity_yaw = horizontal_speed > 1e-4f ?
		atan2f(velocity_x, velocity_z) : car_yaw;

	int snap = !renderer->camera_initialized ||
		!vec3_is_finite(renderer->camera_anchor) ||
		!isfinite(renderer->camera_yaw) ||
		!isfinite(renderer->camera_boom_scale) ||
		(valid_position &&
			vec3_distance(renderer->camera_anchor, car_pos) > 20.0f);
	float current_yaw = snap ? car_yaw : renderer->camera_yaw;
	float desired_yaw = camera_desired_yaw(car_yaw, velocity_yaw,
		horizontal_speed, forward_speed, current_yaw);

	float dt = 1.0f / 60.0f;
	if (renderer->have_previous_elapsed && isfinite(elapsed_seconds))
		dt = elapsed_seconds - renderer->previous_elapsed_seconds;
	if (!isfinite(dt) || dt <= 0.0f)
		dt = 1.0f / 60.0f;
	if (dt > 0.1f)
		dt = 0.1f;

	if (snap) {
		renderer->camera_anchor = car_pos;
		renderer->camera_yaw = desired_yaw;
		renderer->camera_boom_scale = 1.0f;
		renderer->camera_initialized = 1;
	} else {
		float yaw_blend = 1.0f - expf(-4.0f * dt);
		float anchor_blend = 1.0f - expf(-10.0f * dt);
		renderer->camera_yaw = camera_lerp_angle(
			renderer->camera_yaw, desired_yaw, yaw_blend);
		renderer->camera_anchor = vec3_add(renderer->camera_anchor,
			vec3_mul(vec3_sub(car_pos, renderer->camera_anchor), anchor_blend));
	}
	if (!valid_position && !had_valid_anchor)
		renderer->camera_initialized = 0;
	if (isfinite(elapsed_seconds)) {
		renderer->previous_elapsed_seconds = elapsed_seconds;
		renderer->have_previous_elapsed = 1;
	} else {
		renderer->previous_elapsed_seconds = 0.0f;
		renderer->have_previous_elapsed = 0;
	}

	float forward_x = sinf(renderer->camera_yaw);
	float forward_z = cosf(renderer->camera_yaw);
	float look_ahead = 4.0f + fminf(horizontal_speed * 0.06f, 2.0f);
	float boom_length = 8.5f + fminf(horizontal_speed * 0.02f, 1.0f);
	Vec3 eye = vec3(
		renderer->camera_anchor.x - forward_x * boom_length,
		renderer->camera_anchor.y + 4.2f,
		renderer->camera_anchor.z - forward_z * boom_length);
	Vec3 target = vec3(
		renderer->camera_anchor.x + forward_x * look_ahead,
		renderer->camera_anchor.y + 0.65f,
		renderer->camera_anchor.z + forward_z * look_ahead);

	/* Cast from the car itself, not the look-ahead target, which can be
	 * inside or beyond a wall when the car is close to one. */
	Vec3 anchor = vec3(car_pos.x, car_pos.y + 0.55f, car_pos.z);
	camera->eye = smooth_camera_obstruction(
		renderer, track, anchor, eye, dt);
	Vec3 view_delta = vec3_sub(target, camera->eye);
	if (vec3_dot(view_delta, view_delta) < 1e-8f) {
		target = vec3_add(anchor, vec3(forward_x, 0.0f, forward_z));
		view_delta = vec3_sub(target, camera->eye);
	}
	camera->forward = vec3_normalize(view_delta);
	Vec3 world_up = vec3(0.0f, 1.0f, 0.0f);
	camera->right = vec3_normalize(vec3_cross(camera->forward, world_up));
	camera->up = vec3_normalize(vec3_cross(camera->right, camera->forward));
	float anchor_distance = vec3_distance(camera->eye, anchor);
	camera->near_z = fminf(0.25f, fmaxf(0.005f, anchor_distance * 0.25f));
	float fov_y = 62.0f * RENDER_PI / 180.0f;
	camera->focal = ((float)height * 0.5f) / tanf(fov_y * 0.5f);
	camera->cx = (float)width * 0.5f;
	camera->cy = (float)height * 0.5f;
}

static void make_camera(
	Renderer *renderer, Camera *camera, const TmnfTrack *track,
	const TmnfWorld *world, int width, int height, float elapsed_seconds)
{
	const CHmsStateDyna *state = World_GetPlayerState(world);
	float car_forward_x = state->rot.m[2];
	float car_forward_z = state->rot.m[8];
	float car_horizontal_sq = car_forward_x * car_forward_x +
		car_forward_z * car_forward_z;
	if (!isfinite(car_horizontal_sq) || car_horizontal_sq < 1e-8f) {
		car_forward_x = 0.0f;
		car_forward_z = 1.0f;
	} else {
		float inverse_horizontal = 1.0f / sqrtf(car_horizontal_sq);
		car_forward_x *= inverse_horizontal;
		car_forward_z *= inverse_horizontal;
	}
	float car_yaw = atan2f(car_forward_x, car_forward_z);
	Vec3 car_pos = vec3(state->pos.x, state->pos.y, state->pos.z);
	update_camera(renderer, camera, track, car_pos, car_yaw,
		state->linVel.x, state->linVel.z, width, height, elapsed_seconds);
}

void Renderer_ResetCamera(Renderer *renderer)
{
	if (renderer == NULL)
		return;
	renderer->camera_initialized = 0;
	renderer->have_previous_elapsed = 0;
	renderer->camera_boom_scale = 1.0f;
}

void Renderer_SetSyntheticScene(Renderer *renderer, int synthetic)
{
	if (renderer != NULL)
		renderer->synthetic_scene = synthetic != 0;
}

Renderer *Renderer_Create(
	HWND window, int width, int height, char *error_buffer,
	size_t error_buffer_size)
{
	if (width <= 0 || height <= 0 ||
		(size_t)width > SIZE_MAX / (size_t)height / sizeof(float)) {
		if (error_buffer != NULL && error_buffer_size > 0)
			snprintf(error_buffer, error_buffer_size,
				"invalid renderer dimensions");
		return NULL;
	}
	size_t pixel_count = (size_t)width * (size_t)height;
	Renderer *renderer = (Renderer *)calloc(1, sizeof(*renderer));
	if (renderer == NULL) {
		if (error_buffer != NULL && error_buffer_size > 0)
			snprintf(error_buffer, error_buffer_size,
				"out of memory creating renderer");
		return NULL;
	}
	renderer->window = window;
	renderer->width = width;
	renderer->height = height;
	renderer->synthetic_scene = 1;
	QueryPerformanceFrequency(&renderer->fps_frequency);
	QueryPerformanceCounter(&renderer->fps_last_time);
	renderer->memory_dc = CreateCompatibleDC(NULL);
	if (renderer->memory_dc == NULL) {
		if (error_buffer != NULL && error_buffer_size > 0)
			snprintf(error_buffer, error_buffer_size,
				"CreateCompatibleDC failed");
		free(renderer);
		return NULL;
	}
	BITMAPINFO info;
	memset(&info, 0, sizeof(info));
	info.bmiHeader.biSize = sizeof(BITMAPINFOHEADER);
	info.bmiHeader.biWidth = width;
	info.bmiHeader.biHeight = -height;
	info.bmiHeader.biPlanes = 1;
	info.bmiHeader.biBitCount = 32;
	info.bmiHeader.biCompression = BI_RGB;
	void *bits = NULL;
	renderer->bitmap = CreateDIBSection(
		renderer->memory_dc, &info, DIB_RGB_COLORS, &bits, NULL, 0);
	if (renderer->bitmap == NULL || bits == NULL) {
		if (error_buffer != NULL && error_buffer_size > 0)
			snprintf(error_buffer, error_buffer_size,
				"CreateDIBSection failed");
		Renderer_Destroy(renderer);
		return NULL;
	}
	renderer->pixels = (uint32_t *)bits;
	renderer->depth_pixels = (float *)malloc(
		pixel_count * sizeof(*renderer->depth_pixels));
	if (renderer->depth_pixels == NULL) {
		if (error_buffer != NULL && error_buffer_size > 0)
			snprintf(error_buffer, error_buffer_size,
				"out of memory creating depth buffer");
		Renderer_Destroy(renderer);
		return NULL;
	}
	renderer->old_bitmap = SelectObject(renderer->memory_dc, renderer->bitmap);
	HFONT font = CreateFontA(
		-20, 0, 0, 0, FW_SEMIBOLD, FALSE, FALSE, FALSE,
		ANSI_CHARSET, OUT_DEFAULT_PRECIS, CLIP_DEFAULT_PRECIS,
		ANTIALIASED_QUALITY, DEFAULT_PITCH | FF_SWISS, "Segoe UI");
	if (font != NULL) {
		renderer->font = font;
		renderer->owns_font = 1;
	} else {
		renderer->font = GetStockObject(DEFAULT_GUI_FONT);
		renderer->owns_font = 0;
	}
	renderer->old_font = SelectObject(renderer->memory_dc, renderer->font);
	return renderer;
}

void Renderer_Destroy(Renderer *renderer)
{
	if (renderer == NULL)
		return;
	if (renderer->memory_dc != NULL) {
		if (renderer->old_font != NULL)
			SelectObject(renderer->memory_dc, renderer->old_font);
		if (renderer->old_bitmap != NULL)
			SelectObject(renderer->memory_dc, renderer->old_bitmap);
		DeleteDC(renderer->memory_dc);
	}
	if (renderer->bitmap != NULL)
		DeleteObject(renderer->bitmap);
	if (renderer->owns_font && renderer->font != NULL)
		DeleteObject(renderer->font);
	free(renderer->depth_pixels);
	free(renderer);
}

static void update_fps(Renderer *renderer)
{
	if (renderer->fps_frequency.QuadPart <= 0)
		return;
	LARGE_INTEGER now;
	QueryPerformanceCounter(&now);
	double elapsed = (double)(now.QuadPart - renderer->fps_last_time.QuadPart) /
		(double)renderer->fps_frequency.QuadPart;
	renderer->fps_last_time = now;
	if (elapsed <= 0.0)
		return;
	renderer->fps_accum_seconds += elapsed;
	renderer->fps_frames++;
	if (renderer->fps_accum_seconds >= 0.5) {
		renderer->fps_value = (float)(renderer->fps_frames /
			renderer->fps_accum_seconds);
		renderer->fps_accum_seconds = 0.0;
		renderer->fps_frames = 0;
	}
}

void Renderer_DrawFrame(
	Renderer *renderer, const TmnfTrack *track, const TmnfWorld *world,
	float elapsed_seconds)
{
	if (renderer == NULL || world == NULL)
		return;
	update_fps(renderer);
	clear_frame(renderer);
	Camera camera;
	make_camera(renderer, &camera, track, world,
		renderer->width, renderer->height, elapsed_seconds);
	renderer->draw_count = 0;
	renderer->geometry_overflow = 0;
	build_track_triangles(renderer, &camera, track);
	build_track_decorations(renderer, &camera);
	build_car_triangles(renderer, &camera, world);
	build_contact_shadow(renderer, &camera, track, world);
	for (int i = 0; i < renderer->draw_count; ++i) {
		if (renderer->draw_tris[i].alpha == 255)
			fill_triangle(renderer, &renderer->draw_tris[i]);
	}
	for (int i = 0; i < renderer->draw_count; ++i) {
		if (renderer->draw_tris[i].alpha != 255)
			fill_triangle(renderer, &renderer->draw_tris[i]);
	}
	draw_hud(renderer, world, elapsed_seconds);
}

static void clear_test_target(Renderer *renderer, uint32_t color)
{
	size_t pixel_count = (size_t)renderer->width * renderer->height;
	for (size_t i = 0; i < pixel_count; ++i) {
		renderer->pixels[i] = color;
		renderer->depth_pixels[i] = 0.0f;
	}
}

static DrawTri make_test_triangle(float depth, uint32_t color)
{
	DrawTri tri;
	memset(&tri, 0, sizeof(tri));
	tri.x0 = 8.0f; tri.y0 = 8.0f;
	tri.x1 = 56.0f; tri.y1 = 8.0f;
	tri.x2 = 8.0f; tri.y2 = 56.0f;
	tri.inv_z0 = 1.0f / depth;
	tri.inv_z1 = tri.inv_z0;
	tri.inv_z2 = tri.inv_z0;
	tri.color = color;
	tri.alpha = 255;
	tri.write_depth = 1;
	return tri;
}

static int camera_state_self_test(Renderer *renderer, const char **failure)
{
	Camera camera;
	Vec3 initial = vec3(1.0f, 2.0f, 3.0f);
	Renderer_ResetCamera(renderer);
	update_camera(renderer, &camera, NULL, initial, 0.4f,
		0.0f, 0.0f, 64, 64, 1.0f);
	if (!renderer->camera_initialized ||
		vec3_distance(renderer->camera_anchor, initial) > 0.0001f ||
		fabsf(camera_wrap_angle(renderer->camera_yaw - 0.4f)) > 0.0001f ||
		!vec3_is_finite(camera.eye)) {
		*failure = "camera initialization did not snap to a finite state";
		return 0;
	}

	float reverse_yaw = -0.7f;
	Vec3 teleport = vec3(40.0f, 2.0f, 3.0f);
	update_camera(renderer, &camera, NULL, teleport, reverse_yaw,
		-sinf(reverse_yaw) * 3.0f, -cosf(reverse_yaw) * 3.0f,
		64, 64, 1.1f);
	if (vec3_distance(renderer->camera_anchor, teleport) > 0.0001f ||
		fabsf(camera_wrap_angle(renderer->camera_yaw - reverse_yaw)) > 0.0001f) {
		*failure = "reverse teleport retained the pre-teleport camera yaw";
		return 0;
	}

	Vec3 invalid = vec3(NAN, 2.0f, 3.0f);
	update_camera(renderer, &camera, NULL, invalid, reverse_yaw,
		0.0f, 0.0f, 64, 64, 1.2f);
	if (!renderer->camera_initialized ||
		!vec3_is_finite(renderer->camera_anchor) || !vec3_is_finite(camera.eye)) {
		*failure = "invalid camera position poisoned persistent state";
		return 0;
	}
	Vec3 recovered = vec3_add(teleport, vec3(1.0f, 0.0f, 0.0f));
	update_camera(renderer, &camera, NULL, recovered, reverse_yaw,
		0.0f, 0.0f, 64, 64, 1.3f);
	if (!vec3_is_finite(renderer->camera_anchor) || !vec3_is_finite(camera.eye)) {
		*failure = "camera did not recover from an invalid position";
		return 0;
	}

	Renderer_ResetCamera(renderer);
	update_camera(renderer, &camera, NULL, invalid, 0.4f,
		0.0f, 0.0f, 64, 64, 1.4f);
	if (renderer->camera_initialized || !vec3_is_finite(camera.eye)) {
		*failure = "initial invalid position initialized camera history";
		return 0;
	}
	update_camera(renderer, &camera, NULL, initial, 0.4f,
		0.0f, 0.0f, 64, 64, 1.5f);
	if (!renderer->camera_initialized ||
		vec3_distance(renderer->camera_anchor, initial) > 0.0001f) {
		*failure = "camera did not reseed from the first valid position";
		return 0;
	}

	update_camera(renderer, &camera, NULL, initial, 0.4f,
		0.0f, 0.0f, 64, 64, 2.0f);
	update_camera(renderer, &camera, NULL, initial, 0.4f,
		0.0f, 0.0f, 64, 64, NAN);
	if (renderer->have_previous_elapsed) {
		*failure = "invalid frame timestamp entered camera history";
		return 0;
	}
	update_camera(renderer, &camera, NULL, initial, 0.4f,
		0.0f, 0.0f, 64, 64, 3.0f);
	Vec3 next_position = vec3_add(initial, vec3(1.0f, 0.0f, 0.0f));
	update_camera(renderer, &camera, NULL, next_position, 0.4f,
		0.0f, 0.0f, 64, 64, 3.01f);
	float expected_blend = 1.0f - expf(-0.1f);
	if (!renderer->have_previous_elapsed ||
		fabsf(renderer->previous_elapsed_seconds - 3.01f) > 0.0001f ||
		fabsf(renderer->camera_anchor.x -
			(initial.x + expected_blend)) > 0.0001f) {
		*failure = "camera frame delta did not recover after invalid time";
		return 0;
	}

	GmVec3 vertices[3] = {
		{ -100.0f, -100.0f, 80.0f },
		{ 0.0f, 100.0f, 80.0f },
		{ 100.0f, -100.0f, 80.0f },
	};
	GmSurfMeshFace face;
	memset(&face, 0, sizeof(face));
	face.normal = (GmVec3){ 0.0f, 0.0f, -1.0f };
	face.vertex[0] = 0; face.vertex[1] = 1; face.vertex[2] = 2;
	GmSurfMesh mesh;
	memset(&mesh, 0, sizeof(mesh));
	mesh.vertices = vertices;
	mesh.vertex_count = 3;
	mesh.faces = &face;
	mesh.face_count = 1;
	TmnfTrack track;
	memset(&track, 0, sizeof(track));
	track.meshes = &mesh;
	track.mesh_count = 1;

	Renderer_ResetCamera(renderer);
	Vec3 close_anchor = vec3(0.0f, 1.0f, 79.9f);
	Vec3 close_desired = vec3(0.0f, 1.0f, 82.0f);
	Vec3 hit_eye = smooth_camera_obstruction(
		renderer, &track, close_anchor, close_desired, 1.0f / 60.0f);
	float hit_scale = renderer->camera_boom_scale;
	if (!(hit_scale > 0.0f && hit_scale < 1.0f) ||
		!(hit_eye.z > close_anchor.z && hit_eye.z < 80.0f)) {
		*failure = "stateful camera obstruction crossed the wall";
		return 0;
	}
	Vec3 clear_anchor = vec3(0.0f, 1.0f, 78.0f);
	Vec3 clear_desired = vec3(0.0f, 4.0f, 70.0f);
	Vec3 release_eye = smooth_camera_obstruction(
		renderer, &track, clear_anchor, clear_desired, 1.0f / 60.0f);
	if (!(renderer->camera_boom_scale > hit_scale &&
		renderer->camera_boom_scale < 1.0f) ||
		vec3_distance(release_eye, clear_desired) < 0.0001f) {
		*failure = "camera obstruction release snapped to the full boom";
		return 0;
	}
	for (int i = 0; i < 120; ++i) {
		smooth_camera_obstruction(
			renderer, &track, clear_anchor, clear_desired, 1.0f / 60.0f);
	}
	if (fabsf(renderer->camera_boom_scale - 1.0f) > 0.001f) {
		*failure = "camera obstruction boom did not finish releasing";
		return 0;
	}

	Renderer_ResetCamera(renderer);
	return 1;
}

int Renderer_RunSelfTest(char *error_buffer, size_t error_buffer_size)
{
	char create_error[256] = { 0 };
	Renderer *renderer = Renderer_Create(
		NULL, 64, 64, create_error, sizeof(create_error));
	if (renderer == NULL) {
		if (error_buffer != NULL && error_buffer_size > 0)
			snprintf(error_buffer, error_buffer_size, "%s", create_error);
		return 0;
	}

	const char *failure = NULL;
	const uint32_t far_color = rgb_color(220, 40, 40);
	const uint32_t near_color = rgb_color(40, 220, 80);
	DrawTri far_tri = make_test_triangle(10.0f, far_color);
	DrawTri near_tri = make_test_triangle(5.0f, near_color);
	const size_t sample = 12 * 64 + 12;

	clear_test_target(renderer, 0);
	fill_triangle(renderer, &far_tri);
	fill_triangle(renderer, &near_tri);
	if (renderer->pixels[sample] != near_color)
		failure = "near triangle did not overwrite far triangle";

	clear_test_target(renderer, 0);
	fill_triangle(renderer, &near_tri);
	fill_triangle(renderer, &far_tri);
	if (failure == NULL && renderer->pixels[sample] != near_color)
		failure = "far triangle overwrote near triangle";

	Camera camera;
	memset(&camera, 0, sizeof(camera));
	camera.right = vec3(1.0f, 0.0f, 0.0f);
	camera.up = vec3(0.0f, 1.0f, 0.0f);
	camera.forward = vec3(0.0f, 0.0f, 1.0f);
	camera.focal = 50.0f;
	camera.near_z = 0.25f;
	camera.cx = 32.0f;
	camera.cy = 32.0f;
	Vec3 clip_a = vec3(-1.0f, -1.0f, 1.0f);
	Vec3 clip_b = vec3(1.0f, -1.0f, -1.0f);
	Vec3 clip_c = vec3(0.0f, 1.0f, 1.0f);
	Vec3 clip_normal = vec3(0.0f, 0.0f, -1.0f);

	if (failure == NULL) {
		renderer->draw_count = 0;
		renderer->geometry_overflow = 0;
		submit_triangle(renderer, &camera, clip_a, clip_b, clip_c,
			clip_normal, near_color);
		if (renderer->draw_count == 0)
			failure = "near-plane clipping produced no triangles";
	}
	if (failure == NULL) {
		for (int i = 0; i < renderer->draw_count; ++i) {
			const DrawTri *tri = &renderer->draw_tris[i];
			if (!draw_tri_is_finite(tri) || tri->inv_z0 <= 0.0f ||
				tri->inv_z1 <= 0.0f || tri->inv_z2 <= 0.0f ||
				tri->inv_z0 > 4.0001f || tri->inv_z1 > 4.0001f ||
				tri->inv_z2 > 4.0001f) {
				failure = "near-plane clipping produced invalid depth";
				break;
			}
		}
	}
	if (failure == NULL) {
		int previous_count = renderer->draw_count;
		submit_triangle(renderer, &camera, vec3(NAN, 0.0f, 1.0f),
			clip_b, clip_c, clip_normal, near_color);
		if (renderer->draw_count != previous_count)
			failure = "non-finite geometry was not rejected";
	}
	if (failure == NULL) {
		renderer->draw_count = RENDER_MAX_TRIS;
		renderer->geometry_overflow = 0;
		submit_triangle(renderer, &camera, clip_a, clip_b, clip_c,
			clip_normal, near_color);
		if (!renderer->geometry_overflow)
			failure = "geometry overflow was not reported";
	}
	if (failure == NULL) {
		DrawTri degenerate = make_test_triangle(1.0f, far_color);
		degenerate.x1 = degenerate.x0;
		degenerate.y1 = degenerate.y0;
		degenerate.x2 = degenerate.x0;
		degenerate.y2 = degenerate.y0;
		clear_test_target(renderer, near_color);
		fill_triangle(renderer, &degenerate);
		if (renderer->pixels[sample] != near_color ||
			renderer->depth_pixels[sample] != 0.0f)
			failure = "degenerate triangle changed the target";
	}
	if (failure == NULL) {
		const float degrees = RENDER_PI / 180.0f;
		float stepped = camera_lerp_angle(
			179.0f * degrees, -179.0f * degrees, 0.5f);
		float step = camera_wrap_angle(stepped - 179.0f * degrees);
		if (fabsf(step - degrees) > 0.0001f)
			failure = "camera yaw crossed the long way around the angle boundary";
	}
	if (failure == NULL) {
		float stopped = camera_desired_yaw(0.2f, 1.4f, 0.0f, 0.0f, 1.0f);
		float moving = camera_desired_yaw(0.2f, 1.4f, 3.0f, 3.0f, 1.0f);
		float reversing = camera_desired_yaw(0.2f, 2.8f, 3.0f, -3.0f, -0.3f);
		if (fabsf(stopped - 0.2f) > 0.0001f ||
			fabsf(moving - 1.4f) > 0.0001f)
			failure = "camera speed fallback selected the wrong yaw";
		if (failure == NULL && fabsf(reversing + 0.3f) > 0.0001f)
			failure = "reverse motion swung the camera yaw";
	}
	if (failure == NULL) {
		if (camera_wrap_angle(NAN) != 0.0f ||
			fabsf(fabsf(camera_wrap_angle(5.0f * RENDER_PI)) - RENDER_PI) > 0.0001f)
			failure = "camera yaw was not finite and bounded";
	}
	if (failure == NULL) {
		float close_distance = camera_obstruction_distance(0.10f);
		float far_distance = camera_obstruction_distance(10.0f);
		if (!(close_distance > 0.0f && close_distance < 0.10f) ||
			fabsf(far_distance - 9.70f) > 0.0001f)
			failure = "camera obstruction distance crossed a close hit";
	}
	if (failure == NULL) {
		GmVec3 vertices[3] = {
			{ -100.0f, -100.0f, 80.0f },
			{ 0.0f, 100.0f, 80.0f },
			{ 100.0f, -100.0f, 80.0f },
		};
		GmSurfMeshFace face;
		memset(&face, 0, sizeof(face));
		face.normal = (GmVec3){ 0.0f, 0.0f, -1.0f };
		face.vertex[0] = 0; face.vertex[1] = 1; face.vertex[2] = 2;
		GmSurfMesh mesh;
		memset(&mesh, 0, sizeof(mesh));
		mesh.vertices = vertices;
		mesh.vertex_count = 3;
		mesh.faces = &face;
		mesh.face_count = 1;
		TmnfTrack track;
		memset(&track, 0, sizeof(track));
		track.meshes = &mesh;
		track.mesh_count = 1;

		Vec3 anchor = vec3(0.0f, 1.0f, 78.0f);
		Vec3 desired = vec3(0.0f, 4.0f, 70.0f);
		Vec3 eye = obstruct_camera_eye(&track, anchor, desired);
		if (vec3_distance(eye, desired) > 1e-5f)
			failure = "look-ahead wall incorrectly moved the rear camera";

		Vec3 close_anchor = vec3(0.0f, 1.0f, 79.9f);
		Vec3 close_desired = vec3(0.0f, 1.0f, 82.0f);
		eye = obstruct_camera_eye(&track, close_anchor, close_desired);
		if (failure == NULL &&
			!(eye.z > close_anchor.z && eye.z < 80.0f))
			failure = "close camera hit crossed the wall";
	}
	if (failure == NULL) {
		DrawTri left = make_test_triangle(1.0f, far_color);
		DrawTri right = make_test_triangle(1.0f, near_color);
		left.x0 = 8.5f; left.y0 = 8.5f;
		left.x1 = 32.5f; left.y1 = 8.5f;
		left.x2 = 32.5f; left.y2 = 56.5f;
		right.x0 = 32.5f; right.y0 = 8.5f;
		right.x1 = 56.5f; right.y1 = 8.5f;
		right.x2 = 32.5f; right.y2 = 56.5f;
		left.alpha = 128; left.write_depth = 0;
		right.alpha = 128; right.write_depth = 0;
		clear_test_target(renderer, 0);
		fill_triangle(renderer, &left);
		fill_triangle(renderer, &right);
		size_t shared_sample = 12 * 64 + 32;
		uint32_t expected = blend_color(0, near_color, 128);
		if (renderer->pixels[shared_sample] != expected)
			failure = "shared transparent edge was blended more than once";
	}
	if (failure == NULL)
		(void)camera_state_self_test(renderer, &failure);
	if (failure == NULL) {
		renderer->camera_initialized = 1;
		renderer->have_previous_elapsed = 1;
		renderer->camera_boom_scale = 0.25f;
		Renderer_ResetCamera(renderer);
		if (renderer->camera_initialized || renderer->have_previous_elapsed ||
			renderer->camera_boom_scale != 1.0f)
			failure = "camera reset retained stale smoothing state";
	}

	Renderer_Destroy(renderer);
	if (failure != NULL) {
		if (error_buffer != NULL && error_buffer_size > 0)
			snprintf(error_buffer, error_buffer_size, "%s", failure);
		return 0;
	}
	if (error_buffer != NULL && error_buffer_size > 0)
		snprintf(error_buffer, error_buffer_size, "PASS");
	return 1;
}

void Renderer_Present(Renderer *renderer, HDC target_dc)
{
	if (renderer == NULL || target_dc == NULL)
		return;
	BitBlt(target_dc, 0, 0, renderer->width, renderer->height,
		renderer->memory_dc, 0, 0, SRCCOPY);
}
