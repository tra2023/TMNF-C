#include "render.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "synthetic_assets.h"
#include "vehicle.h"

#define RENDER_MAX_TRIS 4096
#define RENDER_PI 3.14159265358979323846f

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
	float depth;
	uint32_t color;
} DrawTri;

typedef struct {
	Vec3 eye;
	Vec3 right;
	Vec3 up;
	Vec3 forward;
	float focal;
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
	DrawTri draw_tris[RENDER_MAX_TRIS];
	int draw_count;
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

static void submit_triangle(
	Renderer *renderer, const Camera *camera, Vec3 a, Vec3 b, Vec3 c,
	Vec3 normal, uint32_t base_color)
{
	Vec3 centroid = vec3_mul(vec3_add(vec3_add(a, b), c), 1.0f / 3.0f);
	if (vec3_dot(normal, vec3_sub(camera->eye, centroid)) <= 0.0f)
		return;

	static const Vec3 light = { -0.42f, 0.80f, 0.42f };
	float diffuse = vec3_dot(normal, light);
	if (diffuse < 0.0f)
		diffuse = 0.0f;
	float brightness = 0.42f + 0.58f * diffuse;
	uint32_t color = shade_color(base_color, brightness);

	ViewVert input[3];
	transform_to_view(camera, a, &input[0]);
	transform_to_view(camera, b, &input[1]);
	transform_to_view(camera, c, &input[2]);

	const float near_z = 0.25f;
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
	}
	for (int i = 1; i + 1 < clipped_count; ++i) {
		if (renderer->draw_count >= RENDER_MAX_TRIS)
			return;
		DrawTri *tri = &renderer->draw_tris[renderer->draw_count++];
		tri->x0 = projected[0].x; tri->y0 = projected[0].y;
		tri->x1 = projected[i].x; tri->y1 = projected[i].y;
		tri->x2 = projected[i + 1].x; tri->y2 = projected[i + 1].y;
		tri->depth = (clipped[0].z + clipped[i].z + clipped[i + 1].z) / 3.0f;
		tri->color = color;
	}
}

static void submit_quad(
	Renderer *renderer, const Camera *camera, Vec3 a, Vec3 b, Vec3 c,
	Vec3 d, uint32_t color)
{
	Vec3 normal = vec3_normalize(vec3_cross(vec3_sub(b, a), vec3_sub(c, a)));
	submit_triangle(renderer, camera, a, b, c, normal, color);
	submit_triangle(renderer, camera, a, c, d, normal, color);
}

static uint32_t track_material_color(uint16_t material)
{
	switch (material) {
	case SYNTHETIC_MAT_FLOOR: return rgb_color(92, 100, 108);
	case SYNTHETIC_MAT_WALL: return rgb_color(142, 78, 66);
	case SYNTHETIC_MAT_RAMP: return rgb_color(158, 136, 78);
	case SYNTHETIC_MAT_START_PAD: return rgb_color(70, 146, 96);
	case SYNTHETIC_MAT_MARKER: return rgb_color(78, 108, 172);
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

static void build_car_triangles(
	Renderer *renderer, const Camera *camera, const TmnfWorld *world)
{
	const CHmsStateDyna *state = World_GetPlayerState(world);
	const CSceneVehicleCar *vehicle =
		World_GetPlayerVehicle((TmnfWorld *)world);
	uint32_t body_color = rgb_color(226, 92, 42);
	uint32_t cabin_color = rgb_color(64, 112, 182);
	uint32_t wheel_color = rgb_color(34, 36, 40);

	/* Wheels first, then the chassis and a small cabin so heading and roll
	 * are readable. The car is submitted in layer order rather than depth
	 * sorted; each convex box is back-face culled. */
	for (uint32_t i = 0; i < 4; ++i) {
		const CSceneVehicleCarWheel *wheel = &vehicle->wheels[i];
		float radius = wheel->radius > 0.01f ? wheel->radius : 0.35f;
		Vec3 local_center = vec3(
			wheel->offset_from_vehicle.x,
			-wheel->real_time.damper_absorb,
			wheel->offset_from_vehicle.z);
		submit_car_box(renderer, camera, state, local_center,
			vec3(0.14f, radius, radius), wheel_color);
	}
	submit_car_box(renderer, camera, state,
		vec3(0.0f, 0.05f, 0.0f), vec3(0.80f, 0.24f, 1.55f), body_color);
	submit_car_box(renderer, camera, state,
		vec3(0.0f, 0.38f, -0.20f), vec3(0.58f, 0.10f, 0.72f), cabin_color);
}

static int compare_draw_tris(const void *left, const void *right)
{
	float a = ((const DrawTri *)left)->depth;
	float b = ((const DrawTri *)right)->depth;
	if (a < b)
		return 1;
	if (a > b)
		return -1;
	return 0;
}

static inline float edge_function(
	float ax, float ay, float bx, float by, float px, float py)
{
	return (bx - ax) * (py - ay) - (by - ay) * (px - ax);
}

static void fill_triangle(
	Renderer *renderer, const DrawTri *tri)
{
	float min_x = tri->x0 < tri->x1 ? tri->x0 : tri->x1;
	if (tri->x2 < min_x) min_x = tri->x2;
	float max_x = tri->x0 > tri->x1 ? tri->x0 : tri->x1;
	if (tri->x2 > max_x) max_x = tri->x2;
	float min_y = tri->y0 < tri->y1 ? tri->y0 : tri->y1;
	if (tri->y2 < min_y) min_y = tri->y2;
	float max_y = tri->y0 > tri->y1 ? tri->y0 : tri->y1;
	if (tri->y2 > max_y) max_y = tri->y2;

	int x0 = (int)floorf(min_x);
	int x1 = (int)ceilf(max_x);
	int y0 = (int)floorf(min_y);
	int y1 = (int)ceilf(max_y);
	if (x0 < 0) x0 = 0;
	if (y0 < 0) y0 = 0;
	if (x1 > renderer->width - 1) x1 = renderer->width - 1;
	if (y1 > renderer->height - 1) y1 = renderer->height - 1;
	if (x0 > x1 || y0 > y1)
		return;

	float area = edge_function(
		tri->x0, tri->y0, tri->x1, tri->y1, tri->x2, tri->y2);
	if (fabsf(area) < 1e-5f)
		return;
	float sign = area > 0.0f ? 1.0f : -1.0f;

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
			if (sign * e0 >= -1e-4f && sign * e1 >= -1e-4f &&
				sign * e2 >= -1e-4f)
				row[x] = color;
			e0 += step_x0;
			e1 += step_x1;
			e2 += step_x2;
		}
	}
}

static void draw_background(Renderer *renderer)
{
	int width = renderer->width;
	int height = renderer->height;
	for (int y = 0; y < height; ++y) {
		float t = (float)y / (float)(height > 1 ? height - 1 : 1);
		unsigned r = (unsigned)(70.0f + 120.0f * t);
		unsigned g = (unsigned)(112.0f + 88.0f * t);
		unsigned b = (unsigned)(170.0f + 55.0f * t);
		uint32_t color = rgb_color(r, g, b);
		uint32_t *row = renderer->pixels + (size_t)y * width;
		for (int x = 0; x < width; ++x)
			row[x] = color;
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

	const char *controls =
		"W/Up accelerate   S/Down brake-reverse   A/D steer   R reset   Esc quit";
	draw_text_shadow(renderer->memory_dc, 18, renderer->height - 34,
		controls, RGB(225, 232, 240));
}

static void make_camera(Camera *camera, const TmnfWorld *world,
	int width, int height)
{
	const CHmsStateDyna *state = World_GetPlayerState(world);
	float forward_x = state->rot.m[2];
	float forward_z = state->rot.m[8];
	float horizontal = sqrtf(forward_x * forward_x + forward_z * forward_z);
	if (horizontal < 1e-4f) {
		forward_x = 0.0f;
		forward_z = 1.0f;
	} else {
		forward_x /= horizontal;
		forward_z /= horizontal;
	}
	Vec3 car_pos = vec3(state->pos.x, state->pos.y, state->pos.z);
	camera->eye = vec3(
		car_pos.x - forward_x * 7.5f,
		car_pos.y + 3.6f,
		car_pos.z - forward_z * 7.5f);
	Vec3 target = vec3(
		car_pos.x + forward_x * 3.0f, car_pos.y + 0.55f,
		car_pos.z + forward_z * 3.0f);
	camera->forward = vec3_normalize(vec3_sub(target, camera->eye));
	Vec3 world_up = vec3(0.0f, 1.0f, 0.0f);
	camera->right = vec3_normalize(vec3_cross(camera->forward, world_up));
	camera->up = vec3_normalize(vec3_cross(camera->right, camera->forward));
	float fov_y = 62.0f * RENDER_PI / 180.0f;
	camera->focal = ((float)height * 0.5f) / tanf(fov_y * 0.5f);
	camera->cx = (float)width * 0.5f;
	camera->cy = (float)height * 0.5f;
}

Renderer *Renderer_Create(
	HWND window, int width, int height, char *error_buffer,
	size_t error_buffer_size)
{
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
	free(renderer);
}

void Renderer_DrawFrame(
	Renderer *renderer, const TmnfTrack *track, const TmnfWorld *world,
	float elapsed_seconds)
{
	if (renderer == NULL || world == NULL)
		return;
	draw_background(renderer);
	Camera camera;
	make_camera(&camera, world, renderer->width, renderer->height);
	/* Track first, then the car: the car is the focus of the chase view
	 * and drawing it after the track keeps large floor/pad triangles from
	 * painter-sorting over it. */
	renderer->draw_count = 0;
	build_track_triangles(renderer, &camera, track);
	qsort(renderer->draw_tris, (size_t)renderer->draw_count,
		sizeof(renderer->draw_tris[0]), compare_draw_tris);
	for (int i = 0; i < renderer->draw_count; ++i)
		fill_triangle(renderer, &renderer->draw_tris[i]);
	renderer->draw_count = 0;
	build_car_triangles(renderer, &camera, world);
	for (int i = 0; i < renderer->draw_count; ++i)
		fill_triangle(renderer, &renderer->draw_tris[i]);
	draw_hud(renderer, world, elapsed_seconds);
}

void Renderer_Present(Renderer *renderer, HDC target_dc)
{
	if (renderer == NULL || target_dc == NULL)
		return;
	BitBlt(target_dc, 0, 0, renderer->width, renderer->height,
		renderer->memory_dc, 0, 0, SRCCOPY);
}
