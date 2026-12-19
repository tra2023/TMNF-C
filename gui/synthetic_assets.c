#include "synthetic_assets.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#if defined(_WIN32)
#define WIN32_LEAN_AND_MEAN
#include <windows.h>
#endif

#define SYNTHETIC_ASSET_VERSION_LINE "tmnf-c-synthetic-assets-v4"
#define SYNTHETIC_HEADER_SIZE 0x150u
#define SYNTHETIC_MAX_TRIS 2048

static const uint8_t TMNF_21126_EXE_SHA256[32] = {
	0x38, 0x47, 0xcf, 0x9f, 0x20, 0xbf, 0xc6, 0x39,
	0x14, 0x45, 0x00, 0x60, 0xed, 0x52, 0x8c, 0x12,
	0x10, 0x4f, 0x74, 0x3d, 0x96, 0xad, 0x23, 0xd6,
	0xe7, 0x6a, 0xbd, 0x17, 0x8d, 0xe8, 0xc8, 0x4f,
};

/* ---- SHA-256 ----------------------------------------------------------- */

typedef struct {
	uint32_t state[8];
	uint64_t byte_count;
	uint8_t block[64];
	uint32_t block_len;
} Sha256;

static const uint32_t SHA256_K[64] = {
	0x428a2f98, 0x71374491, 0xb5c0fbcf, 0xe9b5dba5,
	0x3956c25b, 0x59f111f1, 0x923f82a4, 0xab1c5ed5,
	0xd807aa98, 0x12835b01, 0x243185be, 0x550c7dc3,
	0x72be5d74, 0x80deb1fe, 0x9bdc06a7, 0xc19bf174,
	0xe49b69c1, 0xefbe4786, 0x0fc19dc6, 0x240ca1cc,
	0x2de92c6f, 0x4a7484aa, 0x5cb0a9dc, 0x76f988da,
	0x983e5152, 0xa831c66d, 0xb00327c8, 0xbf597fc7,
	0xc6e00bf3, 0xd5a79147, 0x06ca6351, 0x14292967,
	0x27b70a85, 0x2e1b2138, 0x4d2c6dfc, 0x53380d13,
	0x650a7354, 0x766a0abb, 0x81c2c92e, 0x92722c85,
	0xa2bfe8a1, 0xa81a664b, 0xc24b8b70, 0xc76c51a3,
	0xd192e819, 0xd6990624, 0xf40e3585, 0x106aa070,
	0x19a4c116, 0x1e376c08, 0x2748774c, 0x34b0bcb5,
	0x391c0cb3, 0x4ed8aa4a, 0x5b9cca4f, 0x682e6ff3,
	0x748f82ee, 0x78a5636f, 0x84c87814, 0x8cc70208,
	0x90befffa, 0xa4506ceb, 0xbef9a3f7, 0xc67178f2,
};

static uint32_t rotr32(uint32_t value, uint32_t bits)
{
	return (value >> bits) | (value << (32 - bits));
}

static uint32_t load_be32(const uint8_t *p)
{
	return (uint32_t)p[0] << 24 | (uint32_t)p[1] << 16 |
		(uint32_t)p[2] << 8 | p[3];
}

static void store_be32(uint8_t *p, uint32_t value)
{
	p[0] = (uint8_t)(value >> 24);
	p[1] = (uint8_t)(value >> 16);
	p[2] = (uint8_t)(value >> 8);
	p[3] = (uint8_t)value;
}

static void sha256_transform(Sha256 *ctx, const uint8_t block[64])
{
	uint32_t w[64];
	for (uint32_t i = 0; i < 16; ++i)
		w[i] = load_be32(block + i * 4);
	for (uint32_t i = 16; i < 64; ++i) {
		uint32_t s0 = rotr32(w[i - 15], 7) ^
			rotr32(w[i - 15], 18) ^ (w[i - 15] >> 3);
		uint32_t s1 = rotr32(w[i - 2], 17) ^
			rotr32(w[i - 2], 19) ^ (w[i - 2] >> 10);
		w[i] = w[i - 16] + s0 + w[i - 7] + s1;
	}
	uint32_t a = ctx->state[0];
	uint32_t b = ctx->state[1];
	uint32_t c = ctx->state[2];
	uint32_t d = ctx->state[3];
	uint32_t e = ctx->state[4];
	uint32_t f = ctx->state[5];
	uint32_t g = ctx->state[6];
	uint32_t h = ctx->state[7];
	for (uint32_t i = 0; i < 64; ++i) {
		uint32_t s1 = rotr32(e, 6) ^ rotr32(e, 11) ^ rotr32(e, 25);
		uint32_t choose = (e & f) ^ (~e & g);
		uint32_t t1 = h + s1 + choose + SHA256_K[i] + w[i];
		uint32_t s0 = rotr32(a, 2) ^ rotr32(a, 13) ^ rotr32(a, 22);
		uint32_t majority = (a & b) ^ (a & c) ^ (b & c);
		uint32_t t2 = s0 + majority;
		h = g;
		g = f;
		f = e;
		e = d + t1;
		d = c;
		c = b;
		b = a;
		a = t1 + t2;
	}
	ctx->state[0] += a;
	ctx->state[1] += b;
	ctx->state[2] += c;
	ctx->state[3] += d;
	ctx->state[4] += e;
	ctx->state[5] += f;
	ctx->state[6] += g;
	ctx->state[7] += h;
}

static void sha256_init(Sha256 *ctx)
{
	*ctx = (Sha256){
		.state = {
			0x6a09e667, 0xbb67ae85, 0x3c6ef372, 0xa54ff53a,
			0x510e527f, 0x9b05688c, 0x1f83d9ab, 0x5be0cd19,
		},
	};
}

static void sha256_update(Sha256 *ctx, const void *data, size_t len)
{
	const uint8_t *bytes = data;
	ctx->byte_count += len;
	while (len != 0) {
		size_t space = 64 - ctx->block_len;
		size_t take = len < space ? len : space;
		memcpy(ctx->block + ctx->block_len, bytes, take);
		ctx->block_len += (uint32_t)take;
		bytes += take;
		len -= take;
		if (ctx->block_len == 64) {
			sha256_transform(ctx, ctx->block);
			ctx->block_len = 0;
		}
	}
}

static void sha256_final(Sha256 *ctx, uint8_t digest[32])
{
	uint64_t bit_count = ctx->byte_count * 8;
	ctx->block[ctx->block_len++] = 0x80;
	if (ctx->block_len > 56) {
		memset(ctx->block + ctx->block_len, 0, 64 - ctx->block_len);
		sha256_transform(ctx, ctx->block);
		ctx->block_len = 0;
	}
	memset(ctx->block + ctx->block_len, 0, 56 - ctx->block_len);
	for (uint32_t i = 0; i < 8; ++i)
		ctx->block[63 - i] = (uint8_t)(bit_count >> (i * 8));
	sha256_transform(ctx, ctx->block);
	for (uint32_t i = 0; i < 8; ++i)
		store_be32(digest + i * 4, ctx->state[i]);
}

static void sha256_buffer(const void *data, size_t len, uint8_t digest[32])
{
	Sha256 ctx;
	sha256_init(&ctx);
	sha256_update(&ctx, data, len);
	sha256_final(&ctx, digest);
}

/* ---- byte buffer helpers ----------------------------------------------- */

typedef struct {
	uint8_t *data;
	size_t size;
	size_t capacity;
} Buffer;

static int buffer_reserve(Buffer *buffer, size_t extra)
{
	if (extra > (size_t)-1 - buffer->size)
		return 0;
	size_t needed = buffer->size + extra;
	if (needed <= buffer->capacity)
		return 1;
	size_t capacity = buffer->capacity ? buffer->capacity : 4096;
	while (capacity < needed) {
		if (capacity > ((size_t)-1) / 2)
			return 0;
		capacity *= 2;
	}
	uint8_t *data = realloc(buffer->data, capacity);
	if (data == NULL)
		return 0;
	buffer->data = data;
	buffer->capacity = capacity;
	return 1;
}

static int buffer_append_zero(Buffer *buffer, size_t size)
{
	if (!buffer_reserve(buffer, size))
		return 0;
	memset(buffer->data + buffer->size, 0, size);
	buffer->size += size;
	return 1;
}

static int buffer_append(Buffer *buffer, const void *data, size_t size)
{
	if (!buffer_reserve(buffer, size))
		return 0;
	memcpy(buffer->data + buffer->size, data, size);
	buffer->size += size;
	return 1;
}

static int buffer_align(Buffer *buffer, size_t alignment)
{
	size_t remainder = buffer->size % alignment;
	if (remainder == 0)
		return 1;
	return buffer_append_zero(buffer, alignment - remainder);
}

static void put_u16(uint8_t *p, uint16_t value)
{
	memcpy(p, &value, sizeof(value));
}

static void put_u32(uint8_t *p, uint32_t value)
{
	memcpy(p, &value, sizeof(value));
}

static void put_i32(uint8_t *p, int32_t value)
{
	memcpy(p, &value, sizeof(value));
}

static void put_u64(uint8_t *p, uint64_t value)
{
	memcpy(p, &value, sizeof(value));
}

static void put_f32(uint8_t *p, float value)
{
	memcpy(p, &value, sizeof(value));
}

static void put_vec3(uint8_t *p, float x, float y, float z)
{
	put_f32(p + 0, x);
	put_f32(p + 4, y);
	put_f32(p + 8, z);
}

static void put_identity_iso(uint8_t *p)
{
	memset(p, 0, 48);
	put_f32(p + 0, 1.0f);
	put_f32(p + 16, 1.0f);
	put_f32(p + 32, 1.0f);
}

static void put_translated_iso(uint8_t *p, float x, float y, float z)
{
	put_identity_iso(p);
	put_f32(p + 36, x);
	put_f32(p + 40, y);
	put_f32(p + 44, z);
}

/* ---- filesystem -------------------------------------------------------- */

#if defined(_WIN32)
static int directory_exists(const char *path)
{
	DWORD attributes = GetFileAttributesA(path);
	return attributes != INVALID_FILE_ATTRIBUTES &&
		(attributes & FILE_ATTRIBUTE_DIRECTORY) != 0;
}

static int create_directory(const char *path)
{
	if (directory_exists(path))
		return 1;
	if (CreateDirectoryA(path, NULL))
		return 1;
	return GetLastError() == ERROR_ALREADY_EXISTS && directory_exists(path);
}

static int file_exists(const char *path)
{
	DWORD attributes = GetFileAttributesA(path);
	return attributes != INVALID_FILE_ATTRIBUTES &&
		(attributes & FILE_ATTRIBUTE_DIRECTORY) == 0;
}
#else
static int directory_exists(const char *path)
{
	(void)path;
	return 0;
}
static int create_directory(const char *path)
{
	(void)path;
	return 0;
}
static int file_exists(const char *path)
{
	FILE *file = fopen(path, "rb");
	if (file == NULL)
		return 0;
	fclose(file);
	return 1;
}
#endif

static int join_path(
	char *out, size_t capacity, const char *left, const char *right)
{
	int written = snprintf(out, capacity, "%s\\%s", left, right);
	return written > 0 && (size_t)written < capacity;
}

static int write_file_bytes(const char *path, const void *data, size_t size)
{
	FILE *file = fopen(path, "wb");
	if (file == NULL)
		return 0;
	int ok = fwrite(data, 1, size, file) == size;
	if (fclose(file) != 0)
		ok = 0;
	return ok;
}

static int hex_nibble(char c)
{
	if (c >= '0' && c <= '9')
		return c - '0';
	if (c >= 'a' && c <= 'f')
		return c - 'a' + 10;
	if (c >= 'A' && c <= 'F')
		return c - 'A' + 10;
	return -1;
}

static int parse_hex_sha256(const char *hex, uint8_t digest[32])
{
	for (uint32_t i = 0; i < 32; ++i) {
		int high = hex_nibble(hex[i * 2]);
		int low = hex_nibble(hex[i * 2 + 1]);
		if (high < 0 || low < 0)
			return 0;
		digest[i] = (uint8_t)(high << 4 | low);
	}
	return hex[64] == '\0' || hex[64] == '\n' || hex[64] == '\r';
}

static int try_load_marker(
	const char *marker_path, const char *track_path,
	const char *vehicle_path, uint8_t digest[32])
{
	if (!file_exists(track_path) || !file_exists(vehicle_path))
		return 0;
	FILE *file = fopen(marker_path, "rb");
	if (file == NULL)
		return 0;
	char buffer[256];
	size_t length = fread(buffer, 1, sizeof(buffer) - 1, file);
	fclose(file);
	buffer[length] = '\0';
	const char *newline = strchr(buffer, '\n');
	if (newline == NULL)
		return 0;
	size_t line_length = (size_t)(newline - buffer);
	if (line_length != strlen(SYNTHETIC_ASSET_VERSION_LINE) ||
		memcmp(buffer, SYNTHETIC_ASSET_VERSION_LINE, line_length) != 0)
		return 0;
	return parse_hex_sha256(newline + 1, digest);
}

static void write_marker_hex(char *out, const uint8_t digest[32])
{
	static const char digits[] = "0123456789abcdef";
	for (uint32_t i = 0; i < 32; ++i) {
		out[i * 2] = digits[digest[i] >> 4];
		out[i * 2 + 1] = digits[digest[i] & 15];
	}
	out[64] = '\0';
}

/* ---- synthetic track --------------------------------------------------- */

typedef struct {
	GmVec3 v[3];
	GmVec3 normal;
	uint16_t material;
} Tri;

typedef struct {
	Tri tris[SYNTHETIC_MAX_TRIS];
	uint32_t count;
} TrackGeometry;

static void geometry_add_tri(
	TrackGeometry *geometry, GmVec3 a, GmVec3 b, GmVec3 c, uint16_t material)
{
	if (geometry->count >= SYNTHETIC_MAX_TRIS)
		return;
	Tri *tri = &geometry->tris[geometry->count++];
	tri->v[0] = a;
	tri->v[1] = b;
	tri->v[2] = c;
	float e1x = b.x - a.x, e1y = b.y - a.y, e1z = b.z - a.z;
	float e2x = c.x - a.x, e2y = c.y - a.y, e2z = c.z - a.z;
	float nx = e1y * e2z - e1z * e2y;
	float ny = e1z * e2x - e1x * e2z;
	float nz = e1x * e2y - e1y * e2x;
	float length = sqrtf(nx * nx + ny * ny + nz * nz);
	if (length > 1e-20f) {
		nx /= length;
		ny /= length;
		nz /= length;
	} else {
		nx = 0.0f;
		ny = 1.0f;
		nz = 0.0f;
	}
	tri->normal = (GmVec3){ nx, ny, nz };
	tri->material = material;
}

static void geometry_add_quad(
	TrackGeometry *geometry, GmVec3 a, GmVec3 b, GmVec3 c, GmVec3 d,
	uint16_t material)
{
	geometry_add_tri(geometry, a, b, c, material);
	geometry_add_tri(geometry, a, c, d, material);
}

static void geometry_add_box(
	TrackGeometry *geometry, float x0, float x1, float y0, float y1,
	float z0, float z1, uint16_t material)
{
	GmVec3 a, b, c, d;
	/* +X */
	a = (GmVec3){ x1, y0, z1 }; b = (GmVec3){ x1, y0, z0 };
	c = (GmVec3){ x1, y1, z0 }; d = (GmVec3){ x1, y1, z1 };
	geometry_add_quad(geometry, a, b, c, d, material);
	/* -X */
	a = (GmVec3){ x0, y0, z0 }; b = (GmVec3){ x0, y0, z1 };
	c = (GmVec3){ x0, y1, z1 }; d = (GmVec3){ x0, y1, z0 };
	geometry_add_quad(geometry, a, b, c, d, material);
	/* +Y */
	a = (GmVec3){ x0, y1, z0 }; b = (GmVec3){ x0, y1, z1 };
	c = (GmVec3){ x1, y1, z1 }; d = (GmVec3){ x1, y1, z0 };
	geometry_add_quad(geometry, a, b, c, d, material);
	/* -Y */
	a = (GmVec3){ x0, y0, z0 }; b = (GmVec3){ x1, y0, z0 };
	c = (GmVec3){ x1, y0, z1 }; d = (GmVec3){ x0, y0, z1 };
	geometry_add_quad(geometry, a, b, c, d, material);
	/* +Z */
	a = (GmVec3){ x0, y0, z1 }; b = (GmVec3){ x1, y0, z1 };
	c = (GmVec3){ x1, y1, z1 }; d = (GmVec3){ x0, y1, z1 };
	geometry_add_quad(geometry, a, b, c, d, material);
	/* -Z */
	a = (GmVec3){ x1, y0, z0 }; b = (GmVec3){ x0, y0, z0 };
	c = (GmVec3){ x0, y1, z0 }; d = (GmVec3){ x1, y1, z0 };
	geometry_add_quad(geometry, a, b, c, d, material);
}

/* Wedge rising along +Z from y=0 at z0 to y=height at z1. */
static void geometry_add_ramp(
	TrackGeometry *geometry, float x0, float x1, float z0, float z1,
	float height, uint16_t material)
{
	GmVec3 top0 = { x1, 0.0f, z0 };
	GmVec3 top1 = { x0, 0.0f, z0 };
	GmVec3 top2 = { x0, height, z1 };
	GmVec3 top3 = { x1, height, z1 };
	geometry_add_quad(geometry, top0, top1, top2, top3, material);
	/* Back face at z1. */
	GmVec3 back0 = { x0, 0.0f, z1 };
	GmVec3 back1 = { x1, 0.0f, z1 };
	GmVec3 back2 = { x1, height, z1 };
	GmVec3 back3 = { x0, height, z1 };
	geometry_add_quad(geometry, back0, back1, back2, back3, material);
	/* -X triangular side. */
	GmVec3 side0 = { x0, 0.0f, z0 };
	GmVec3 side1 = { x0, 0.0f, z1 };
	GmVec3 side2 = { x0, height, z1 };
	geometry_add_tri(geometry, side0, side1, side2, material);
	/* +X triangular side. */
	GmVec3 other0 = { x1, 0.0f, z0 };
	GmVec3 other1 = { x1, height, z1 };
	GmVec3 other2 = { x1, 0.0f, z1 };
	geometry_add_tri(geometry, other0, other1, other2, material);
	/* Bottom face. */
	GmVec3 bottom0 = { x0, 0.0f, z0 };
	GmVec3 bottom1 = { x1, 0.0f, z0 };
	GmVec3 bottom2 = { x1, 0.0f, z1 };
	GmVec3 bottom3 = { x0, 0.0f, z1 };
	geometry_add_quad(geometry, bottom0, bottom1, bottom2, bottom3, material);
}

static void build_synthetic_track_geometry(TrackGeometry *geometry)
{
	const SyntheticTrackLayout *layout = SyntheticAssets_GetTrackLayout();
	memset(geometry, 0, sizeof(*geometry));
	/* Subdivided floor (8 x 8 cells, 20 m each). */
	for (int gx = 0; gx < layout->floor_grid_cells; ++gx) {
		float x0 = -layout->arena_half_extent +
			(float)gx * layout->floor_cell_size;
		float x1 = x0 + layout->floor_cell_size;
		for (int gz = 0; gz < layout->floor_grid_cells; ++gz) {
			float z0 = -layout->arena_half_extent +
				(float)gz * layout->floor_cell_size;
			float z1 = z0 + layout->floor_cell_size;
			GmVec3 a = { x0, 0.0f, z0 };
			GmVec3 b = { x0, 0.0f, z1 };
			GmVec3 c = { x1, 0.0f, z1 };
			GmVec3 d = { x1, 0.0f, z0 };
			geometry_add_quad(geometry, a, b, c, d, SYNTHETIC_MAT_FLOOR);
		}
	}
	/* Start pad, a hair above the floor to avoid z-fighting. */
	{
		float y = layout->start_pad_y;
		float x0 = -layout->start_pad_half_x;
		float x1 = layout->start_pad_half_x;
		float z0 = layout->start_pad_center_z - layout->start_pad_half_z;
		float z1 = layout->start_pad_center_z + layout->start_pad_half_z;
		GmVec3 a = { x0, y, z0 };
		GmVec3 b = { x0, y, z1 };
		GmVec3 c = { x1, y, z1 };
		GmVec3 d = { x1, y, z0 };
		geometry_add_quad(geometry, a, b, c, d, SYNTHETIC_MAT_START_PAD);
	}
	/* Four boundary walls, solid boxes just outside the arena. */
	geometry_add_box(geometry,
		-layout->wall_outer_extent, -layout->arena_half_extent,
		0.0f, layout->wall_height,
		-layout->wall_outer_extent, layout->wall_outer_extent,
		SYNTHETIC_MAT_WALL);
	geometry_add_box(geometry,
		layout->arena_half_extent, layout->wall_outer_extent,
		0.0f, layout->wall_height,
		-layout->wall_outer_extent, layout->wall_outer_extent,
		SYNTHETIC_MAT_WALL);
	geometry_add_box(geometry,
		-layout->wall_outer_extent, layout->wall_outer_extent,
		0.0f, layout->wall_height,
		layout->arena_half_extent, layout->wall_outer_extent,
		SYNTHETIC_MAT_WALL);
	geometry_add_box(geometry,
		-layout->wall_outer_extent, layout->wall_outer_extent,
		0.0f, layout->wall_height,
		-layout->wall_outer_extent, -layout->arena_half_extent,
		SYNTHETIC_MAT_WALL);
	/* Two ramps ahead of the spawn. */
	geometry_add_ramp(geometry,
		-layout->ramp_outer_x, -layout->ramp_inner_x,
		layout->ramp_z0, layout->ramp_z1, layout->ramp_height,
		SYNTHETIC_MAT_RAMP);
	geometry_add_ramp(geometry,
		layout->ramp_inner_x, layout->ramp_outer_x,
		layout->ramp_z0, layout->ramp_z1, layout->ramp_height,
		SYNTHETIC_MAT_RAMP);
	/* Marker pillars. */
	for (uint32_t i = 0; i < 4; ++i) {
		float x = layout->marker_positions[i][0];
		float z = layout->marker_positions[i][1];
		geometry_add_box(geometry,
			x - layout->marker_half_extent, x + layout->marker_half_extent,
			0.0f, layout->marker_height,
			z - layout->marker_half_extent, z + layout->marker_half_extent,
			SYNTHETIC_MAT_MARKER);
	}
}

static size_t align8_size(size_t value)
{
	return (value + 7u) & ~(size_t)7u;
}

typedef struct {
	size_t offset;
	uint32_t count;
	uint32_t stride;
} SectionPlan;

static int build_track_blob(Buffer *out, uint8_t track_sha256[32])
{
	TrackGeometry geometry;
	build_synthetic_track_geometry(&geometry);
	uint32_t face_count = geometry.count;
	uint32_t vertex_count = face_count * 3;
	if (face_count == 0)
		return 0;

	enum {
		/* The engine only runs static-tree detection when a track has more
		 * than one static entry; the second entry is an inactive filler. */
		ENTRY_COUNT = 2,
		SURFACE_COUNT = 1,
		MESH_COUNT = 1,
		NODE_COUNT_EXTRA = 1,
		MATERIAL_ID_COUNT = SYNTHETIC_MAT_COUNT,
		MATERIAL_DATA_COUNT = 31,
		PAIR_COUNT = 1,
		CORPUS_ISO_COUNT = 1,
		WATER_COUNT = 1,
		WATER_CELL_COUNT = 1,
	};
	uint32_t counts[12] = {
		ENTRY_COUNT, SURFACE_COUNT, MESH_COUNT, vertex_count,
		face_count, face_count + NODE_COUNT_EXTRA, MATERIAL_ID_COUNT,
		MATERIAL_DATA_COUNT, PAIR_COUNT, CORPUS_ISO_COUNT, WATER_COUNT,
		WATER_CELL_COUNT,
	};
	static const uint32_t strides[12] = {
		0x60, 0x18, 0x38, 12, 0x20, 0x20, 1, 8, 0x14, 0x30, 0x28, 1,
	};
	SectionPlan sections[12];
	size_t cursor = SYNTHETIC_HEADER_SIZE;
	for (uint32_t i = 0; i < 12; ++i) {
		cursor = align8_size(cursor);
		sections[i].offset = cursor;
		sections[i].count = counts[i];
		sections[i].stride = strides[i];
		cursor += (size_t)counts[i] * strides[i];
	}
	size_t total_size = align8_size(cursor);
	if (total_size > 0xffffffffu)
		return 0;
	if (!buffer_append_zero(out, total_size))
		return 0;
	uint8_t *file = out->data;
	memset(file, 0, total_size);

	size_t entry_off = sections[0].offset;
	size_t surface_off = sections[1].offset;
	size_t mesh_off = sections[2].offset;
	size_t vertex_off = sections[3].offset;
	size_t face_off = sections[4].offset;
	size_t node_off = sections[5].offset;
	size_t material_ids_off = sections[6].offset;
	size_t material_data_off = sections[7].offset;
	size_t pair_off = sections[8].offset;
	size_t corpus_iso_off = sections[9].offset;
	size_t water_off = sections[10].offset;
	size_t water_cells_off = sections[11].offset;

	/* Vertices and faces. */
	for (uint32_t f = 0; f < face_count; ++f) {
		const Tri *tri = &geometry.tris[f];
		for (uint32_t v = 0; v < 3; ++v) {
			uint8_t *dst = file + vertex_off + (size_t)(f * 3 + v) * 12;
			put_vec3(dst, tri->v[v].x, tri->v[v].y, tri->v[v].z);
		}
		uint8_t *dst = file + face_off + (size_t)f * 0x20;
		put_vec3(dst + 0, tri->normal.x, tri->normal.y, tri->normal.z);
		put_u32(dst + 12, 0);
		put_u32(dst + 16, f * 3 + 0);
		put_u32(dst + 20, f * 3 + 1);
		put_u32(dst + 24, f * 3 + 2);
		put_u16(dst + 28, tri->material);
		put_u16(dst + 30, 0);
	}

	/* Mesh octree: one internal root covering everything, one leaf per face. */
	uint8_t *root_node = file + node_off;
	put_u32(root_node + 0, face_count + 1);
	put_vec3(root_node + 4, 0.0f, 2.0f, 0.0f);
	put_vec3(root_node + 16, 84.0f, 5.0f, 84.0f);
	put_u32(root_node + 28, UINT32_MAX);
	for (uint32_t f = 0; f < face_count; ++f) {
		const Tri *tri = &geometry.tris[f];
		float minx = tri->v[0].x, maxx = tri->v[0].x;
		float miny = tri->v[0].y, maxy = tri->v[0].y;
		float minz = tri->v[0].z, maxz = tri->v[0].z;
		for (uint32_t v = 1; v < 3; ++v) {
			if (tri->v[v].x < minx) minx = tri->v[v].x;
			if (tri->v[v].x > maxx) maxx = tri->v[v].x;
			if (tri->v[v].y < miny) miny = tri->v[v].y;
			if (tri->v[v].y > maxy) maxy = tri->v[v].y;
			if (tri->v[v].z < minz) minz = tri->v[v].z;
			if (tri->v[v].z > maxz) maxz = tri->v[v].z;
		}
		uint8_t *node = file + node_off + (size_t)(f + 1) * 0x20;
		put_u32(node + 0, 1);
		put_vec3(node + 4, (minx + maxx) * 0.5f, (miny + maxy) * 0.5f,
			(minz + maxz) * 0.5f);
		put_vec3(node + 16, (maxx - minx) * 0.5f + 0.05f,
			(maxy - miny) * 0.5f + 0.05f,
			(maxz - minz) * 0.5f + 0.05f);
		put_u32(node + 28, f);
	}

	/* Mesh block. */
	uint8_t *mesh = file + mesh_off;
	put_u16(mesh + 4, 0);
	mesh[6] = 7; /* GM_SURF_MESH */
	put_u32(mesh + 8, vertex_count);
	put_u64(mesh + 16, vertex_off);
	put_u32(mesh + 24, face_count);
	put_u64(mesh + 32, face_off);
	put_u32(mesh + 40, face_count + 1);
	put_u64(mesh + 48, node_off);

	/* Material remap: all visual slots use physical material 0 Concrete. */
	memset(file + material_ids_off, 0, MATERIAL_ID_COUNT);

	/* Surface block. */
	uint8_t *surface = file + surface_off;
	put_u64(surface + 0, mesh_off);
	put_u64(surface + 8, material_ids_off);
	put_u32(surface + 16, MATERIAL_ID_COUNT);
	put_u32(surface + 20, 0);

	/* Static entries: one active globally bounded mesh leaf plus an
	 * inactive filler so the zone takes the static detection path. */
	uint8_t *entry = file + entry_off;
	put_u32(entry + 0, 2);
	put_vec3(entry + 4, 0.0f, 2.0f, 0.0f);
	put_vec3(entry + 16, 84.0f, 5.0f, 84.0f);
	put_identity_iso(entry + 28);
	put_u32(entry + 76, 0x80u);
	put_u64(entry + 80, surface_off);
	put_u32(entry + 88, 1);
	put_u32(entry + 92, 1);
	uint8_t *entry2 = file + entry_off + 0x60;
	put_u32(entry2 + 0, 1);
	put_vec3(entry2 + 4, 0.0f, 2.0f, 0.0f);
	put_vec3(entry2 + 16, 84.0f, 5.0f, 84.0f);
	put_identity_iso(entry2 + 28);
	put_u32(entry2 + 76, 0x0u);
	put_u64(entry2 + 80, surface_off);
	put_u32(entry2 + 88, 2);
	put_u32(entry2 + 92, 0);

	/* Physical material table: low friction loss, no bounce. */
	for (uint32_t i = 0; i < MATERIAL_DATA_COUNT; ++i) {
		uint8_t *material = file + material_data_off + (size_t)i * 8;
		put_f32(material + 0, 1.0f);
		put_f32(material + 4, 0.0f);
	}

	/* Collision pair placeholder, corpus location, water map (all dry). */
	for (uint32_t i = 0; i < 5; ++i)
		put_u32(file + pair_off + i * 4, i == 1 ? 1u : 0u);
	put_identity_iso(file + corpus_iso_off);
	uint8_t *water = file + water_off;
	put_f32(water + 0, 8.0f);
	put_f32(water + 4, 8.0f);
	put_f32(water + 8, 0.0f);
	put_f32(water + 12, 0.0f);
	put_u32(water + 16, 1);
	put_u32(water + 20, 1);
	put_u32(water + 24, 0);
	put_f32(water + 28, 0.0f);
	put_f32(water + 32, 0.0f);
	put_u32(water + 36, 0);
	file[water_cells_off] = 0;

	/* Authenticate payload and derive the generated track hash from it. */
	uint8_t payload_digest[32];
	sha256_buffer(file + SYNTHETIC_HEADER_SIZE,
		total_size - SYNTHETIC_HEADER_SIZE, payload_digest);
	memcpy(track_sha256, payload_digest, 32);

	/* Header. */
	uint8_t *header = file;
	memcpy(header + 0, "TMNFTRK1", 8);
	put_u32(header + 8, 3);
	put_u32(header + 12, 0x12345678u);
	put_u32(header + 16, SYNTHETIC_HEADER_SIZE);
	put_u32(header + 20, 12);
	put_u64(header + 24, (uint64_t)total_size);
	memcpy(header + 32, TMNF_21126_EXE_SHA256, 32);
	memcpy(header + 64, track_sha256, 32);
	for (uint32_t i = 0; i < 12; ++i) {
		uint8_t *dst = header + 96 + (size_t)i * 16;
		put_u64(dst + 0, sections[i].offset);
		put_u32(dst + 8, sections[i].count);
		put_u32(dst + 12, sections[i].stride);
	}
	memcpy(header + 288, payload_digest, 32);
	memset(header + 320, 0, 16);
	return 1;
}

/* ---- synthetic vehicle snapshot ---------------------------------------- */

enum {
	CAR_SIZE = 0x878,
	VEHICLE_STRUCT_SIZE = 0x50,
	TUNING_SIZE = 0x3ac,
	WHEEL_SIZE = 0x2fc,
	DYNA_SIZE = 0x344,
	PARAMS_SIZE = 0x5c,
	STATE_SIZE = 0xb4,
};

enum {
	CURVE_COUNT_ACTIVE = 21,
	CURVE_COUNT_PRIMARY = 2,
	CURVE_COUNT_TOTAL = 23,
	GEARBOX_COUNT = 4,
	GEARBOX_VALUES = 6,
};

static const uint32_t ACTIVE_CURVE_OFFSETS[CURVE_COUNT_ACTIVE] = {
	0x034, 0x068, 0x078, 0x0a0, 0x0ac, 0x0b8, 0x0bc,
	0x1b4, 0x1bc, 0x1e0, 0x218, 0x224, 0x230, 0x250,
	0x25c, 0x260, 0x288, 0x2a4, 0x36c, 0x378, 0x380,
};
static const uint32_t PRIMARY_CURVE_OFFSETS[CURVE_COUNT_PRIMARY] = {
	0x044, 0x048,
};
static const uint32_t GEARBOX_OFFSETS[GEARBOX_COUNT] = {
	0x2c4, 0x2d4, 0x2e0, 0x304,
};

/* Curve data recovered from the stock TMNF StadiumCar tuning archive.
 * Snapshot interpolation mode: 0 = linear, 1 = constant. */
static const float CURVE_ACCEL_POS[9] = {
	-1000.0f, -102.0f, -80.0f, -35.0f, 0.0f, 101.0f, 201.0f, 401.0f, 801.0f
};
static const float CURVE_ACCEL_VAL[9] = {
	1.0f, 2.0f, 6.0f, 12.0f, 16.0f, 11.0f, 7.0f, 5.5f, 1.0f
};
static const float CURVE_LAT_SLOW_POS[5] = {
	0.0f, 50.0f, 100.0f, 200.0f, 400.0f
};
static const float CURVE_LAT_SLOW_VAL[5] = {
	0.0f, 12.0f, 24.0f, 48.0f, 70.0f
};
static const float CURVE_STEER_SLOW_POS[6] = {
	-50.0f, 0.0f, 50.0f, 100.0f, 200.0f, 300.0f
};
static const float CURVE_STEER_SLOW_VAL[6] = {
	1.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f
};
static const float CURVE_STEER_TORQUE_POS[10] = {
	-100.0f, 0.0f, 50.0f, 100.0f, 150.0f,
	200.0f, 300.0f, 400.0f, 500.0f, 600.0f
};
static const float CURVE_STEER_TORQUE_VAL[10] = {
	7.0f, 16.0f, 10.4f, 8.5f, 6.8f,
	5.5f, 4.25f, 4.0f, 3.75f, 3.75f
};
static const float CURVE_SIDE_FRICTION_POS[6] = {
	0.0f, 100.0f, 200.0f, 300.0f, 400.0f, 500.0f
};
static const float CURVE_SIDE_FRICTION_VAL[6] = {
	80.0f, 80.0f, 75.0f, 67.0f, 60.0f, 55.0f
};
static const float CURVE_ROLLOVER_LATERAL_POS[1] = { 0.0f };
static const float CURVE_ROLLOVER_LATERAL_VAL[1] = { 0.0f };
static const float CURVE_ROLLOVER_ANGLE_POS[4] = {
	0.0f, 0.4f, 0.8f, 1.0f
};
static const float CURVE_ROLLOVER_ANGLE_VAL[4] = {
	0.0f, 0.4f, 0.8f, 1.0f
};
static const float CURVE_M4_RADIUS_POS[2] = { 0.0f, 100.0f };
static const float CURVE_M4_RADIUS_VAL[2] = { 10.0f, 20.0f };
static const float CURVE_M4_FRICTION_POS[1] = { 0.0f };
static const float CURVE_M4_FRICTION_VAL[1] = { 40.0f };
static const float CURVE_SLIPPING_POS[1] = { 0.0f };
static const float CURVE_SLIPPING_VAL[1] = { 10.0f };
static const float CURVE_WATER_FRICTION_POS[3] = { 0.0f, 2.0f, 50.0f };
static const float CURVE_WATER_FRICTION_VAL[3] = { 0.0f, 0.2f, 1.0f };
static const float CURVE_DAMPER_MOD_POS[4] = {
	0.0f, 0.6f, 0.975f, 1.0f
};
static const float CURVE_DAMPER_MOD_VAL[4] = {
	0.1f, 0.3f, 1.0f, 1.0f
};
static const float CURVE_REAR_ACCEL_POS[4] = {
	-150.0f, -100.0f, -50.0f, 0.0f
};
static const float CURVE_REAR_ACCEL_VAL[4] = {
	0.1f, 1.5f, 8.0f, 30.0f
};
static const float CURVE_ROLLOVER_RATIO_POS[5] = {
	0.0f, 1.0f, 10.0f, 20.0f, 30.0f
};
static const float CURVE_ROLLOVER_RATIO_VAL[5] = {
	0.0f, 0.8f, 1.0f, 1.0f, 1.0f
};
static const float CURVE_BURNOUT_RADIUS_POS[3] = { 0.0f, 5.0f, 10.0f };
static const float CURVE_BURNOUT_RADIUS_VAL[3] = { 1.0f, 2.0f, 3.0f };
static const float CURVE_BURNOUT_LATERAL_POS[3] = { 0.0f, 1.0f, 10.0f };
static const float CURVE_BURNOUT_LATERAL_VAL[3] = { 0.0f, 30.0f, 30.0f };
static const float CURVE_DONUT_ROLLOVER_POS[3] = { 0.0f, 10.0f, 20.0f };
static const float CURVE_DONUT_ROLLOVER_VAL[3] = { 0.0f, 5.0f, 6.0f };
static const float CURVE_BURNOUT_ROLLOVER_POS[3] = { 0.0f, 10.0f, 50.0f };
static const float CURVE_BURNOUT_ROLLOVER_VAL[3] = {
	1.5f, 1.2f, 0.2f
};
static const float CURVE_AIR_Z_POS[1] = { 0.0f };
static const float CURVE_AIR_Z_VAL[1] = { 1.0f };
static const float CURVE_STEER_ANGLE_POS[2] = { 0.0f, 100.0f };
static const float CURVE_STEER_ANGLE_VAL[2] = { 30.0f, 10.0f };
static const float CURVE_SURFACE_FEEDBACK_POS[2] = { 0.0f, 20.0f };
static const float CURVE_SURFACE_FEEDBACK_VAL[2] = { 0.0f, 1.0f };
static const float CURVE_ZERO_3[3] = { 0.0f, 0.0f, 0.0f };
static const float CURVE_PRIMARY_POS[3] = { 0.0f, 100.0f, 200.0f };

typedef struct {
	uint32_t owner_kind;
	uint32_t owner_key;
	uint32_t field_offset;
	uint32_t object_id;
	uint32_t positions_id;
	uint32_t values_id;
	uint32_t count;
	int32_t interpolation;
	const float *positions;
	const float *values;
} CurveSpec;

typedef struct {
	CurveSpec spec;
	uint32_t positions_offset;
	uint32_t values_offset;
} BuiltCurve;

static int append_curve_data(
	Buffer *blob, const float *data, uint32_t count, uint32_t *offset)
{
	if (!buffer_align(blob, 4))
		return 0;
	*offset = (uint32_t)blob->size;
	return buffer_append(blob, data, (size_t)count * sizeof(float));
}

static void setup_state(
	uint8_t *state, float spawn_y, float spawn_z,
	float inv_ix, float inv_iy, float inv_iz)
{
	memset(state, 0, STATE_SIZE);
	/* quat (x, y, z, w) = identity */
	put_f32(state + 0, 0.0f);
	put_f32(state + 4, 0.0f);
	put_f32(state + 8, 0.0f);
	put_f32(state + 12, 1.0f);
	/* rot identity */
	put_f32(state + 0x10, 1.0f);
	put_f32(state + 0x14, 0.0f);
	put_f32(state + 0x18, 0.0f);
	put_f32(state + 0x1c, 0.0f);
	put_f32(state + 0x20, 1.0f);
	put_f32(state + 0x24, 0.0f);
	put_f32(state + 0x28, 0.0f);
	put_f32(state + 0x2c, 0.0f);
	put_f32(state + 0x30, 1.0f);
	/* position */
	put_f32(state + 0x34, 0.0f);
	put_f32(state + 0x38, spawn_y);
	put_f32(state + 0x3c, spawn_z);
	/* invInertiaWorld diagonal */
	put_f32(state + 0x7c, inv_ix);
	put_f32(state + 0x80, 0.0f);
	put_f32(state + 0x84, 0.0f);
	put_f32(state + 0x88, 0.0f);
	put_f32(state + 0x8c, inv_iy);
	put_f32(state + 0x90, 0.0f);
	put_f32(state + 0x94, 0.0f);
	put_f32(state + 0x98, 0.0f);
	put_f32(state + 0x9c, inv_iz);
}

typedef struct {
	float translation[3];
	float radii[3];
	float rotation[9];
} CollisionShape;

/* Stock StadiumCar collision shapes (solid collisionShapes[0..7]).
 * Entries 0..3 are body ellipsoids; 4..7 are the four wheel ellipsoids in
 * the same order as the wheel blocks (front +x, front -x, rear +x, rear -x). */
static const CollisionShape STADIUM_BODY_SHAPES[4] = {
	{
		{ 0.0f, 0.471253008f, 0.219106004f },
		{ 0.439117998f, 0.361999989f, 1.901528f },
		{ 1.0f, 0.0f, 0.0f,
		  0.0f, 0.998223007f, -0.0595859997f,
		  0.0f, 0.0595859997f, 0.998223007f },
	},
	{
		{ 0.0f, 0.448781997f, -0.20792f },
		{ 0.968297005f, 0.362740993f, 1.68227601f },
		{ 1.0f, 0.0f, 0.0f,
		  0.0f, 0.998953998f, -0.0457159989f,
		  0.0f, 0.0457159989f, 0.998953998f },
	},
	{
		{ 0.0f, 0.652812004f, -0.897629976f },
		{ 1.02092195f, 0.515218019f, 1.03800702f },
		{ 1.0f, 0.0f, 0.0f,
		  0.0f, 0.998899996f, -0.0468880013f,
		  0.0f, 0.0468880013f, 0.998899996f },
	},
	{
		{ -0.015532f, 0.363252014f, 1.75356996f },
		{ 0.384840995f, 0.905323029f, 0.283418f },
		{ 0.0f, -1.0f, 0.0f,
		  0.0f, 0.0f, -1.0f,
		  1.0f, 0.0f, 0.0f },
	},
};

static const CollisionShape STADIUM_WHEEL_SHAPES[4] = {
	{
		{ 0.863012016f, 0.352499992f, 1.78208899f },
		{ 0.181999996f, 0.363999993f, 0.363999993f },
		{ 1.0f, 0.0f, 0.0f, 0.0f, 1.0f, 0.0f, 0.0f, 0.0f, 1.0f },
	},
	{
		{ -0.862990022f, 0.352499992f, 1.78208899f },
		{ 0.181999996f, 0.363999993f, 0.363999993f },
		{ 1.0f, 0.0f, 0.0f, 0.0f, 1.0f, 0.0f, 0.0f, 0.0f, 1.0f },
	},
	{
		{ 0.885002017f, 0.352503985f, -1.20550203f },
		{ 0.181999996f, 0.363999993f, 0.363999993f },
		{ 1.0f, 0.0f, 0.0f, 0.0f, 1.0f, 0.0f, 0.0f, 0.0f, 1.0f },
	},
	{
		{ -0.884999990f, 0.352503985f, -1.20550203f },
		{ 0.181999996f, 0.363999993f, 0.363999993f },
		{ 1.0f, 0.0f, 0.0f, 0.0f, 1.0f, 0.0f, 0.0f, 0.0f, 1.0f },
	},
};

#define STADIUM_WHEEL_RADIUS 0.363999993f
#define STADIUM_REST_ABSORB 0.2f
#define STADIUM_WHEEL_SOURCE_Y 0.3525f
#define STADIUM_WHEELBASE 2.98759102f
#define STADIUM_COM_X 0.00000101327896f
#define STADIUM_COM_Y 0.438501984f
#define STADIUM_COM_Z 0.288293481f

static void put_rotated_iso(
	uint8_t *p, const float m[9], float x, float y, float z)
{
	memset(p, 0, 48);
	for (uint32_t i = 0; i < 9; ++i)
		put_f32(p + i * 4, m[i]);
	put_f32(p + 36, x);
	put_f32(p + 40, y);
	put_f32(p + 44, z);
}

static void shape_aabb_half_extents(
	const CollisionShape *shape, float out[3])
{
	for (uint32_t row = 0; row < 3; ++row) {
		out[row] =
			fabsf(shape->rotation[row * 3 + 0]) * shape->radii[0] +
			fabsf(shape->rotation[row * 3 + 1]) * shape->radii[1] +
			fabsf(shape->rotation[row * 3 + 2]) * shape->radii[2];
	}
}

static void build_wheel_block(uint8_t *wheel, uint32_t index)
{
	const CollisionShape *shape = &STADIUM_WHEEL_SHAPES[index];
	const float x = shape->translation[0];
	const float y = shape->translation[1];
	const float z = shape->translation[2];

	memset(wheel, 0, WHEEL_SIZE);
	put_i32(wheel + 0x000, 1);
	put_i32(wheel + 0x004, index < 2 ? 1 : 0);
	put_f32(wheel + 0x008, STADIUM_WHEEL_RADIUS);
	put_translated_iso(wheel + 0x010, x, y, z);
	put_translated_iso(wheel + 0x040, x, y - STADIUM_REST_ABSORB, z);
	put_vec3(wheel + 0x0a8, x, y, z);
	/* real_time at 0x0b4, contact distance at 0x160, history at 0x16c:
	 * all zero is the rest state before the first respawn reset. */
}

static int build_vehicle_blob(
	Buffer *out, const uint8_t track_sha256[32])
{
	const SyntheticTrackLayout *track_layout = SyntheticAssets_GetTrackLayout();
	const float spawn_y = track_layout->spawn_y;
	const float spawn_z = track_layout->spawn_z;
	const float inv_ix = 0.48f;
	const float inv_iy = 0.48f;
	const float inv_iz = 1.2f;

	memset(out, 0, sizeof(*out));
	if (!buffer_append_zero(out, 320))
		return 0;

	/* car */
	uint32_t car_off = (uint32_t)out->size;
	if (!buffer_append_zero(out, CAR_SIZE))
		return 0;
	uint8_t *car = out->data + car_off;
	put_f32(car + 0x050, 0.0f);
	put_f32(car + 0x054, 0.0f);
	put_f32(car + 0x058, 0.0f);
	put_f32(car + 0x05c, 0.0f);
	/* body box / pivot placeholders */
	put_vec3(car + 0x1dc, 0.0f, 0.0f, 0.0f);
	put_vec3(car + 0x1e8, 0.0f, 0.0f, 0.0f);
	/* springs */
	for (uint32_t i = 0; i < 2; ++i) {
		uint32_t off = 0x214 + i * 0x14;
		put_f32(car + off + 0, 10.0f);
		put_f32(car + off + 4, 10.0f);
		put_f32(car + off + 8, 0.0f);
		put_f32(car + off + 12, 0.0f);
		put_f32(car + off + 16, 0.0f);
	}
	put_f32(car + 0x23c, 0.0f);
	put_f32(car + 0x240, 0.0f);
	put_f32(car + 0x244, 1.0e6f);
	put_f32(car + 0x24c, 1000.0f);
	put_f32(car + 0x250, 1.0e5f);
	put_f32(car + 0x2e0, 277.777771f);
	put_i32(car + 0x2e4, 0);
	put_u32(car + 0x2ec, 4);
	put_u32(car + 0x2f4, 0x7u);
	/* engine block at 0x59c */
	put_f32(car + 0x59c + 0x00, 11000.0f);
	put_f32(car + 0x59c + 0x14, 0.0f);
	put_f32(car + 0x59c + 0x18, 0.0f);
	put_f32(car + 0x59c + 0x1c, 0.0f);
	put_f32(car + 0x59c + 0x20, 1.0f);
	put_f32(car + 0x59c + 0x24, 0.0f);
	put_i32(car + 0x59c + 0x28, 0);
	put_i32(car + 0x59c + 0x2c, 1);
	put_f32(car + 0x5a8, 1.0f);
	put_f32(car + 0x5ac, 1.0f);
	put_i32(car + 0x5c4, 0);
	put_f32(car + 0x5cc, 10.0f);
	put_i32(car + 0x5d0, 0);
	put_i32(car + 0x5d4, 0);
	put_i32(car + 0x5d8, 0);
	put_i32(car + 0x5dc, 0);
	put_u32(car + 0x5e0, UINT32_MAX);
	put_i32(car + 0x5e4, 0);
	put_u32(car + 0x610, 0);
	put_f32(car + 0x624, 0.0f);
	put_u32(car + 0x650, 0);
	put_identity_iso(car + 0x6a4);
	put_vec3(car + 0x6d4, 0.0f, 0.0f, 0.0f);
	put_u32(car + 0x6f4, UINT32_MAX);
	put_u32(car + 0x6f8, UINT32_MAX);
	put_vec3(car + 0x70c, 0.0f, 0.0f, 0.0f);
	put_i32(car + 0x73c, 0);
	put_i32(car + 0x744, 0);
	put_i32(car + 0x748, 0);
	put_i32(car + 0x74c, 0);
	put_vec3(car + 0x818, 0.0f, 0.0f, 0.0f);
	put_vec3(car + 0x824, 0.0f, 0.0f, 0.0f);
	put_f32(car + 0x840, STADIUM_WHEELBASE);

	/* vehicle struct */
	uint32_t vehicle_struct_off = (uint32_t)out->size;
	if (!buffer_append_zero(out, VEHICLE_STRUCT_SIZE))
		return 0;
	uint8_t *vehicle_struct = out->data + vehicle_struct_off;
	put_u32(vehicle_struct + 0x044, 0x11110001u);
	put_u32(vehicle_struct + 0x048, 0x11110002u);

	/* tuning descriptor (one tuning key) */
	if (!buffer_align(out, 4))
		return 0;
	uint32_t tuning_desc_off = (uint32_t)out->size;
	if (!buffer_append_zero(out, 16))
		return 0;

	/* active tuning raw block */
	uint32_t tuning_off = (uint32_t)out->size;
	if (!buffer_append_zero(out, TUNING_SIZE))
		return 0;
	uint8_t *tuning = out->data + tuning_off;

	/* Pointer-like fields for all active curves must be nonzero. */
	for (uint32_t i = 0; i < CURVE_COUNT_ACTIVE; ++i)
		put_u32(tuning + ACTIVE_CURVE_OFFSETS[i], 0x22220000u + i);

	/* Stock TMNF StadiumCar tuning scalars. */
	put_f32(tuning + 0x028, 1.0e9f);
	put_f32(tuning + 0x02c, 277.777802f);
	put_f32(tuning + 0x030, 138.611115f);
	put_f32(tuning + 0x040, 1.0f);
	put_f32(tuning + 0x044, 1.75f);
	put_f32(tuning + 0x048, 60.0f);
	put_f32(tuning + 0x04c, 30.0f);
	put_f32(tuning + 0x058, 1.0f);
	put_f32(tuning + 0x05c, 0.3f);
	put_f32(tuning + 0x060, 10.0f);
	put_f32(tuning + 0x064, 0.0f);
	put_f32(tuning + 0x06c, 2.0f);
	put_f32(tuning + 0x070, 0.85f);
	put_f32(tuning + 0x074, 30.0f);
	put_f32(tuning + 0x07c, 0.5f);
	put_i32(tuning + 0x080, 0);
	put_u32(tuning + 0x084, 0);
	put_f32(tuning + 0x094, 20.0f);
	put_f32(tuning + 0x098, 0.08f);
	put_f32(tuning + 0x09c, 1.0f);
	put_f32(tuning + 0x0a4, 40.0f);
	put_f32(tuning + 0x0b0, 0.35f);
	put_f32(tuning + 0x0b4, 0.018f);
	put_f32(tuning + 0x0d4, 0.3f);
	put_f32(tuning + 0x0d8, 0.7f);
	put_f32(tuning + 0x0dc, 0.4f);
	put_f32(tuning + 0x0e0, 0.7f);
	put_f32(tuning + 0x0e4, 1.0f);
	put_f32(tuning + 0x0e8, 1.0f);
	put_f32(tuning + 0x0ec, 0.55f);
	put_f32(tuning + 0x0f0, 5.0f);
	put_f32(tuning + 0x0f4, 20.0f);
	put_u32(tuning + 0x0f8, 250);
	put_u32(tuning + 0x0fc, 100);
	put_f32(tuning + 0x104, 10.0f);
	put_f32(tuning + 0x108, 1.0f);
	put_f32(tuning + 0x114, 40.0f);
	put_f32(tuning + 0x118, 1.0f);
	put_f32(tuning + 0x11c, 0.0f);
	put_f32(tuning + 0x120, 0.7f);
	put_f32(tuning + 0x124, 0.2f);
	put_f32(tuning + 0x128, 0.2f);
	put_f32(tuning + 0x14c, 100.0f);
	put_f32(tuning + 0x150, 10000.0f);
	put_f32(tuning + 0x154, 0.03f);
	put_f32(tuning + 0x158, 0.4f);
	put_f32(tuning + 0x15c, 0.2f);
	put_f32(tuning + 0x160, 3.0f);
	put_f32(tuning + 0x164, 2.5f);
	put_f32(tuning + 0x170, 0.3f);
	put_f32(tuning + 0x174, 0.2f);
	put_f32(tuning + 0x178, 0.2f);
	put_f32(tuning + 0x17c, 0.2f);
	put_f32(tuning + 0x184, 0.2f);
	put_f32(tuning + 0x18c, 0.2f);
	put_f32(tuning + 0x194, 5.0f);
	put_f32(tuning + 0x1a8, 0.0f);
	put_f32(tuning + 0x1ac, 0.0f);
	put_f32(tuning + 0x1c0, 1.0f);
	put_f32(tuning + 0x1e4, 1.0f);
	put_u32(tuning + 0x1e8, 500);
	put_f32(tuning + 0x200, 1.0f);
	put_f32(tuning + 0x204, 1.0f);
	put_f32(tuning + 0x208, 55.555557f);
	put_f32(tuning + 0x20c, 50.0f);
	put_f32(tuning + 0x21c, 0.1f);
	put_f32(tuning + 0x220, 0.2f);
	put_f32(tuning + 0x228, 5.0f);
	put_f32(tuning + 0x22c, 200.0f);
	put_f32(tuning + 0x234, 0.01f);
	put_f32(tuning + 0x238, 0.05f);
	put_f32(tuning + 0x23c, 0.05f);
	put_f32(tuning + 0x240, 0.8f);
	put_f32(tuning + 0x244, 0.9f);
	put_f32(tuning + 0x248, 100.0f);
	put_f32(tuning + 0x24c, 50.0f);
	put_f32(tuning + 0x254, 20.833334f);
	put_f32(tuning + 0x258, 3.0f);
	put_f32(tuning + 0x264, 2.0f);
	put_f32(tuning + 0x268, 6.0f);
	put_f32(tuning + 0x26c, 2.0f);
	put_f32(tuning + 0x270, 1.0f);
	put_f32(tuning + 0x274, 0.5f);
	put_f32(tuning + 0x278, 1.0f);
	put_f32(tuning + 0x27c, 0.2f);
	put_f32(tuning + 0x280, 20.0f);
	put_f32(tuning + 0x284, 20.833334f);
	put_f32(tuning + 0x28c, 0.35f);
	put_f32(tuning + 0x290, 1.7453f);
	put_f32(tuning + 0x294, 0.785f);
	put_u32(tuning + 0x298, 500);
	put_f32(tuning + 0x29c, 0.5f);
	put_f32(tuning + 0x2a0, 0.01f);
	put_u32(tuning + 0x2a8, 150);
	put_f32(tuning + 0x2ac, 1.0f);
	put_f32(tuning + 0x2b8, 0.0f);
	put_f32(tuning + 0x2bc, 150.0f);

	/* Gearbox raw count/data pointer pairs. */
	for (uint32_t i = 0; i < GEARBOX_COUNT; ++i) {
		put_u32(tuning + GEARBOX_OFFSETS[i], GEARBOX_VALUES);
		put_u32(tuning + GEARBOX_OFFSETS[i] + 4, 0x33330000u + i);
	}

	put_f32(tuning + 0x2ec, 6000.0f);
	put_f32(tuning + 0x2f0, 6000.0f);
	put_f32(tuning + 0x2f4, 3000.0f);
	put_f32(tuning + 0x31c, 17000.0f);
	put_f32(tuning + 0x320, 11500.0f);
	put_f32(tuning + 0x324, 10000.0f);
	put_f32(tuning + 0x328, 4000.0f);
	put_f32(tuning + 0x32c, 0.0f);
	put_f32(tuning + 0x330, 1000.0f);
	put_f32(tuning + 0x334, -1000.0f);
	put_f32(tuning + 0x338, 0.0f);
	put_f32(tuning + 0x33c, 0.0f);
	put_f32(tuning + 0x340, 1.0f);
	put_f32(tuning + 0x344, 1.0f);
	put_f32(tuning + 0x348, 1.0f);
	put_i32(tuning + 0x350, 2);
	put_i32(tuning + 0x354, 5);
	put_u32(tuning + 0x364, 30000);
	put_f32(tuning + 0x368, 3.14159274f);
	put_f32(tuning + 0x384, -0.3f);
	put_f32(tuning + 0x398, 1.0e9f);
	put_f32(tuning + 0x39c, 1.0e9f);
	put_f32(tuning + 0x3a0, 1.0e9f);

	/* wheels */
	uint32_t wheels_off = (uint32_t)out->size;
	if (!buffer_append_zero(out, 4 * WHEEL_SIZE))
		return 0;
	uint8_t *wheels = out->data + wheels_off;
	for (uint32_t i = 0; i < 4; ++i) {
		build_wheel_block(wheels + (size_t)i * WHEEL_SIZE, i);
	}

	/* dyna */
	uint32_t dyna_off = (uint32_t)out->size;
	if (!buffer_append_zero(out, DYNA_SIZE))
		return 0;
	uint8_t *dyna = out->data + dyna_off;
	setup_state(dyna + 0x274, spawn_y, spawn_z, inv_ix, inv_iy, inv_iz);
	put_i32(dyna + 0x0c0, 1);
	put_f32(dyna + 0x0c4, 8.0f);
	put_u32(dyna + 0x338, 256);
	put_i32(dyna + 0x33c, 1);
	put_i32(dyna + 0x340, 1);

	/* params */
	uint32_t params_off = (uint32_t)out->size;
	if (!buffer_append_zero(out, PARAMS_SIZE))
		return 0;
	uint8_t *params = out->data + params_off;
	put_f32(params + 0x00, 1.0f);
	put_f32(params + 0x04, inv_ix);
	put_f32(params + 0x08, 0.0f);
	put_f32(params + 0x0c, 0.0f);
	put_f32(params + 0x10, 0.0f);
	put_f32(params + 0x14, inv_iy);
	put_f32(params + 0x18, 0.0f);
	put_f32(params + 0x1c, 0.0f);
	put_f32(params + 0x20, 0.0f);
	put_f32(params + 0x24, inv_iz);
	put_f32(params + 0x28, 0.0f);
	put_f32(params + 0x2c, 0.0f);
	put_f32(params + 0x30, 0.3f);
	put_f32(params + 0x34, 3.0f);
	put_vec3(params + 0x38, STADIUM_COM_X, STADIUM_COM_Y, STADIUM_COM_Z);

	/* state */
	uint32_t state_off = (uint32_t)out->size;
	if (!buffer_append_zero(out, STATE_SIZE))
		return 0;
	setup_state(out->data + state_off, spawn_y, spawn_z,
		inv_ix, inv_iy, inv_iz);

	/* curve descriptors (filled after data is appended) */
	if (!buffer_align(out, 4))
		return 0;
	uint32_t curve_desc_off = (uint32_t)out->size;
	if (!buffer_append_zero(out, CURVE_COUNT_TOTAL * 40))
		return 0;

	/* gearbox descriptors (filled later) */
	uint32_t gearbox_desc_off = (uint32_t)out->size;
	if (!buffer_append_zero(out, GEARBOX_COUNT * 24))
		return 0;

	/* ground IDs and ground materials */
	uint32_t ground_ids_off = (uint32_t)out->size;
	if (!buffer_append_zero(out, 31 * 4))
		return 0;
	for (uint32_t i = 0; i < 31; ++i)
		put_u32(out->data + ground_ids_off + i * 4, 0);
	uint32_t ground_materials_off = (uint32_t)out->size;
	if (!buffer_append_zero(out, 40))
		return 0;
	uint8_t *material = out->data + ground_materials_off;
	put_u32(material + 0, 0x44440001u);
	put_f32(material + 4, 1.0f);
	put_f32(material + 8, 1.0f);
	put_f32(material + 12, 1.0f);
	put_f32(material + 16, 1.0f);
	put_u32(material + 20, 0);
	for (uint32_t off = 24; off < 40; off += 4)
		put_f32(material + off, 0.0f);

	/* model iso and body reference */
	uint32_t model_iso_off = (uint32_t)out->size;
	if (!buffer_append_zero(out, 48))
		return 0;
	put_identity_iso(out->data + model_iso_off);
	uint32_t body_reference_off = (uint32_t)out->size;
	if (!buffer_append_zero(out, 12))
		return 0;
	put_vec3(out->data + body_reference_off,
		STADIUM_COM_X, STADIUM_COM_Y, STADIUM_COM_Z);

	/* collision root and eight children */
	uint32_t collision_root_off = (uint32_t)out->size;
	if (!buffer_append_zero(out, 132))
		return 0;
	uint32_t collision_children_off = (uint32_t)out->size;
	if (!buffer_append_zero(out, 8 * 132))
		return 0;
	uint32_t collision_materials_off = (uint32_t)out->size;
	if (!buffer_append_zero(out, 8))
		return 0;

	/* Root node. */
	{
		uint8_t *root = out->data + collision_root_off;
		put_u32(root + 0, 9000);
		put_u32(root + 4, 0x80u);
		put_u32(root + 8, 0);
		put_u32(root + 12, 0);
		put_u32(root + 16, 2);
		put_u32(root + 20, UINT32_MAX);
		put_u32(root + 24, 0);
		put_u32(root + 28, 0);
		put_u16(root + 32, 0);
		root[34] = 0;
		root[35] = 0;
		put_vec3(root + 36, 0.0f, 0.5f, 0.1f);
		put_vec3(root + 48, 1.1f, 1.0f, 2.2f);
		put_identity_iso(root + 60);
	}

	for (uint32_t i = 0; i < 8; ++i) {
		uint8_t *child = out->data + collision_children_off + i * 132;
		int is_wheel = i < 4;
		const CollisionShape *shape = is_wheel ?
			&STADIUM_WHEEL_SHAPES[i] : &STADIUM_BODY_SHAPES[i - 4];
		put_u32(child + 0, 9100 + i);
		put_u32(child + 4, 0x84u);
		put_u32(child + 8, 9200 + i);
		put_u32(child + 12, 9300 + i);
		put_u32(child + 16, is_wheel ? 1u : 0u);
		put_u32(child + 20, is_wheel ? i : UINT32_MAX);
		put_u32(child + 24, i); /* running collision material index */
		put_u32(child + 28, 1);
		put_u16(child + 32, 0);
		child[34] = 1u; /* GM_SURF_ELLIPSOID */
		child[35] = 0;
		float cx = shape->translation[0];
		float cy = shape->translation[1];
		float cz = shape->translation[2];
		if (is_wheel)
			cy -= STADIUM_REST_ABSORB;
		float aabb[3];
		shape_aabb_half_extents(shape, aabb);
		put_vec3(child + 36, cx, cy, cz);
		put_vec3(child + 48, aabb[0], aabb[1], aabb[2]);
		put_rotated_iso(child + 60, shape->rotation, cx, cy, cz);
		put_f32(child + 108, shape->radii[0]);
		put_f32(child + 112, shape->radii[1]);
		put_f32(child + 116, shape->radii[2]);
		out->data[collision_materials_off + i] = is_wheel ? 9u : 0u;
	}

	/* Curve data and descriptors. */
	BuiltCurve curves[CURVE_COUNT_TOTAL];
	memset(curves, 0, sizeof(curves));
	uint32_t curve_cursor = 0;

#define ADD_CURVE(kind, key, field, a_positions, a_values, a_count, interp) do { \
	CurveSpec spec_; \
	spec_.owner_kind = (kind); \
	spec_.owner_key = (key); \
	spec_.field_offset = (field); \
	spec_.object_id = 0x50000000u + curve_cursor; \
	spec_.positions_id = 0x51000000u + curve_cursor; \
	spec_.values_id = 0x52000000u + curve_cursor; \
	spec_.count = (a_count); \
	spec_.interpolation = (interp); \
	spec_.positions = (a_positions); \
	spec_.values = (a_values); \
	curves[curve_cursor].spec = spec_; \
	curve_cursor++; \
} while (0)

	/* Primary curves. */
	ADD_CURVE(0, 0, PRIMARY_CURVE_OFFSETS[0], CURVE_PRIMARY_POS,
		CURVE_ZERO_3, 3, 0);
	ADD_CURVE(0, 0, PRIMARY_CURVE_OFFSETS[1], CURVE_PRIMARY_POS,
		CURVE_ZERO_3, 3, 0);
	/* 21 active curves in world.c order. */
	ADD_CURVE(1, 0, ACTIVE_CURVE_OFFSETS[0], CURVE_ACCEL_POS,
		CURVE_ACCEL_VAL, 9, 1);
	ADD_CURVE(1, 0, ACTIVE_CURVE_OFFSETS[1], CURVE_LAT_SLOW_POS,
		CURVE_LAT_SLOW_VAL, 5, 1);
	ADD_CURVE(1, 0, ACTIVE_CURVE_OFFSETS[2], CURVE_STEER_SLOW_POS,
		CURVE_STEER_SLOW_VAL, 6, 1);
	ADD_CURVE(1, 0, ACTIVE_CURVE_OFFSETS[3], CURVE_STEER_TORQUE_POS,
		CURVE_STEER_TORQUE_VAL, 10, 0);
	ADD_CURVE(1, 0, ACTIVE_CURVE_OFFSETS[4], CURVE_SIDE_FRICTION_POS,
		CURVE_SIDE_FRICTION_VAL, 6, 0);
	ADD_CURVE(1, 0, ACTIVE_CURVE_OFFSETS[5], CURVE_ROLLOVER_LATERAL_POS,
		CURVE_ROLLOVER_LATERAL_VAL, 1, 0);
	ADD_CURVE(1, 0, ACTIVE_CURVE_OFFSETS[6], CURVE_ROLLOVER_ANGLE_POS,
		CURVE_ROLLOVER_ANGLE_VAL, 4, 0);
	ADD_CURVE(1, 0, ACTIVE_CURVE_OFFSETS[7], CURVE_M4_RADIUS_POS,
		CURVE_M4_RADIUS_VAL, 2, 0);
	ADD_CURVE(1, 0, ACTIVE_CURVE_OFFSETS[8], CURVE_M4_FRICTION_POS,
		CURVE_M4_FRICTION_VAL, 1, 0);
	ADD_CURVE(1, 0, ACTIVE_CURVE_OFFSETS[9], CURVE_SLIPPING_POS,
		CURVE_SLIPPING_VAL, 1, 0);
	ADD_CURVE(1, 0, ACTIVE_CURVE_OFFSETS[10], CURVE_WATER_FRICTION_POS,
		CURVE_WATER_FRICTION_VAL, 3, 0);
	ADD_CURVE(1, 0, ACTIVE_CURVE_OFFSETS[11], CURVE_DAMPER_MOD_POS,
		CURVE_DAMPER_MOD_VAL, 4, 0);
	ADD_CURVE(1, 0, ACTIVE_CURVE_OFFSETS[12], CURVE_REAR_ACCEL_POS,
		CURVE_REAR_ACCEL_VAL, 4, 0);
	ADD_CURVE(1, 0, ACTIVE_CURVE_OFFSETS[13], CURVE_ROLLOVER_RATIO_POS,
		CURVE_ROLLOVER_RATIO_VAL, 5, 0);
	ADD_CURVE(1, 0, ACTIVE_CURVE_OFFSETS[14], CURVE_BURNOUT_RADIUS_POS,
		CURVE_BURNOUT_RADIUS_VAL, 3, 0);
	ADD_CURVE(1, 0, ACTIVE_CURVE_OFFSETS[15], CURVE_BURNOUT_LATERAL_POS,
		CURVE_BURNOUT_LATERAL_VAL, 3, 0);
	ADD_CURVE(1, 0, ACTIVE_CURVE_OFFSETS[16], CURVE_DONUT_ROLLOVER_POS,
		CURVE_DONUT_ROLLOVER_VAL, 3, 0);
	ADD_CURVE(1, 0, ACTIVE_CURVE_OFFSETS[17], CURVE_BURNOUT_ROLLOVER_POS,
		CURVE_BURNOUT_ROLLOVER_VAL, 3, 0);
	ADD_CURVE(1, 0, ACTIVE_CURVE_OFFSETS[18], CURVE_AIR_Z_POS,
		CURVE_AIR_Z_VAL, 1, 0);
	ADD_CURVE(1, 0, ACTIVE_CURVE_OFFSETS[19], CURVE_STEER_ANGLE_POS,
		CURVE_STEER_ANGLE_VAL, 2, 0);
	ADD_CURVE(1, 0, ACTIVE_CURVE_OFFSETS[20], CURVE_SURFACE_FEEDBACK_POS,
		CURVE_SURFACE_FEEDBACK_VAL, 2, 0);
#undef ADD_CURVE

	uint32_t curve_data_offset = (uint32_t)out->size;
	for (uint32_t i = 0; i < curve_cursor; ++i) {
		CurveSpec *spec = &curves[i].spec;
		uint32_t pos_off, val_off;
		if (!append_curve_data(out, spec->positions, spec->count, &pos_off))
			return 0;
		if (!append_curve_data(out, spec->values, spec->count, &val_off))
			return 0;
		curves[i].positions_offset = pos_off;
		curves[i].values_offset = val_off;
		uint8_t *desc = out->data + curve_desc_off + (size_t)i * 40;
		put_u32(desc + 0, spec->owner_kind);
		put_u32(desc + 4, spec->owner_key);
		put_u32(desc + 8, spec->field_offset);
		put_u32(desc + 12, spec->object_id);
		put_u32(desc + 16, spec->positions_id);
		put_u32(desc + 20, spec->values_id);
		put_u32(desc + 24, spec->count);
		put_i32(desc + 28, spec->interpolation);
		put_u32(desc + 32, pos_off);
		put_u32(desc + 36, val_off);
	}

	/* Gearbox data and descriptors. */
	static const float GEAR_RATIOS[GEARBOX_VALUES] = {
		400.0f, 370.0f, 220.0f, 160.0f, 110.0f, 85.0f
	};
	static const float GEAR_UPSHIFT[GEARBOX_VALUES] = {
		0.0f, 0.95f, 0.90f, 0.95f, 0.95f, 1.0f
	};
	static const float GEAR_DOWNSHIFT[GEARBOX_VALUES] = {
		0.0f, 0.0f, 0.5f, 0.57f, 0.55f, 0.60f
	};
	static const float GEAR_AUX[GEARBOX_VALUES] = {
		0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f
	};
	const float *gearbox_values[GEARBOX_COUNT] = {
		GEAR_RATIOS, GEAR_UPSHIFT, GEAR_DOWNSHIFT, GEAR_AUX
	};
	uint32_t gearbox_data_offset = (uint32_t)out->size;
	for (uint32_t i = 0; i < GEARBOX_COUNT; ++i) {
		if (!buffer_align(out, 4))
			return 0;
		uint32_t data_off = (uint32_t)out->size;
		if (!buffer_append(out, gearbox_values[i],
				GEARBOX_VALUES * sizeof(float)))
			return 0;
		uint8_t *desc = out->data + gearbox_desc_off + (size_t)i * 24;
		put_u32(desc + 0, 0);
		put_u32(desc + 4, GEARBOX_OFFSETS[i]);
		put_u32(desc + 8, 0x60000000u + i);
		put_u32(desc + 12, 0x61000000u + i);
		put_u32(desc + 16, GEARBOX_VALUES);
		put_u32(desc + 20, data_off);
	}

	/* Tuning descriptor(s). */
	{
		uint8_t *desc = out->data + tuning_desc_off;
		put_u32(desc + 0, 0);
		put_u32(desc + 4, 0x70000001u);
		put_u32(desc + 8, tuning_off);
		put_u32(desc + 12, TUNING_SIZE);
	}

	/* Header. */
	uint8_t *header = out->data;
	memcpy(header + 0, "TMNFM6G1", 8);
	put_u32(header + 8 + 0 * 4, 4); /* version */
	put_u32(header + 8 + 1 * 4, (uint32_t)out->size); /* total_size */
	put_u32(header + 8 + 2 * 4, 320); /* header_size */
	put_u32(header + 8 + 3 * 4, 0); /* phase */
	put_u32(header + 8 + 4 * 4, 0); /* tick */
	put_u32(header + 8 + 5 * 4, 1); /* car_id */
	put_u32(header + 8 + 6 * 4, 2); /* vehicle_struct_id */
	put_u32(header + 8 + 7 * 4, 3); /* tuning_container_id */
	put_u32(header + 8 + 8 * 4, 4); /* wheels_id */
	put_u32(header + 8 + 9 * 4, 5); /* item_id */
	put_u32(header + 8 + 10 * 4, 6); /* corpus_id */
	put_u32(header + 8 + 11 * 4, 7); /* dyna_id */
	put_u32(header + 8 + 12 * 4, 8); /* params_id */
	put_u32(header + 8 + 13 * 4, 9); /* state_id */
	put_u32(header + 8 + 14 * 4, 10); /* model_iso_id */
	put_u32(header + 8 + 15 * 4, 11); /* body_reference_id */
	put_u32(header + 8 + 16 * 4, 4); /* wheel_count */
	put_u32(header + 8 + 17 * 4, 31); /* ground_id_count */
	put_u32(header + 8 + 18 * 4, 1); /* ground_material_count */
	put_u32(header + 8 + 19 * 4, 1); /* tuning_count */
	put_u32(header + 8 + 20 * 4, 0); /* active_tuning_key */
	put_u32(header + 8 + 21 * 4, CURVE_COUNT_TOTAL); /* curve_count */
	put_u32(header + 8 + 22 * 4, GEARBOX_COUNT); /* gearbox_count */
	put_u32(header + 8 + 23 * 4, car_off);
	put_u32(header + 8 + 24 * 4, vehicle_struct_off);
	put_u32(header + 8 + 25 * 4, tuning_desc_off);
	put_u32(header + 8 + 26 * 4, wheels_off);
	put_u32(header + 8 + 27 * 4, dyna_off);
	put_u32(header + 8 + 28 * 4, params_off);
	put_u32(header + 8 + 29 * 4, state_off);
	put_u32(header + 8 + 30 * 4, curve_desc_off);
	put_u32(header + 8 + 31 * 4, gearbox_desc_off);
	put_u32(header + 8 + 32 * 4, ground_ids_off);
	put_u32(header + 8 + 33 * 4, ground_materials_off);
	put_u32(header + 8 + 34 * 4, model_iso_off);
	put_u32(header + 8 + 35 * 4, body_reference_off);
	put_u32(header + 8 + 36 * 4, curve_data_offset);
	put_u32(header + 8 + 37 * 4, gearbox_data_offset);
	put_u32(header + 8 + 38 * 4, 8); /* collision_child_count */
	put_u32(header + 8 + 39 * 4, collision_root_off);
	put_u32(header + 8 + 40 * 4, collision_children_off);
	put_u32(header + 8 + 41 * 4, collision_materials_off);
	/* Header arguments (fields unused by World_Create). */
	put_f32(header + 176, 0.0f);
	put_f32(header + 180, 0.0f);
	put_f32(header + 184, 0.0f);
	put_f32(header + 188, 0.0f);
	put_i32(header + 192, 0);
	memset(header + 196, 0, 12 + 12 + 12 + 16);
	put_i32(header + 248, 0);
	put_f32(header + 252, 0.0f);
	memcpy(header + 256, TMNF_21126_EXE_SHA256, 32);
	memcpy(header + 288, track_sha256, 32);
	return 1;
}

/* ---- public API -------------------------------------------------------- */

const SyntheticTrackLayout *SyntheticAssets_GetTrackLayout(void)
{
	static const SyntheticTrackLayout layout = {
		.floor_grid_cells = 8,
		.floor_cell_size = 20.0f,
		.arena_half_extent = 80.0f,
		.wall_outer_extent = 82.0f,
		.wall_height = 4.0f,
		.start_pad_half_x = 4.0f,
		.start_pad_half_z = 4.0f,
		.start_pad_center_z = -55.0f,
		.start_pad_y = 0.01f,
		.ramp_inner_x = 19.0f,
		.ramp_outer_x = 31.0f,
		.ramp_z0 = 5.0f,
		.ramp_z1 = 25.0f,
		.ramp_height = 4.0f,
		.marker_positions = {
			{ -60.0f, -60.0f },
			{ 60.0f, -60.0f },
			{ -60.0f, 60.0f },
			{ 60.0f, 60.0f },
		},
		.marker_half_extent = 1.5f,
		.marker_height = 3.0f,
		.spawn_y = SYNTHETIC_VEHICLE_SPAWN_CLEARANCE,
		.spawn_z = -55.0f,
	};
	return &layout;
}

const SyntheticVehicleMetrics *SyntheticAssets_GetVehicleMetrics(void)
{
	static const SyntheticVehicleMetrics metrics = {
		.wheel_radius = 0.363999993f,
		.suspension_rest = 0.2f,
		.wheel_x = { 0.863012f, -0.862990f, 0.885002f, -0.885000f },
		.wheel_z = { 1.782089f, 1.782089f, -1.205502f, -1.205502f },
		.body_center_x = { -0.5f, 0.5f, -0.5f, 0.5f },
		.body_center_y = 0.6265f,
		.body_center_z = { 0.1f, 0.1f, 0.1f, 0.1f },
		.body_radius_x = 1.021f,
		.body_radius_y = 0.5415f,
		.body_radius_z = 2.04f,
		.collision_root_half_x = 1.1f,
		.collision_root_half_y = 1.0f,
		.collision_root_half_z = 2.2f,
	};
	return &metrics;
}

void SyntheticAssets_GetSpawnIso(GmIso4 *iso)
{
	const SyntheticTrackLayout *layout = SyntheticAssets_GetTrackLayout();
	memset(iso, 0, sizeof(*iso));
	iso->m[0] = 1.0f;
	iso->m[4] = 1.0f;
	iso->m[8] = 1.0f;
	iso->t[0] = 0.0f;
	iso->t[1] = layout->spawn_y;
	iso->t[2] = layout->spawn_z;
}

static int resolve_asset_directory(
	char *directory, size_t capacity, char *error_buffer,
	size_t error_buffer_size)
{
	char base[SYNTHETIC_ASSET_PATH_CAPACITY];
	base[0] = '\0';
#if defined(_WIN32)
	DWORD length = GetEnvironmentVariableA(
		"LOCALAPPDATA", base, (DWORD)sizeof(base));
	if (length > 0 && length < sizeof(base)) {
		char parent[SYNTHETIC_ASSET_PATH_CAPACITY];
		if (join_path(parent, sizeof(parent), base, "TMNF-C") &&
			create_directory(parent) &&
			join_path(directory, capacity, parent, "synthetic") &&
			create_directory(directory)) {
			return 1;
		}
	}
	base[0] = '\0';
	DWORD temp_length = GetTempPathA((DWORD)sizeof(base), base);
	if (temp_length > 0 && temp_length < sizeof(base)) {
		size_t len = strlen(base);
		while (len > 0 && (base[len - 1] == '\\' || base[len - 1] == '/'))
			base[--len] = '\0';
		if (join_path(directory, capacity, base, "TMNF-C-synthetic") &&
			create_directory(directory))
			return 1;
	}
#else
	(void)base;
#endif
	if (error_buffer != NULL && error_buffer_size > 0)
		snprintf(error_buffer, error_buffer_size,
			"cannot create a writable synthetic asset directory");
	return 0;
}

int SyntheticAssets_Ensure(
	SyntheticAssets *assets, char *error_buffer, size_t error_buffer_size)
{
	if (assets == NULL)
		return 0;
	memset(assets, 0, sizeof(*assets));
	if (!resolve_asset_directory(assets->directory, sizeof(assets->directory),
			error_buffer, error_buffer_size))
		return 0;
	char marker_path[SYNTHETIC_ASSET_PATH_CAPACITY];
	if (!join_path(assets->track_path, sizeof(assets->track_path),
			assets->directory, "arena.tmnftrack") ||
		!join_path(assets->vehicle_path, sizeof(assets->vehicle_path),
			assets->directory, "car.tmnfvehicle") ||
		!join_path(marker_path, sizeof(marker_path),
			assets->directory, "version.txt")) {
		if (error_buffer != NULL && error_buffer_size > 0)
			snprintf(error_buffer, error_buffer_size,
				"synthetic asset path is too long");
		return 0;
	}

	if (try_load_marker(marker_path, assets->track_path,
			assets->vehicle_path, assets->track_sha256))
		return 1;

	Buffer track = { 0 };
	Buffer vehicle = { 0 };
	int ok = 0;
	if (!build_track_blob(&track, assets->track_sha256)) {
		if (error_buffer != NULL && error_buffer_size > 0)
			snprintf(error_buffer, error_buffer_size,
				"failed to build synthetic track");
		goto cleanup;
	}
	if (!build_vehicle_blob(&vehicle, assets->track_sha256)) {
		if (error_buffer != NULL && error_buffer_size > 0)
			snprintf(error_buffer, error_buffer_size,
				"failed to build synthetic vehicle");
		goto cleanup;
	}
	if (!write_file_bytes(assets->track_path, track.data, track.size) ||
		!write_file_bytes(assets->vehicle_path, vehicle.data, vehicle.size)) {
		if (error_buffer != NULL && error_buffer_size > 0)
			snprintf(error_buffer, error_buffer_size,
				"failed to write synthetic assets");
		goto cleanup;
	}
	{
		char hex[65];
		write_marker_hex(hex, assets->track_sha256);
		char marker[256];
		int written = snprintf(marker, sizeof(marker), "%s\n%s\n",
			SYNTHETIC_ASSET_VERSION_LINE, hex);
		if (written <= 0 || (size_t)written >= sizeof(marker) ||
			!write_file_bytes(marker_path, marker, (size_t)written)) {
			if (error_buffer != NULL && error_buffer_size > 0)
				snprintf(error_buffer, error_buffer_size,
					"failed to write synthetic asset marker");
			goto cleanup;
		}
	}
	ok = 1;
cleanup:
	free(track.data);
	free(vehicle.data);
	return ok;
}
