/* GBX map loader and built-in TrackMania block geometry converter.
 *
 * The engine consumes a TMNFTRK1 collision snapshot whose meshes normally
 * come from the installed game's block packs. This file lets the GUI open a
 * plain .Challenge.Gbx / .Map.Gbx file without a game installation:
 *
 *   1. Parse the GBX container (header, LZO1X body, Challenge block list).
 *   2. Build simple road/platform/ramp collision and visual geometry from
 *      the block names and grid coordinates.
 *   3. Write a valid TMNFTRK1 snapshot plus a matching vehicle snapshot
 *      header, then load it through the normal TmnfTrack_Load path.
 *
 * The block geometry is intentionally compact and approximate: every
 * drivable block gets a full-cell solid slab (or a ramp wedge), terrain
 * gets a ground plane at the start level, and decorative/wall blocks are
 * ignored. This keeps arbitrary maps playable with the real vehicle physics
 * while remaining completely self-contained.
 */
#include "gbx_map.h"
#include "stadium_block_table.h"
#include "synthetic_assets.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#if defined(_WIN32)
#define WIN32_LEAN_AND_MEAN
#include <windows.h>
#endif

#define GBX_PATH_CAPACITY 1024
#define GBX_MAX_MAP_BYTES (128u * 1024u * 1024u)
#define GBX_MAX_DATA_BYTES (256u * 1024u * 1024u)
#define GBX_MAX_BLOCKS 100000u
#define GBX_MAX_FACES 250000u
#define GBX_MATERIAL_SLOTS 16u
#define GBX_MATERIAL_DATA_COUNT 31u
#define GBX_HEADER_SIZE 0x150u
#define GBX_BLOCK_SIZE 32.0f
#define GBX_BLOCK_HEIGHT 8.0f

static const uint8_t TMNF_21126_EXE_SHA256[32] = {
	0x38, 0x47, 0xcf, 0x9f, 0x20, 0xbf, 0xc6, 0x39,
	0x14, 0x45, 0x00, 0x60, 0xed, 0x52, 0x8c, 0x12,
	0x10, 0x4f, 0x74, 0x3d, 0x96, 0xad, 0x23, 0xd6,
	0xe7, 0x6a, 0xbd, 0x17, 0x8d, 0xe8, 0xc8, 0x4f,
};

static void set_error(char *buffer, size_t size, const char *message)
{
	if (buffer != NULL && size > 0)
		snprintf(buffer, size, "%s", message);
}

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

/* ---- byte buffers and little-endian helpers ---------------------------- */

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

static void put_u16(uint8_t *p, uint16_t value) { memcpy(p, &value, 2); }
static void put_u32(uint8_t *p, uint32_t value) { memcpy(p, &value, 4); }
static void put_u64(uint8_t *p, uint64_t value) { memcpy(p, &value, 8); }
static void put_f32(uint8_t *p, float value) { memcpy(p, &value, 4); }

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

static uint32_t read_u16(const uint8_t *p) { uint16_t v; memcpy(&v, p, 2); return v; }
static uint32_t read_u32(const uint8_t *p) { uint32_t v; memcpy(&v, p, 4); return v; }

static uint64_t align8_u64(uint64_t value)
{
	return (value + 7u) & ~(uint64_t)7u;
}

/* ---- LZO1X decompressor ------------------------------------------------ */

/* Safe LZO1X decompressor (the stream format used by compressed GBX files).
 * Returns 1 when an end marker is reached and the whole input is consumed. */
static int lzo1x_decompress(
	const uint8_t *in, size_t in_len, uint8_t *out, size_t out_cap,
	size_t *out_len)
{
	size_t ip = 0;
	size_t op = 0;
	size_t t;
	const size_t m2_max_offset = 0x0800;
	if (in_len == 0) {
		*out_len = 0;
		return 0;
	}
	if (in[0] > 17) {
		t = (size_t)in[ip++] - 17;
		if (t < 4)
			goto match_next;
		if (ip + t > in_len || op + t > out_cap)
			goto fail;
		while (t-- > 0)
			out[op++] = in[ip++];
		goto first_literal_run;
	}
	for (;;) {
		if (ip >= in_len)
			goto fail;
		t = in[ip++];
		if (t >= 16)
			goto match;
		if (t == 0) {
			while (1) {
				if (ip >= in_len)
					goto fail;
				if (in[ip] != 0)
					break;
				t += 255;
				ip++;
				if (t > out_cap)
					goto fail;
			}
			t += 15 + in[ip++];
		}
		t += 3;
		if (ip + t > in_len || op + t > out_cap)
			goto fail;
		while (t-- > 0)
			out[op++] = in[ip++];
first_literal_run:
		if (ip >= in_len)
			goto fail;
		t = in[ip++];
		if (t >= 16)
			goto match;
		{
			if (ip >= in_len)
				goto fail;
			size_t offset = 1 + m2_max_offset + (t >> 2) +
				((size_t)in[ip++] << 2);
			if (offset > op || op + 3 > out_cap)
				goto fail;
			size_t m_pos = op - offset;
			out[op++] = out[m_pos++];
			out[op++] = out[m_pos++];
			out[op++] = out[m_pos];
		}
		goto match_done;
match:
		if (t >= 64) {
			if (ip >= in_len)
				goto fail;
			size_t offset = 1 + ((t >> 2) & 7) +
				((size_t)in[ip++] << 3);
			t = (t >> 5) - 1;
			if (offset > op)
				goto fail;
			size_t m_pos = op - offset;
			if (op + t + 2 > out_cap)
				goto fail;
			out[op++] = out[m_pos++];
			out[op++] = out[m_pos++];
			do out[op++] = out[m_pos++]; while (--t > 0);
		} else if (t >= 32) {
			t &= 31;
			if (t == 0) {
				while (1) {
					if (ip >= in_len)
						goto fail;
					if (in[ip] != 0)
						break;
					t += 255;
					ip++;
					if (t > out_cap)
						goto fail;
				}
				t += 31 + in[ip++];
			}
			if (ip + 2 > in_len)
				goto fail;
			size_t offset = 1 + ((size_t)in[ip] >> 2) +
				((size_t)in[ip + 1] << 6);
			ip += 2;
			if (offset > op || op + t + 2 > out_cap)
				goto fail;
			size_t m_pos = op - offset;
			out[op++] = out[m_pos++];
			out[op++] = out[m_pos++];
			do out[op++] = out[m_pos++]; while (--t > 0);
		} else if (t >= 16) {
			size_t offset = (t & 8) << 11;
			t &= 7;
			if (t == 0) {
				while (1) {
					if (ip >= in_len)
						goto fail;
					if (in[ip] != 0)
						break;
					t += 255;
					ip++;
					if (t > out_cap)
						goto fail;
				}
				t += 7 + in[ip++];
			}
			if (ip + 2 > in_len)
				goto fail;
			offset += ((size_t)in[ip] >> 2) +
				((size_t)in[ip + 1] << 6);
			ip += 2;
			if (offset == 0) {
				*out_len = op;
				return ip == in_len;
			}
			offset += 0x4000;
			if (offset > op || op + t + 2 > out_cap)
				goto fail;
			size_t m_pos = op - offset;
			out[op++] = out[m_pos++];
			out[op++] = out[m_pos++];
			do out[op++] = out[m_pos++]; while (--t > 0);
		} else {
			if (ip >= in_len)
				goto fail;
			size_t offset = 1 + (t >> 2) +
				((size_t)in[ip++] << 2);
			if (offset > op || op + 2 > out_cap)
				goto fail;
			size_t m_pos = op - offset;
			out[op++] = out[m_pos++];
			out[op++] = out[m_pos];
			goto match_done;
		}
match_done:
		t = in[ip - 2] & 3;
		if (t == 0)
			continue;
match_next:
		if (t >= 4 || ip + t > in_len || op + t > out_cap)
			goto fail;
		out[op++] = in[ip++];
		if (t > 1) {
			out[op++] = in[ip++];
			if (t > 2)
				out[op++] = in[ip++];
		}
		if (ip >= in_len)
			goto fail;
		t = in[ip++];
		goto match;
	}
	*out_len = op;
	return 1;
fail:
	*out_len = op;
	return 0;
}

/* ---- GBX challenge parser ---------------------------------------------- */

typedef struct {
	const uint8_t *ptr;
	uint32_t len;
} GbxStr;

typedef struct {
	const uint8_t *data;
	size_t size;
	size_t pos;
	int lookback_ready;
	GbxStr stored[2048];
	uint32_t stored_count;
} GbxReader;

static int reader_bytes(
	GbxReader *r, size_t count, const uint8_t **out)
{
	if (r->pos > r->size || count > r->size - r->pos)
		return 0;
	if (out != NULL)
		*out = r->data + r->pos;
	r->pos += count;
	return 1;
}

static int reader_u8(GbxReader *r, uint8_t *out)
{
	const uint8_t *p;
	if (!reader_bytes(r, 1, &p))
		return 0;
	*out = *p;
	return 1;
}

static int reader_u16(GbxReader *r, uint16_t *out)
{
	const uint8_t *p;
	if (!reader_bytes(r, 2, &p))
		return 0;
	*out = (uint16_t)read_u16(p);
	return 1;
}

static int reader_u32(GbxReader *r, uint32_t *out)
{
	const uint8_t *p;
	if (!reader_bytes(r, 4, &p))
		return 0;
	*out = read_u32(p);
	return 1;
}

static int reader_i32(GbxReader *r, int32_t *out)
{
	uint32_t v;
	if (!reader_u32(r, &v))
		return 0;
	*out = (int32_t)v;
	return 1;
}

static int reader_string(GbxReader *r, GbxStr *out)
{
	uint32_t length;
	if (!reader_u32(r, &length))
		return 0;
	if (length > 4096)
		return 0;
	const uint8_t *p;
	if (!reader_bytes(r, length, &p))
		return 0;
	out->ptr = p;
	out->len = length;
	return 1;
}

static GbxStr empty_string(void)
{
	GbxStr s = { NULL, 0 };
	return s;
}

static GbxStr reader_lookback(GbxReader *r)
{
	if (!r->lookback_ready) {
		uint32_t ignored;
		(void)reader_u32(r, &ignored);
		r->lookback_ready = 1;
	}
	uint32_t inp;
	if (!reader_u32(r, &inp))
		return empty_string();
	if ((inp & 0xc0000000u) != 0 && (inp & 0x3fffffffu) == 0) {
		GbxStr s;
		if (!reader_string(r, &s))
			return empty_string();
		if (r->stored_count < 2048)
			r->stored[r->stored_count++] = s;
		return s;
	}
	if (inp == 0) {
		GbxStr s;
		if (!reader_string(r, &s))
			return empty_string();
		if (r->stored_count < 2048)
			r->stored[r->stored_count++] = s;
		return s;
	}
	if (inp == 0xffffffffu)
		return empty_string();
	if ((inp & 0x3fffffffu) == inp) {
		static const char *const special_table[] = {
			NULL, NULL, NULL, NULL, NULL, NULL, NULL, NULL,
			NULL, NULL, NULL, "Valley", "Canyon", "Lagoon",
		};
		if (inp >= 11 && inp <= 13) {
			const char *text = special_table[inp];
			GbxStr s = { (const uint8_t *)text, (uint32_t)strlen(text) };
			return s;
		}
		switch (inp) {
		case 17: { GbxStr s = { (const uint8_t *)"TMCommon", 8 }; return s; }
		case 202: { GbxStr s = { (const uint8_t *)"Storm", 5 }; return s; }
		case 299: { GbxStr s = { (const uint8_t *)"SMCommon", 8 }; return s; }
		case 10003: { GbxStr s = { (const uint8_t *)"Common", 6 }; return s; }
		default: break;
		}
	}
	uint32_t index = inp & 0x3fffffffu;
	if (index >= 1 && index <= r->stored_count)
		return r->stored[index - 1];
	return empty_string();
}

static void string_to_c(GbxStr source, char *out, size_t capacity)
{
	if (out == NULL || capacity == 0)
		return;
	size_t take = source.len < capacity - 1 ? source.len : capacity - 1;
	if (source.ptr != NULL && take > 0)
		memcpy(out, source.ptr, take);
	out[take] = '\0';
}

typedef struct {
	char name[128];
	uint8_t rotation;
	uint8_t x;
	uint8_t y;
	uint8_t z;
	uint32_t flags;
} GbxBlock;

typedef struct {
	char map_name[192];
	char environment[64];
	uint32_t size[3];
	uint32_t flags;
	GbxBlock *blocks;
	uint32_t block_count;
} GbxChallenge;

static int skip_to_facade(GbxReader *r)
{
	while (r->pos + 4 <= r->size) {
		uint32_t value = read_u32(r->data + r->pos);
		if (value == 0xfacade01u) {
			r->pos += 4;
			return 1;
		}
		r->pos++;
	}
	return 0;
}

static int skip_nested_node_if_new(
	GbxReader *r, int32_t index, uint8_t *seen, uint32_t seen_count)
{
	if (index < 0)
		return 1;
	if ((uint32_t)index >= seen_count)
		return 1;
	if (seen[index])
		return 1;
	seen[index] = 1;
	uint32_t class_id;
	if (!reader_u32(r, &class_id))
		return 0;
	(void)class_id;
	return skip_to_facade(r);
}

static int parse_challenge_chunk(
	GbxReader *r, GbxChallenge *out, char *error, size_t error_size)
{
	GbxStr uid = reader_lookback(r);
	GbxStr env = reader_lookback(r);
	GbxStr author = reader_lookback(r);
	GbxStr map_name;
	if (!reader_string(r, &map_name))
		goto bad;
	GbxStr mood = reader_lookback(r);
	GbxStr bg = reader_lookback(r);
	GbxStr env_author = reader_lookback(r);
	(void)uid; (void)author; (void)mood; (void)bg; (void)env_author;
	uint32_t map_size[3];
	for (int i = 0; i < 3; ++i) {
		int32_t value;
		if (!reader_i32(r, &value))
			goto bad;
		map_size[i] = value > 0 ? (uint32_t)value : 1;
	}
	int32_t required_unlock, flags;
	if (!reader_i32(r, &required_unlock) || !reader_i32(r, &flags))
		goto bad;
	(void)required_unlock;
	uint32_t block_count;
	if (!reader_u32(r, &block_count) || block_count > GBX_MAX_BLOCKS)
		goto bad;
	GbxBlock *blocks = calloc(block_count ? block_count : 1, sizeof(*blocks));
	if (blocks == NULL) {
		set_error(error, error_size, "out of memory reading map blocks");
		return 0;
	}
	uint8_t seen[256];
	memset(seen, 0, sizeof(seen));
	uint32_t stored_count = 0;
	for (uint32_t i = 0; i < block_count; ++i) {
		GbxStr block_name = reader_lookback(r);
		uint8_t rotation, x, y, z;
		if (!reader_u8(r, &rotation) || !reader_u8(r, &x) ||
			!reader_u8(r, &y) || !reader_u8(r, &z))
			goto bad_blocks;
		uint32_t block_flags;
		if (flags > 0) {
			if (!reader_u32(r, &block_flags))
				goto bad_blocks;
		} else {
			uint16_t value16;
			if (!reader_u16(r, &value16))
				goto bad_blocks;
			block_flags = value16;
		}
		if (block_flags == 0xffffffffu)
			continue;
		if ((block_flags & 0x8000u) != 0) {
			(void)reader_lookback(r);
			if (flags >= 6) {
				GbxStr waypoint;
				int32_t unused;
				if (!reader_string(r, &waypoint) ||
					!reader_i32(r, &unused))
					goto bad_blocks;
				if (!skip_to_facade(r))
					goto bad_blocks;
			} else {
				int32_t skin;
				if (!reader_i32(r, &skin))
					goto bad_blocks;
				if (skin >= 0) {
					if (!skip_nested_node_if_new(
							r, skin, seen, 256))
						goto bad_blocks;
				}
			}
		}
		if ((block_flags & 0x100000u) != 0) {
			int32_t params;
			if (!reader_i32(r, &params))
				goto bad_blocks;
			if (params >= 0) {
				if (!skip_nested_node_if_new(r, params, seen, 256))
					goto bad_blocks;
			}
		}
		if (stored_count < block_count) {
			GbxBlock *block = &blocks[stored_count];
			string_to_c(block_name, block->name, sizeof(block->name));
			block->rotation = rotation & 3;
			block->x = x;
			block->y = y;
			block->z = z;
			block->flags = block_flags;
			stored_count++;
		}
	}
	string_to_c(map_name, out->map_name, sizeof(out->map_name));
	string_to_c(env, out->environment, sizeof(out->environment));
	out->size[0] = map_size[0];
	out->size[1] = map_size[1];
	out->size[2] = map_size[2];
	out->flags = (uint32_t)flags;
	out->blocks = blocks;
	out->block_count = stored_count;
	return 1;
bad_blocks:
	free(blocks);
bad:
	set_error(error, error_size, "invalid GBX block list");
	return 0;
}

static int gbx_read_file(
	const char *path, uint8_t **out_data, size_t *out_size,
	char *error, size_t error_size)
{
	FILE *file = fopen(path, "rb");
	if (file == NULL) {
		set_error(error, error_size, "cannot open map file");
		return 0;
	}
	if (fseek(file, 0, SEEK_END) != 0) {
		fclose(file);
		set_error(error, error_size, "cannot read map file");
		return 0;
	}
	long length = ftell(file);
	if (length <= 0 || (uint64_t)length > GBX_MAX_MAP_BYTES) {
		fclose(file);
		set_error(error, error_size, "map file is empty or too large");
		return 0;
	}
	if (fseek(file, 0, SEEK_SET) != 0) {
		fclose(file);
		set_error(error, error_size, "cannot read map file");
		return 0;
	}
	uint8_t *data = malloc((size_t)length);
	if (data == NULL) {
		fclose(file);
		set_error(error, error_size, "out of memory reading map file");
		return 0;
	}
	size_t read_count = fread(data, 1, (size_t)length, file);
	fclose(file);
	if (read_count != (size_t)length) {
		free(data);
		set_error(error, error_size, "cannot read map file");
		return 0;
	}
	*out_data = data;
	*out_size = read_count;
	return 1;
}

static int gbx_parse_challenge(
	const uint8_t *file, size_t file_size, GbxChallenge *out,
	uint8_t source_sha256[32], char *error, size_t error_size)
{
	if (file_size < 32 || memcmp(file, "GBX", 3) != 0) {
		set_error(error, error_size, "not a GBX map file");
		return 0;
	}
	size_t pos = 5;
	uint16_t version = (uint16_t)read_u16(file + 3);
	if (version >= 4)
		pos += 1;
	pos += 3;
	if (version >= 3) {
		uint32_t class_id = read_u32(file + pos);
		pos += 4;
		if (class_id != 0x03043000u && class_id != 0x24003000u) {
			set_error(error, error_size, "GBX file is not a Challenge map");
			return 0;
		}
		if (version >= 6) {
			if (pos + 4 > file_size)
				goto bad_header;
			uint32_t user_data_size = read_u32(file + pos);
			pos += 4;
			if (user_data_size > file_size - pos)
				goto bad_header;
			pos += user_data_size;
		}
		if (pos + 4 > file_size)
			goto bad_header;
		uint32_t node_count = read_u32(file + pos);
		pos += 4;
		(void)node_count;
	}
	if (pos + 4 > file_size)
		goto bad_header;
	uint32_t external_nodes = read_u32(file + pos);
	pos += 4;
	if (external_nodes != 0) {
		set_error(error, error_size,
			"GBX maps with external nodes are not supported");
		return 0;
	}
	if (pos + 8 > file_size)
		goto bad_header;
	uint32_t data_size = read_u32(file + pos);
	uint32_t compressed_size = read_u32(file + pos + 4);
	pos += 8;
	if (data_size == 0 || data_size > GBX_MAX_DATA_BYTES ||
		compressed_size == 0 || compressed_size > file_size - pos) {
		set_error(error, error_size, "invalid GBX data block");
		return 0;
	}
	uint8_t *data = malloc(data_size);
	if (data == NULL) {
		set_error(error, error_size, "out of memory decompressing map");
		return 0;
	}
	size_t decompressed_size = 0;
	if (!lzo1x_decompress(
			file + pos, compressed_size, data, data_size,
			&decompressed_size) ||
		decompressed_size != data_size) {
		free(data);
		set_error(error, error_size, "cannot decompress GBX map data");
		return 0;
	}

	static const uint32_t chunk_ids[2] = { 0x0304301fu, 0x2400301fu };
	int found = 0;
	for (size_t search = 0; search + 4 <= data_size && !found; ++search) {
		uint32_t id = read_u32(data + search);
		if (id != chunk_ids[0] && id != chunk_ids[1])
			continue;
		GbxReader reader;
		memset(&reader, 0, sizeof(reader));
		reader.data = data;
		reader.size = data_size;
		reader.pos = search + 4;
		reader.lookback_ready = 1;
		GbxChallenge candidate;
		memset(&candidate, 0, sizeof(candidate));
		char candidate_error[128] = { 0 };
		if (!parse_challenge_chunk(
				&reader, &candidate, candidate_error,
				sizeof(candidate_error)))
			continue;
		/* The block list must end at or before the data end. Reject
		 * accidental chunk-id matches with implausible block data. */
		if (candidate.block_count == 0) {
			free(candidate.blocks);
			continue;
		}
		int plausible = 0;
		for (uint32_t i = 0; i < candidate.block_count && i < 64; ++i) {
			if (candidate.blocks[i].name[0] != '\0')
				plausible++;
		}
		if (plausible == 0) {
			free(candidate.blocks);
			continue;
		}
		*out = candidate;
		found = 1;
	}
	if (!found) {
		free(data);
		set_error(error, error_size,
			"GBX map has no readable Challenge block list");
		return 0;
	}
	free(data);
	sha256_buffer(file, file_size, source_sha256);
	return 1;
bad_header:
	set_error(error, error_size, "invalid or truncated GBX header");
	return 0;
}

/* ---- block classification and geometry --------------------------------- */

typedef struct {
	float x, y, z;
} V3;

typedef struct {
	V3 v[3];
	V3 normal;
	uint16_t material;
} GeoTri;

typedef struct {
	GeoTri *tris;
	size_t count;
	size_t capacity;
} Geo;

static char lower_ascii(char c)
{
	if (c >= 'A' && c <= 'Z')
		return (char)(c - 'A' + 'a');
	return c;
}

static int contains_ci(const char *haystack, const char *needle)
{
	if (needle[0] == '\0')
		return 1;
	size_t nlen = strlen(needle);
	for (size_t i = 0; haystack[i] != '\0'; ++i) {
		size_t j = 0;
		while (j < nlen && haystack[i + j] != '\0' &&
			lower_ascii(haystack[i + j]) == lower_ascii(needle[j]))
			j++;
		if (j == nlen)
			return 1;
	}
	return 0;
}

static int starts_with_ci(const char *text, const char *prefix)
{
	size_t i = 0;
	for (; prefix[i] != '\0'; ++i) {
		if (text[i] == '\0' ||
			lower_ascii(text[i]) != lower_ascii(prefix[i]))
			return 0;
	}
	return 1;
}

static int parse_small_uint(const char *text, int *out)
{
	if (text[0] < '0' || text[0] > '9')
		return 0;
	int value = 0;
	int digits = 0;
	while (text[digits] >= '0' && text[digits] <= '9' && digits < 2) {
		value = value * 10 + (text[digits] - '0');
		digits++;
	}
	*out = value;
	return digits;
}

static int geometry_reserve(Geo *geo, size_t extra)
{
	if (extra > (size_t)-1 - geo->count)
		return 0;
	size_t needed = geo->count + extra;
	if (needed <= geo->capacity)
		return 1;
	size_t capacity = geo->capacity ? geo->capacity : 1024;
	while (capacity < needed) {
		if (capacity > ((size_t)-1) / 2)
			return 0;
		capacity *= 2;
	}
	GeoTri *tris = realloc(geo->tris, capacity * sizeof(*tris));
	if (tris == NULL)
		return 0;
	geo->tris = tris;
	geo->capacity = capacity;
	return 1;
}

static void geo_triangle(
	Geo *geo, V3 a, V3 b, V3 c, uint16_t material)
{
	if (geo->count >= GBX_MAX_FACES)
		return;
	if (!geometry_reserve(geo, 1))
		return;
	V3 e1 = { b.x - a.x, b.y - a.y, b.z - a.z };
	V3 e2 = { c.x - a.x, c.y - a.y, c.z - a.z };
	V3 n = {
		e1.y * e2.z - e1.z * e2.y,
		e1.z * e2.x - e1.x * e2.z,
		e1.x * e2.y - e1.y * e2.x,
	};
	float length = sqrtf(n.x * n.x + n.y * n.y + n.z * n.z);
	if (!(length > 1e-12f))
		return;
	n.x /= length;
	n.y /= length;
	n.z /= length;
	GeoTri *tri = &geo->tris[geo->count++];
	tri->v[0] = a;
	tri->v[1] = b;
	tri->v[2] = c;
	tri->normal = n;
	tri->material = material;
}

static void geo_quad(
	Geo *geo, V3 a, V3 b, V3 c, V3 d, uint16_t material)
{
	geo_triangle(geo, a, b, c, material);
	geo_triangle(geo, a, c, d, material);
}

typedef struct {
	float tx, ty, tz;
	int dir;
} BlockXf;

static V3 xf_point(BlockXf xf, float lx, float ly, float lz)
{
	V3 p;
	switch (xf.dir & 3) {
	case 0: p.x = lx; p.z = lz; break;
	case 1: p.x = -lz; p.z = lx; break;
	case 2: p.x = -lx; p.z = -lz; break;
	default: p.x = lz; p.z = -lx; break;
	}
	p.x += xf.tx;
	p.y = xf.ty + ly;
	p.z += xf.tz;
	return p;
}

static void geo_local_box(
	Geo *geo, BlockXf xf, float x0, float x1, float y0, float y1,
	float z0, float z1, uint16_t material)
{
	V3 a, b, c, d;
	/* +X */
	a = xf_point(xf, x1, y0, z1); b = xf_point(xf, x1, y0, z0);
	c = xf_point(xf, x1, y1, z0); d = xf_point(xf, x1, y1, z1);
	geo_quad(geo, a, b, c, d, material);
	/* -X */
	a = xf_point(xf, x0, y0, z0); b = xf_point(xf, x0, y0, z1);
	c = xf_point(xf, x0, y1, z1); d = xf_point(xf, x0, y1, z0);
	geo_quad(geo, a, b, c, d, material);
	/* +Y */
	a = xf_point(xf, x0, y1, z0); b = xf_point(xf, x0, y1, z1);
	c = xf_point(xf, x1, y1, z1); d = xf_point(xf, x1, y1, z0);
	geo_quad(geo, a, b, c, d, material);
	/* -Y */
	a = xf_point(xf, x0, y0, z0); b = xf_point(xf, x1, y0, z0);
	c = xf_point(xf, x1, y0, z1); d = xf_point(xf, x0, y0, z1);
	geo_quad(geo, a, b, c, d, material);
	/* +Z */
	a = xf_point(xf, x0, y0, z1); b = xf_point(xf, x1, y0, z1);
	c = xf_point(xf, x1, y1, z1); d = xf_point(xf, x0, y1, z1);
	geo_quad(geo, a, b, c, d, material);
	/* -Z */
	a = xf_point(xf, x1, y0, z0); b = xf_point(xf, x0, y0, z0);
	c = xf_point(xf, x0, y1, z0); d = xf_point(xf, x1, y1, z0);
	geo_quad(geo, a, b, c, d, material);
}

static void geo_local_ramp(
	Geo *geo, BlockXf xf, float x0, float x1, float z0, float z1,
	float y0, float y1, float bottom, uint16_t material)
{
	V3 a, b, c, d;
	/* Sloped top, always facing +Y. */
	a = xf_point(xf, x0, y0, z0);
	b = xf_point(xf, x0, y1, z1);
	c = xf_point(xf, x1, y1, z1);
	d = xf_point(xf, x1, y0, z0);
	geo_quad(geo, a, b, c, d, material);
	/* Side at x0 (-X). */
	a = xf_point(xf, x0, bottom, z0);
	b = xf_point(xf, x0, bottom, z1);
	c = xf_point(xf, x0, y1, z1);
	d = xf_point(xf, x0, y0, z0);
	geo_quad(geo, a, b, c, d, material);
	/* Side at x1 (+X). */
	a = xf_point(xf, x1, bottom, z1);
	b = xf_point(xf, x1, bottom, z0);
	c = xf_point(xf, x1, y0, z0);
	d = xf_point(xf, x1, y1, z1);
	geo_quad(geo, a, b, c, d, material);
	/* Back face at z1 (+Z). */
	a = xf_point(xf, x0, bottom, z1);
	b = xf_point(xf, x1, bottom, z1);
	c = xf_point(xf, x1, y1, z1);
	d = xf_point(xf, x0, y1, z1);
	geo_quad(geo, a, b, c, d, material);
	/* Front face at z0 (-Z). */
	a = xf_point(xf, x1, bottom, z0);
	b = xf_point(xf, x0, bottom, z0);
	c = xf_point(xf, x0, y0, z0);
	d = xf_point(xf, x1, y0, z0);
	geo_quad(geo, a, b, c, d, material);
	/* Bottom (-Y). */
	a = xf_point(xf, x0, bottom, z0);
	b = xf_point(xf, x1, bottom, z0);
	c = xf_point(xf, x1, bottom, z1);
	d = xf_point(xf, x0, bottom, z1);
	geo_quad(geo, a, b, c, d, material);
}

static int block_is_ignored(const char *name)
{
	if (name[0] == '\0')
		return 1;
	if (starts_with_ci(name, "Deco") || starts_with_ci(name, "No") ||
		starts_with_ci(name, "Nadeo") || starts_with_ci(name, "Empty") ||
		starts_with_ci(name, "Unassigned") ||
		starts_with_ci(name, "Structure") ||
		starts_with_ci(name, "Stand") ||
		starts_with_ci(name, "Canopy") ||
		starts_with_ci(name, "TrackWall") ||
		starts_with_ci(name, "StadiumDeco") ||
		starts_with_ci(name, "StadiumPodium") ||
		starts_with_ci(name, "StadiumInflatable") ||
		starts_with_ci(name, "StadiumFabric") ||
		starts_with_ci(name, "StadiumAirship") ||
		starts_with_ci(name, "StadiumTube") ||
		starts_with_ci(name, "StadiumSculpt") ||
		starts_with_ci(name, "StadiumControl") ||
		starts_with_ci(name, "StadiumPool") ||
		starts_with_ci(name, "StageTechnics"))
		return 1;
	if (contains_ci(name, "Screen") || contains_ci(name, "Pillar") ||
		contains_ci(name, "Fence") || contains_ci(name, "Deco") ||
		contains_ci(name, "CheckpointRing") ||
		contains_ci(name, "StartGate"))
		return 1;
	if (contains_ci(name, "Wall") && !contains_ci(name, "Road"))
		return 1;
	if (contains_ci(name, "Hole"))
		return 1;
	return 0;
}

static void block_footprint(const char *name, int *sx, int *sz)
{
	int a = 1, b = 1;
	*sx = 1;
	*sz = 1;
	const char *p = strstr(name, "GTDiag");
	if (p != NULL) {
		int n = parse_small_uint(p + 6, &a);
		if (n > 0 && p[6 + n] == 'x' &&
			parse_small_uint(p + 7 + n, &b) > 0) {
			*sz = a;
			*sx = b;
		} else {
			*sx = *sz = 1;
		}
	} else {
		p = strstr(name, "GTCurve");
		if (p == NULL)
			p = strstr(name, "Curve");
		if (p != NULL) {
			const char *q = p + 5;
			if (p == strstr(name, "GTCurve"))
				q = p + 7;
			if (parse_small_uint(q, &a) > 0) {
				if (a < 1) a = 1;
				if (a > 5) a = 5;
				*sx = a;
				*sz = a;
			}
		}
	}
	if (contains_ci(name, "ChicaneX")) {
		p = strstr(name, "ChicaneX");
		if (p != NULL && parse_small_uint(p + 8, &a) > 0) {
			a = a < 1 ? 1 : (a > 5 ? 5 : a);
			*sz = a;
		}
	}
	if (*sx < 1) *sx = 1;
	if (*sz < 1) *sz = 1;
	if (*sx > 8) *sx = 8;
	if (*sz > 8) *sz = 8;
}

typedef struct {
	const StadiumBlockUnitsEntry *units;
	int sx;
	int sz;
	int max_y;
	int has_table;
} BlockShapeInfo;

static const StadiumBlockUnitsEntry *find_stadium_block_units(const char *name)
{
	size_t lo = 0;
	size_t hi = sizeof(STADIUM_BLOCK_UNITS_TABLE) /
		sizeof(STADIUM_BLOCK_UNITS_TABLE[0]);
	while (lo < hi) {
		size_t mid = lo + (hi - lo) / 2;
		int cmp = strcmp(name, STADIUM_BLOCK_UNITS_TABLE[mid].name);
		if (cmp == 0)
			return &STADIUM_BLOCK_UNITS_TABLE[mid];
		if (cmp < 0)
			hi = mid;
		else
			lo = mid + 1;
	}
	return NULL;
}

static void block_shape_info(const char *name, BlockShapeInfo *info)
{
	memset(info, 0, sizeof(*info));
	info->units = find_stadium_block_units(name);
	if (info->units != NULL) {
		info->sx = (int)info->units->max_x + 1;
		info->sz = (int)info->units->max_z + 1;
		info->max_y = (int)info->units->max_y;
		info->has_table = 1;
		return;
	}
	block_footprint(name, &info->sx, &info->sz);
	if (contains_ci(name, "Slope2") || contains_ci(name, "RampHigh"))
		info->max_y = 2;
	else if (contains_ci(name, "Slope") || contains_ci(name, "Ramp") ||
		contains_ci(name, "Hill"))
		info->max_y = 1;
	else
		info->max_y = 0;
}

static uint16_t block_material(const char *name)
{
	if (contains_ci(name, "Start"))
		return 3;
	if (contains_ci(name, "Finish") || contains_ci(name, "Checkpoint"))
		return 4;
	if (contains_ci(name, "Grass"))
		return 5;
	if (contains_ci(name, "Dirt"))
		return 6;
	if (contains_ci(name, "Platform"))
		return 7;
	return 0;
}

static int block_is_ramp(
	const char *name, const BlockShapeInfo *shape, float *rise)
{
	int bump = contains_ci(name, "Bump");
	int wave = contains_ci(name, "Wave");
	int slope = contains_ci(name, "Slope");
	int ramp = contains_ci(name, "Ramp");
	int hill = contains_ci(name, "Hill");
	int transition = contains_ci(name, "To") && shape->max_y > 0;
	if (bump) {
		*rise = 2.0f;
		return 1;
	}
	if (wave) {
		*rise = 3.0f;
		return 1;
	}
	if (!slope && !ramp && !hill && !transition)
		return 0;
	float levels = (float)shape->max_y;
	if (levels < 1.0f)
		levels = 1.0f;
	if (contains_ci(name, "Border") && levels > 1.0f)
		levels -= 1.0f;
	if (contains_ci(name, "RampLow") && levels > 0.5f)
		levels = 0.5f;
	*rise = levels * GBX_BLOCK_HEIGHT;
	return 1;
}

static void build_block_xf(
	const GbxBlock *block, int sx, int sz, BlockXf *xf)
{
	float width = (float)sx * GBX_BLOCK_SIZE;
	float depth = (float)sz * GBX_BLOCK_SIZE;
	xf->dir = block->rotation & 3;
	xf->tx = (float)block->x * GBX_BLOCK_SIZE;
	xf->ty = (float)block->y * GBX_BLOCK_HEIGHT;
	xf->tz = (float)block->z * GBX_BLOCK_SIZE;
	switch (xf->dir) {
	case 1: xf->tx += depth; break;
	case 2: xf->tx += width; xf->tz += depth; break;
	case 3: xf->tz += width; break;
	default: break;
	}
}

static int block_start_score(const char *name)
{
	if (starts_with_ci(name, "Deco") || starts_with_ci(name, "Structure") ||
		starts_with_ci(name, "Stand") || starts_with_ci(name, "TrackWall"))
		return 0;
	if (!contains_ci(name, "Start"))
		return 0;
	if (contains_ci(name, "StartLine") ||
		contains_ci(name, "StartFinish"))
		return 3;
	if (contains_ci(name, "Slope") || contains_ci(name, "Loop") ||
		contains_ci(name, "Curve") || contains_ci(name, "Tilt") ||
		contains_ci(name, "Transition") || contains_ci(name, "Ramp") ||
		contains_ci(name, "Diag") || contains_ci(name, "Corner"))
		return 0;
	size_t length = strlen(name);
	if (length >= 5) {
		const char *tail = name + length - 5;
		if (lower_ascii(tail[0]) == 's' &&
			lower_ascii(tail[1]) == 't' &&
			lower_ascii(tail[2]) == 'a' &&
			lower_ascii(tail[3]) == 'r' &&
			lower_ascii(tail[4]) == 't')
			return 3;
	}
	return 1;
}

static int build_map_geometry(
	const GbxChallenge *challenge, Geo *geo, GmIso4 *spawn,
	char *error, size_t error_size)
{
	const GbxBlock *start_block = NULL;
	BlockShapeInfo start_shape;
	memset(&start_shape, 0, sizeof(start_shape));
	start_shape.sx = 1;
	start_shape.sz = 1;
	int start_score = 0;
	int have_drivable = 0;
	int base_level = 0;
	int base_set = 0;
	int have_ground_level = 0;
	int ground_level = 0;
	for (uint32_t i = 0; i < challenge->block_count; ++i) {
		const GbxBlock *block = &challenge->blocks[i];
		if (block_is_ignored(block->name))
			continue;
		if (!have_drivable) {
			base_level = block->y;
			base_set = 1;
			have_drivable = 1;
		}
		if (block->y < base_level)
			base_level = block->y;
		if ((block->flags & 0x1000u) != 0) {
			if (!have_ground_level || block->y < ground_level) {
				ground_level = block->y;
				have_ground_level = 1;
			}
		}
		int score = block_start_score(block->name);
		if (score > start_score) {
			start_score = score;
			start_block = block;
			block_shape_info(block->name, &start_shape);
		}
	}
	if (!have_drivable) {
		set_error(error, error_size,
			"map has no drivable blocks");
		return 0;
	}
	if (have_ground_level && ground_level > base_level)
		base_level = ground_level;
	if (!base_set)
		base_level = 0;

	uint32_t map_w = challenge->size[0];
	uint32_t map_d = challenge->size[2];
	if (map_w == 0 || map_w > 512) map_w = 1;
	if (map_d == 0 || map_d > 512) map_d = 1;
	float ground_top = (float)base_level * GBX_BLOCK_HEIGHT - 0.08f;
	float world_w = (float)map_w * GBX_BLOCK_SIZE;
	float world_d = (float)map_d * GBX_BLOCK_SIZE;
	/* Ground plane (grass) over the whole editable map area. */
	{
		V3 a = { 0.0f, ground_top, 0.0f };
		V3 b = { 0.0f, ground_top, world_d };
		V3 c = { world_w, ground_top, world_d };
		V3 d = { world_w, ground_top, 0.0f };
		geo_quad(geo, a, b, c, d, 5);
	}

	for (uint32_t i = 0; i < challenge->block_count; ++i) {
		const GbxBlock *block = &challenge->blocks[i];
		if (block_is_ignored(block->name))
			continue;
		BlockShapeInfo shape;
		block_shape_info(block->name, &shape);
		BlockXf xf;
		build_block_xf(block, shape.sx, shape.sz, &xf);
		float width = (float)shape.sx * GBX_BLOCK_SIZE;
		float depth = (float)shape.sz * GBX_BLOCK_SIZE;
		uint16_t material = block_material(block->name);
		float rise = 0.0f;
		if (block_is_ramp(block->name, &shape, &rise)) {
			float y0 = 0.0f, y1 = rise;
			if (contains_ci(block->name, "Down")) {
				y0 = rise;
				y1 = 0.0f;
			}
			geo_local_ramp(geo, xf, 0.0f, width, 0.0f, depth,
				y0, y1, -GBX_BLOCK_HEIGHT, 2);
		} else {
			geo_local_box(geo, xf, 0.0f, width,
				-GBX_BLOCK_HEIGHT, 0.0f, 0.0f, depth, material);
		}
	}

	if (geo->count == 0) {
		set_error(error, error_size, "map geometry is empty");
		return 0;
	}
	memset(spawn, 0, sizeof(*spawn));
	if (start_block != NULL) {
		BlockXf xf;
		build_block_xf(start_block, start_shape.sx, start_shape.sz, &xf);
		float lx = (float)start_shape.sx * GBX_BLOCK_SIZE * 0.5f;
		float lz = (float)start_shape.sz * GBX_BLOCK_SIZE * 0.5f;
		V3 center = xf_point(xf, lx, 0.0f, lz);
		static const float rotations[4][9] = {
			{ 1, 0, 0, 0, 1, 0, 0, 0, 1 },
			{ 0, 0, -1, 0, 1, 0, 1, 0, 0 },
			{ -1, 0, 0, 0, 1, 0, 0, 0, -1 },
			{ 0, 0, 1, 0, 1, 0, -1, 0, 0 },
		};
		memcpy(spawn->m, rotations[xf.dir & 3], sizeof(spawn->m));
		spawn->t[0] = center.x;
		spawn->t[1] = center.y + SYNTHETIC_VEHICLE_SPAWN_CLEARANCE;
		spawn->t[2] = center.z;
	} else {
		spawn->m[0] = 1.0f;
		spawn->m[4] = 1.0f;
		spawn->m[8] = 1.0f;
		spawn->t[0] = world_w * 0.5f;
		spawn->t[1] = ground_top + SYNTHETIC_VEHICLE_SPAWN_CLEARANCE;
		spawn->t[2] = world_d * 0.5f;
	}
	return 1;
}

/* ---- TMNFTRK1 snapshot writer ------------------------------------------ */

static int build_track_snapshot(
	const Geo *geo, const uint8_t source_sha256[32], Buffer *out)
{
	uint32_t face_count = (uint32_t)geo->count;
	uint32_t vertex_count = face_count * 3;
	if (face_count == 0 || face_count > GBX_MAX_FACES)
		return 0;

	float minx = geo->tris[0].v[0].x, maxx = minx;
	float miny = geo->tris[0].v[0].y, maxy = miny;
	float minz = geo->tris[0].v[0].z, maxz = minz;
	for (size_t t = 0; t < geo->count; ++t) {
		for (int v = 0; v < 3; ++v) {
			const V3 *p = &geo->tris[t].v[v];
			if (p->x < minx) minx = p->x;
			if (p->x > maxx) maxx = p->x;
			if (p->y < miny) miny = p->y;
			if (p->y > maxy) maxy = p->y;
			if (p->z < minz) minz = p->z;
			if (p->z > maxz) maxz = p->z;
		}
	}

	uint32_t counts[TMNF_TRACK_SECTION_COUNT] = {
		2,
		1,
		1,
		vertex_count,
		face_count,
		face_count + 1,
		GBX_MATERIAL_SLOTS,
		GBX_MATERIAL_DATA_COUNT,
		1,
		1,
		1,
		1,
	};
	static const uint32_t strides[TMNF_TRACK_SECTION_COUNT] = {
		0x60, 0x18, 0x38, 12, 0x20, 0x20, 1, 8, 0x14, 0x30, 0x28, 1,
	};
	TmnfTrackSection sections[TMNF_TRACK_SECTION_COUNT];
	uint64_t cursor = GBX_HEADER_SIZE;
	for (uint32_t i = 0; i < TMNF_TRACK_SECTION_COUNT; ++i) {
		cursor = align8_u64(cursor);
		sections[i].offset = cursor;
		sections[i].count = counts[i];
		sections[i].stride = strides[i];
		cursor += (uint64_t)counts[i] * strides[i];
	}
	uint64_t total_size = align8_u64(cursor);
	if (total_size > 0xffffffffu)
		return 0;
	if (!buffer_append_zero(out, (size_t)total_size))
		return 0;
	uint8_t *file = out->data;
	memset(file, 0, (size_t)total_size);

	uint64_t entry_off = sections[TMNF_TRACK_ENTRIES].offset;
	uint64_t surface_off = sections[TMNF_TRACK_SURFACES].offset;
	uint64_t mesh_off = sections[TMNF_TRACK_MESHES].offset;
	uint64_t vertex_off = sections[TMNF_TRACK_VERTICES].offset;
	uint64_t face_off = sections[TMNF_TRACK_FACES].offset;
	uint64_t node_off = sections[TMNF_TRACK_NODES].offset;
	uint64_t material_ids_off = sections[TMNF_TRACK_MATERIAL_IDS].offset;
	uint64_t material_data_off = sections[TMNF_TRACK_MATERIAL_DATA].offset;
	uint64_t pair_off = sections[TMNF_TRACK_COLLISION_PAIRS].offset;
	uint64_t corpus_iso_off = sections[TMNF_TRACK_CORPUS_ISOS].offset;
	uint64_t water_off = sections[TMNF_TRACK_WATER].offset;
	uint64_t water_cells_off = sections[TMNF_TRACK_WATER_CELLS].offset;

	for (uint32_t f = 0; f < face_count; ++f) {
		const GeoTri *tri = &geo->tris[f];
		for (uint32_t v = 0; v < 3; ++v) {
			uint8_t *dst = file + vertex_off +
				(size_t)(f * 3 + v) * 12;
			put_vec3(dst, tri->v[v].x, tri->v[v].y, tri->v[v].z);
		}
		uint8_t *dst = file + face_off + (size_t)f * 0x20;
		put_vec3(dst + 0, tri->normal.x, tri->normal.y, tri->normal.z);
		put_u32(dst + 12, 0);
		put_u32(dst + 16, f * 3 + 0);
		put_u32(dst + 20, f * 3 + 1);
		put_u32(dst + 24, f * 3 + 2);
		uint16_t material = tri->material < GBX_MATERIAL_SLOTS ?
			tri->material : 0;
		put_u16(dst + 28, material);
		put_u16(dst + 30, 0);
	}

	/* Mesh octree: one internal root plus one tight leaf per triangle. */
	{
		float cx = (minx + maxx) * 0.5f;
		float cy = (miny + maxy) * 0.5f;
		float cz = (minz + maxz) * 0.5f;
		float hx = (maxx - minx) * 0.5f + 0.05f;
		float hy = (maxy - miny) * 0.5f + 0.05f;
		float hz = (maxz - minz) * 0.5f + 0.05f;
		uint8_t *root = file + node_off;
		put_u32(root + 0, face_count + 1);
		put_vec3(root + 4, cx, cy, cz);
		put_vec3(root + 16, hx, hy, hz);
		put_u32(root + 28, UINT32_MAX);
	}
	for (uint32_t f = 0; f < face_count; ++f) {
		const GeoTri *tri = &geo->tris[f];
		float lo[3] = { tri->v[0].x, tri->v[0].y, tri->v[0].z };
		float hi[3] = { tri->v[0].x, tri->v[0].y, tri->v[0].z };
		for (int v = 1; v < 3; ++v) {
			const float p[3] = {
				tri->v[v].x, tri->v[v].y, tri->v[v].z
			};
			for (int a = 0; a < 3; ++a) {
				if (p[a] < lo[a]) lo[a] = p[a];
				if (p[a] > hi[a]) hi[a] = p[a];
			}
		}
		uint8_t *node = file + node_off + (size_t)(f + 1) * 0x20;
		put_u32(node + 0, 1);
		put_vec3(node + 4, (lo[0] + hi[0]) * 0.5f,
			(lo[1] + hi[1]) * 0.5f, (lo[2] + hi[2]) * 0.5f);
		put_vec3(node + 16, (hi[0] - lo[0]) * 0.5f + 0.05f,
			(hi[1] - lo[1]) * 0.5f + 0.05f,
			(hi[2] - lo[2]) * 0.5f + 0.05f);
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

	/* Surface with a zeroed physical-material remap (material 0). */
	uint8_t *surface = file + surface_off;
	put_u64(surface + 0, mesh_off);
	put_u64(surface + 8, material_ids_off);
	put_u32(surface + 16, GBX_MATERIAL_SLOTS);
	put_u32(surface + 20, 0);

	/* Static entry + inactive filler. */
	float cx = (minx + maxx) * 0.5f;
	float cy = (miny + maxy) * 0.5f;
	float cz = (minz + maxz) * 0.5f;
	float hx = (maxx - minx) * 0.5f + 0.05f;
	float hy = (maxy - miny) * 0.5f + 0.05f;
	float hz = (maxz - minz) * 0.5f + 0.05f;
	uint8_t *entry = file + entry_off;
	put_u32(entry + 0, 2);
	put_vec3(entry + 4, cx, cy, cz);
	put_vec3(entry + 16, hx, hy, hz);
	put_identity_iso(entry + 28);
	put_u32(entry + 76, 0x80u);
	put_u64(entry + 80, surface_off);
	put_u32(entry + 88, 1);
	put_u32(entry + 92, 1);
	uint8_t *entry2 = file + entry_off + 0x60;
	put_u32(entry2 + 0, 1);
	put_vec3(entry2 + 4, cx, cy, cz);
	put_vec3(entry2 + 16, hx, hy, hz);
	put_identity_iso(entry2 + 28);
	put_u32(entry2 + 76, 0);
	put_u64(entry2 + 80, surface_off);
	put_u32(entry2 + 88, 2);
	put_u32(entry2 + 92, 0);

	/* Physical material table: high grip, no bounce (like synthetic). */
	for (uint32_t i = 0; i < GBX_MATERIAL_DATA_COUNT; ++i) {
		uint8_t *material = file + material_data_off + (size_t)i * 8;
		put_f32(material + 0, 1.0f);
		put_f32(material + 4, 0.0f);
	}
	/* Material-id slots stay zeroed: every face uses physical material 0. */

	/* Collision pair placeholder, corpus location, dry water map. */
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
	(void)material_ids_off;

	uint8_t payload_digest[32];
	sha256_buffer(file + GBX_HEADER_SIZE,
		(size_t)total_size - GBX_HEADER_SIZE, payload_digest);

	uint8_t *header = file;
	memcpy(header + 0, "TMNFTRK1", 8);
	put_u32(header + 8, TMNF_TRACK_VERSION);
	put_u32(header + 12, 0x12345678u);
	put_u32(header + 16, GBX_HEADER_SIZE);
	put_u32(header + 20, TMNF_TRACK_SECTION_COUNT);
	put_u64(header + 24, total_size);
	memcpy(header + 32, TMNF_21126_EXE_SHA256, 32);
	memcpy(header + 64, source_sha256, 32);
	for (uint32_t i = 0; i < TMNF_TRACK_SECTION_COUNT; ++i) {
		uint8_t *dst = header + 96 + (size_t)i * 16;
		put_u64(dst + 0, sections[i].offset);
		put_u32(dst + 8, sections[i].count);
		put_u32(dst + 12, sections[i].stride);
	}
	memcpy(header + 288, payload_digest, 32);
	memset(header + 320, 0, 16);
	return 1;
}

/* ---- filesystem helpers ------------------------------------------------ */

static int ensure_directory(const char *path)
{
#if defined(_WIN32)
	DWORD attributes = GetFileAttributesA(path);
	if (attributes != INVALID_FILE_ATTRIBUTES &&
		(attributes & FILE_ATTRIBUTE_DIRECTORY) != 0)
		return 1;
	if (CreateDirectoryA(path, NULL))
		return 1;
	return GetLastError() == ERROR_ALREADY_EXISTS &&
		(GetFileAttributesA(path) & FILE_ATTRIBUTE_DIRECTORY) != 0;
#else
	(void)path;
	return 0;
#endif
}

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

static int read_file_bytes(const char *path, uint8_t **out, size_t *out_size)
{
	FILE *file = fopen(path, "rb");
	if (file == NULL)
		return 0;
	if (fseek(file, 0, SEEK_END) != 0) {
		fclose(file);
		return 0;
	}
	long length = ftell(file);
	if (length <= 0 || length > 64 * 1024 * 1024) {
		fclose(file);
		return 0;
	}
	if (fseek(file, 0, SEEK_SET) != 0) {
		fclose(file);
		return 0;
	}
	uint8_t *data = malloc((size_t)length);
	if (data == NULL) {
		fclose(file);
		return 0;
	}
	size_t got = fread(data, 1, (size_t)length, file);
	fclose(file);
	if (got != (size_t)length) {
		free(data);
		return 0;
	}
	*out = data;
	*out_size = got;
	return 1;
}

static void hash_to_hex(const uint8_t digest[32], char out[65])
{
	static const char digits[] = "0123456789abcdef";
	for (uint32_t i = 0; i < 32; ++i) {
		out[i * 2] = digits[digest[i] >> 4];
		out[i * 2 + 1] = digits[digest[i] & 15];
	}
	out[64] = '\0';
}

/* ---- public API -------------------------------------------------------- */

int GbxMap_Load(
	const char *map_path,
	const char *asset_dir,
	const char *base_vehicle_path,
	GbxMap *out,
	char *error_buffer,
	size_t error_buffer_size)
{
	if (map_path == NULL || asset_dir == NULL ||
		base_vehicle_path == NULL || out == NULL) {
		set_error(error_buffer, error_buffer_size, "invalid map loader arguments");
		return 0;
	}
	memset(out, 0, sizeof(*out));
	uint8_t *file = NULL;
	size_t file_size = 0;
	if (!gbx_read_file(map_path, &file, &file_size,
			error_buffer, error_buffer_size))
		return 0;
	GbxChallenge challenge;
	memset(&challenge, 0, sizeof(challenge));
	uint8_t source_sha256[32];
	if (!gbx_parse_challenge(file, file_size, &challenge,
			source_sha256, error_buffer, error_buffer_size)) {
		free(file);
		return 0;
	}
	free(file);

	Geo geo = { 0 };
	GmIso4 spawn;
	memset(&spawn, 0, sizeof(spawn));
	int ok = build_map_geometry(&challenge, &geo, &spawn,
		error_buffer, error_buffer_size);
	if (!ok) {
		free(geo.tris);
		free(challenge.blocks);
		return 0;
	}

	Buffer snapshot = { 0 };
	if (!build_track_snapshot(&geo, source_sha256, &snapshot)) {
		set_error(error_buffer, error_buffer_size,
			"failed to build track snapshot");
		free(geo.tris);
		free(challenge.blocks);
		return 0;
	}

	char maps_dir[GBX_PATH_CAPACITY];
	if (!join_path(maps_dir, sizeof(maps_dir), asset_dir, "maps") ||
		!ensure_directory(maps_dir)) {
		set_error(error_buffer, error_buffer_size,
			"cannot create converted map directory");
		free(geo.tris);
		free(challenge.blocks);
		free(snapshot.data);
		return 0;
	}
	char hex[65];
	hash_to_hex(source_sha256, hex);
	char filename[96];
	snprintf(filename, sizeof(filename), "%s.tmnftrack", hex);
	char track_path[GBX_PATH_CAPACITY];
	char vehicle_filename[96];
	snprintf(vehicle_filename, sizeof(vehicle_filename),
		"%s.tmnfvehicle", hex);
	char vehicle_path[GBX_PATH_CAPACITY];
	if (!join_path(track_path, sizeof(track_path), maps_dir, filename) ||
		!join_path(vehicle_path, sizeof(vehicle_path), maps_dir,
			vehicle_filename)) {
		set_error(error_buffer, error_buffer_size,
			"converted map path is too long");
		free(geo.tris);
		free(challenge.blocks);
		free(snapshot.data);
		return 0;
	}
	if (!write_file_bytes(track_path, snapshot.data, snapshot.size)) {
		set_error(error_buffer, error_buffer_size,
			"cannot write converted track snapshot");
		free(geo.tris);
		free(challenge.blocks);
		free(snapshot.data);
		return 0;
	}

	/* The synthetic vehicle snapshot carries the track hash it was built
	 * for; bind a copy to this map's source hash so World_Create accepts it. */
	uint8_t *vehicle = NULL;
	size_t vehicle_size = 0;
	int vehicle_ok = read_file_bytes(
		base_vehicle_path, &vehicle, &vehicle_size) &&
		vehicle_size >= 320 &&
		memcmp(vehicle, "TMNFM6G1", 8) == 0;
	if (vehicle_ok) {
		memcpy(vehicle + 288, source_sha256, 32);
		vehicle_ok = write_file_bytes(vehicle_path, vehicle, vehicle_size);
	}
	free(vehicle);
	if (!vehicle_ok) {
		set_error(error_buffer, error_buffer_size,
			"cannot bind vehicle snapshot to map");
		free(geo.tris);
		free(challenge.blocks);
		free(snapshot.data);
		return 0;
	}

	TmnfTrack *track = TmnfTrack_Load(track_path, source_sha256);
	out->track = track;
	snprintf(out->vehicle_path, sizeof(out->vehicle_path), "%s",
		vehicle_path);
	out->spawn = spawn;
	snprintf(out->map_name, sizeof(out->map_name), "%s",
		challenge.map_name[0] != '\0' ? challenge.map_name : "GBX Map");
	out->block_count = challenge.block_count;
	out->face_count = (uint32_t)geo.count;

	free(geo.tris);
	free(challenge.blocks);
	free(snapshot.data);
	return 1;
}

void GbxMap_Unload(GbxMap *map)
{
	if (map == NULL)
		return;
	if (map->track != NULL)
		TmnfTrack_Unload(map->track);
	memset(map, 0, sizeof(*map));
}
