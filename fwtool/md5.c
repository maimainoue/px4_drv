// md5.c
//
// MD5 (RFC 1321) の小さな実装。DT181 の validation はアプリ内ファイルの
// MD5 で決まるため、fwtool で計算できる必要がある。

#include <string.h>

#include "md5.h"

static const uint32_t md5_k[64] = {
	0xd76aa478, 0xe8c7b756, 0x242070db, 0xc1bdceee, 0xf57c0faf, 0x4787c62a, 0xa8304613, 0xfd469501,
	0x698098d8, 0x8b44f7af, 0xffff5bb1, 0x895cd7be, 0x6b901122, 0xfd987193, 0xa679438e, 0x49b40821,
	0xf61e2562, 0xc040b340, 0x265e5a51, 0xe9b6c7aa, 0xd62f105d, 0x02441453, 0xd8a1e681, 0xe7d3fbc8,
	0x21e1cde6, 0xc33707d6, 0xf4d50d87, 0x455a14ed, 0xa9e3e905, 0xfcefa3f8, 0x676f02d9, 0x8d2a4c8a,
	0xfffa3942, 0x8771f681, 0x6d9d6122, 0xfde5380c, 0xa4beea44, 0x4bdecfa9, 0xf6bb4b60, 0xbebfbc70,
	0x289b7ec6, 0xeaa127fa, 0xd4ef3085, 0x04881d05, 0xd9d4d039, 0xe6db99e5, 0x1fa27cf8, 0xc4ac5665,
	0xf4292244, 0x432aff97, 0xab9423a7, 0xfc93a039, 0x655b59c3, 0x8f0ccc92, 0xffeff47d, 0x85845dd1,
	0x6fa87e4f, 0xfe2ce6e0, 0xa3014314, 0x4e0811a1, 0xf7537e82, 0xbd3af235, 0x2ad7d2bb, 0xeb86d391
};

static const uint8_t md5_s[64] = {
	7, 12, 17, 22, 7, 12, 17, 22, 7, 12, 17, 22, 7, 12, 17, 22,
	5, 9, 14, 20, 5, 9, 14, 20, 5, 9, 14, 20, 5, 9, 14, 20,
	4, 11, 16, 23, 4, 11, 16, 23, 4, 11, 16, 23, 4, 11, 16, 23,
	6, 10, 15, 21, 6, 10, 15, 21, 6, 10, 15, 21, 6, 10, 15, 21
};

#define ROTL32(x, n)	(((x) << (n)) | ((x) >> (32 - (n))))

static void md5_block(struct md5_ctx *s, const uint8_t *p)
{
	uint32_t m[16], a, b, c, d, f;
	int i, g;

	for (i = 0; i < 16; i++)
		m[i] = (uint32_t)p[i * 4] | (uint32_t)p[i * 4 + 1] << 8 | (uint32_t)p[i * 4 + 2] << 16 | (uint32_t)p[i * 4 + 3] << 24;

	a = s->a; b = s->b; c = s->c; d = s->d;
	for (i = 0; i < 64; i++) {
		if (i < 16) {
			f = (b & c) | (~b & d);
			g = i;
		} else if (i < 32) {
			f = (d & b) | (~d & c);
			g = (5 * i + 1) & 15;
		} else if (i < 48) {
			f = b ^ c ^ d;
			g = (3 * i + 5) & 15;
		} else {
			f = c ^ (b | ~d);
			g = (7 * i) & 15;
		}
		f += a + md5_k[i] + m[g];
		a = d; d = c; c = b;
		b += ROTL32(f, md5_s[i]);
	}
	s->a += a; s->b += b; s->c += c; s->d += d;
}

void md5_init(struct md5_ctx *s)
{
	s->a = 0x67452301;
	s->b = 0xefcdab89;
	s->c = 0x98badcfe;
	s->d = 0x10325476;
	s->len = 0;
	s->fill = 0;
}

void md5_update(struct md5_ctx *s, const void *data, size_t n)
{
	const uint8_t *p = (const uint8_t *)data;

	s->len += n;
	while (n) {
		size_t k = 64 - s->fill;

		if (k > n)
			k = n;
		memcpy(s->buf + s->fill, p, k);
		s->fill += k;
		p += k;
		n -= k;
		if (s->fill == 64) {
			md5_block(s, s->buf);
			s->fill = 0;
		}
	}
}

void md5_final(struct md5_ctx *s, uint8_t digest[16])
{
	uint64_t bits = s->len * 8;
	uint8_t pad = 0x80, zero = 0, lenbuf[8];
	uint32_t h[4];
	int i;

	md5_update(s, &pad, 1);
	while (s->fill != 56)
		md5_update(s, &zero, 1);
	for (i = 0; i < 8; i++)
		lenbuf[i] = (uint8_t)(bits >> (i * 8));
	md5_update(s, lenbuf, 8);

	h[0] = s->a; h[1] = s->b; h[2] = s->c; h[3] = s->d;
	for (i = 0; i < 4; i++) {
		digest[i * 4] = (uint8_t)h[i];
		digest[i * 4 + 1] = (uint8_t)(h[i] >> 8);
		digest[i * 4 + 2] = (uint8_t)(h[i] >> 16);
		digest[i * 4 + 3] = (uint8_t)(h[i] >> 24);
	}
}

void md5_calc(const void *data, size_t size, uint8_t digest[16])
{
	struct md5_ctx s;

	md5_init(&s);
	md5_update(&s, data, size);
	md5_final(&s, digest);
}
