// SPDX-License-Identifier: GPL-2.0-only
/*
 * hz2w_auth.c - チューナー直接 I2C の認証の計算 (hz2w_auth.h を参照)
 *
 * この計算式は、musemugi1980/rechz2w の internal/tenbyte (MIT) による。
 *
 * MIT License
 * Copyright (c) 2026 musemugi1980
 * Permission is hereby granted, free of charge, to any person obtaining a copy of this software and
 * associated documentation files (the "Software"), to deal in the Software without restriction, including
 * without limitation the rights to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
 * copies of the Software, and to permit persons to whom the Software is furnished to do so, subject to the
 * following conditions: The above copyright notice and this permission notice shall be included in all
 * copies or substantial portions of the Software. THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY
 * KIND, EXPRESS OR IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY, FITNESS FOR A
 * PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR
 * ANY CLAIM, DAMAGES OR OTHER LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
 * OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE SOFTWARE.
 */
#include "hz2w_auth.h"

/* 固定の 8 バイトの定数 K。チューナー 0 と 1、解除と選局のどれでも同じ。 */
static const u8 auth_k[8] = { 0xb3, 0x17, 0x5a, 0xc6, 0x0d, 0xe2, 0x49, 0xf8 };

static u32 load_be32(const u8 *p)
{
	return ((u32)p[0] << 24) | ((u32)p[1] << 16) | ((u32)p[2] << 8) | p[3];
}

static void store_be32(u8 *p, u32 v)
{
	p[0] = (u8)(v >> 24);
	p[1] = (u8)(v >> 16);
	p[2] = (u8)(v >> 8);
	p[3] = (u8)v;
}

/*
 * 問い t のニブルを並べ替えた 2 つの 32 ビット値 x、z を作り、定数 K との XOR を 2 段で重ねる。
 * 各ニブルの行き先は、mtvManager.exe の FUN_00510920 の逐次の置き換えと同じ。
 */
void hz2w_auth_response(const u8 challenge[HZ2W_AUTH_CHALLENGE_SIZE], u8 response[HZ2W_AUTH_RESPONSE_SIZE])
{
	const u32 t = load_be32(challenge);
	u32 x = t, z = t, y;
	u32 k1, k2, v1, v2, w1, w2;
	u8 mid[8];
	u8 swapped[8];

	/* x の下位 2 バイト: 右シフトで拾う */
	y = t >> 12;
	x = ((t >> 4) & 0xfffff0f0) | (y & 0x00000f0f);
	y >>= 4;
	x = (x & 0xffff0fff) | (y & 0x0000f000);

	/* x の上位 2 バイト: 左シフトで拾う */
	y = t << 4;
	x = (x & 0x0fffffff) | (y & 0xf0000000);
	y <<= 4;
	x = (x & 0xf0ffffff) | (y & 0x0f000000);
	y <<= 8;
	x = (x & 0xff00ffff) | (y & 0x00ff0000);

	/* z の上位側: 左シフトで拾う */
	y = t << 4;
	z = (z & 0xffffff0f) | (y & 0x000000f0);
	y <<= 4;
	z = (z & 0xfff0ffff) | (y & 0x000f0000);
	y <<= 4;
	z = (z & 0x0fffffff) | (y & 0xf0000000);
	y <<= 8;
	z = (z & 0xf0ffffff) | (y & 0x0f000000);

	/* z の下位側: 右シフトで拾う */
	y = t >> 8;
	z = (z & 0xff0fffff) | (y & 0x00f00000);
	y >>= 8;
	z = (z & 0xfffff0ff) | (y & 0x00000f00);
	y >>= 4;
	z = (z & 0xfffffff0) | (y & 0x0000000f);

	/* 1 段目: 定数 K との XOR */
	k1 = load_be32(&auth_k[0]);
	k2 = load_be32(&auth_k[4]);
	v1 = k1 ^ x;
	v2 = k2 ^ z;
	store_be32(&mid[0], v1);
	store_be32(&mid[4], v2);

	/* 2 段目: 1 段目の出力のバイトを入れ替えて、x、z とクロスで XOR する */
	swapped[0] = mid[2];
	swapped[1] = mid[3];
	swapped[2] = mid[0];
	swapped[3] = mid[1];
	swapped[4] = mid[5];
	swapped[5] = mid[4];
	swapped[6] = mid[7];
	swapped[7] = mid[6];
	w1 = z ^ load_be32(&swapped[0]);
	w2 = x ^ load_be32(&swapped[4]);
	store_be32(&response[0], w1);
	store_be32(&response[4], w2);
}
