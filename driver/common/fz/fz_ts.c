/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * fz_ts.c - GV-MVP/FZ 系の TS 復号 (fz_ts.h)
 *
 * AES は dth11_crypto の 1 ブロック処理を使う。
 */
#include "fz_ts.h"

#include "dth11_crypto.h"

/* 復号の固定 IV (PROTOCOL.md の付録 C) */
static const u8 fz_ts_iv[16] = {
	0xec, 0x8f, 0x4b, 0x6a, 0xd9, 0x2a, 0x36, 0x89,
	0x2b, 0xdf, 0xb6, 0x18, 0xfc, 0x25, 0x5e, 0xfc,
};

bool fz_ts_decrypt_packet(const u8 contents_key[16], u8 pkt[188])
{
	struct dth11_aes aes;
	u8 last_ct[16];
	u8 ks[16];
	size_t off, plen, cbc_len, i;
	int adapt;

	if (pkt[0] != 0x47)
		return false;
	if (((pkt[3] >> 6) & 0x03) == 0)
		return false;
	adapt = (pkt[3] >> 4) & 0x03;
	if (adapt == 0x02)
		return false;
	off = 4;
	if (adapt == 0x03)
		off = 5 + pkt[4];
	if (off >= 188)
		return false;
	plen = 188 - off;
	cbc_len = plen & ~(size_t)0x0f;
	/* 端数の鍵ストリームは最終暗号ブロックから作るため、復号で
	 * 上書きする前に写しておく */
	if (cbc_len > 0)
		memcpy(last_ct, pkt + off + cbc_len - 16, 16);
	else
		memcpy(last_ct, fz_ts_iv, 16);
	dth11_aes_set_key(&aes, contents_key);
	if (cbc_len > 0) {
		u8 prev[16];

		memcpy(prev, fz_ts_iv, 16);
		for (i = 0; i < cbc_len; i += 16) {
			u8 in[16];
			int j;

			memcpy(in, pkt + off + i, 16);
			dth11_aes_decrypt_block(&aes, in, pkt + off + i);
			for (j = 0; j < 16; j++)
				pkt[off + i + j] = (u8)(pkt[off + i + j] ^ prev[j]);
			memcpy(prev, in, 16);
		}
	}
	if (plen > cbc_len) {
		dth11_aes_encrypt_block(&aes, last_ct, ks);
		for (i = 0; i < plen - cbc_len; i++)
			pkt[off + cbc_len + i] = (u8)(pkt[off + cbc_len + i] ^ ks[i]);
	}
	pkt[3] = (u8)(pkt[3] & ~0xc0);
	return true;
}
