// SPDX-License-Identifier: GPL-2.0-only
/*
 * dt181_ts.c - PIX-DT181-PU0 の TS ストリームの復号 (dt181_ts.h)
 */

#include "dt181_ts.h"

#include "ts_sync.h"

/* マーカーパケットの目印 (先頭 7 バイトと、その直後の 16 バイト) */
static const u8 marker_head[7] = { 0x47, 0x00, 0x00, 0x20, 0xb7, 0x02, 0xb5 };
static const u8 ts_magic[16] = { 0x61, 0xdd, 0x3c, 0x35, 0xee, 0xd8, 0x46, 0xb9,
				 0x87, 0x12, 0xd6, 0xdd, 0x21, 0x08, 0xbe, 0xb3 };

static u16 be16(const u8 *p)
{
	return (u16)(((u16)p[0] << 8) | p[1]);
}

static u32 be32(const u8 *p)
{
	return ((u32)p[0] << 24) | ((u32)p[1] << 16) | ((u32)p[2] << 8) | p[3];
}

int dt181_ts_init(struct dt181_tsdec *dec, const u8 *context, size_t context_len,
		  dt181_ts_sink_fn sink, void *sink_priv)
{
	if (context_len != 32)
		return -EINVAL;
	memset(dec, 0, sizeof(*dec));
	dec->sink = sink;
	dec->sink_priv = sink_priv;
	dt181_aes_encrypt_block(context + 16, context, dec->encrypted_kk);
	return 0;
}

/* マーカーパケットの処理 */
static int ts_marker(struct dt181_tsdec *dec, const u8 *p)
{
	dec->stats.markers++;
	if ((p[7] & 0xf0) == 0xf0) {
		/* 鍵テーブルのフラグメント */
		int index = be16(p + 26);
		int last = be16(p + 28);
		int total, count, i;
		u32 count_raw;
		u8 kk[16];
		struct dt181_ctr ctr;
		int rc;

		if (last >= DT181_TS_FRAGMENT_LIMIT || index > last)
			return -EPROTO;
		if (index == 0) {
			dec->fragment = last;
			dec->next_fragment = 0;
		}
		if (index != dec->next_fragment || last != dec->fragment)
			return -EPROTO;
		memcpy(dec->table + index * 158, p + 30, 158);
		dec->next_fragment++;
		if (index != last)
			return 0;
		total = (last + 1) * 158;
		/*
		 * count は機器から届く値。符号付きで受けると 0x80000000 以上が負になり、
		 * 下の上限の検査を両方すり抜けて、CTR の長さ ((size_t)count * 32) が巨大になる。
		 * 符号なしのまま範囲を確かめてから int へ移す。
		 */
		count_raw = be32(dec->table);
		if (count_raw > (u32)DT181_TS_KEY_LIMIT || 36 + count_raw * 32 > (u32)total)
			return -EPROTO;
		count = (int)count_raw;
		/* kk = encrypted_kk をテーブル先頭側の鍵で復号したもの */
		dt181_aes_decrypt_block(dec->table + 4, dec->encrypted_kk, kk);
		rc = dt181_ctr_init(&ctr, kk, dec->table + 20, 16);
		if (rc)
			return rc;
		dt181_ctr_apply(&ctr, dec->table + 36, (size_t)count * 32);
		/* 今のテーブルは「前のテーブル」として残す */
		memcpy(dec->prev_key_ids, dec->key_ids, sizeof(dec->key_ids));
		memcpy(dec->prev_keys, dec->keys, sizeof(dec->keys));
		dec->prev_key_count = dec->key_count;
		memset(dec->key_ids, 0, sizeof(dec->key_ids));
		memset(dec->keys, 0, sizeof(dec->keys));
		for (i = 0; i < count; i++) {
			memcpy(dec->key_ids[i], dec->table + 36 + i * 32, 16);
			memcpy(dec->keys[i], dec->table + 52 + i * 32, 16);
		}
		dec->key_count = count;
		dec->stats.key_tables++;
		memset(dec->table, 0, sizeof(dec->table));
		return 0;
	}
	/* 鍵の切替: p+40 の鍵 ID と p+56 の IV で CTR を張り直す */
	{
		const u8 *key = NULL;
		int i, rc;

		for (i = 0; i < dec->key_count; i++)
			if (!memcmp(dec->key_ids[i], p + 40, 16)) {
				key = dec->keys[i];
				break;
			}
		if (!key)
			for (i = 0; i < dec->prev_key_count; i++)
				if (!memcmp(dec->prev_key_ids[i], p + 40, 16)) {
					key = dec->prev_keys[i];
					dec->stats.previous_key_uses++;
					break;
				}
		if (!key) {
			dec->active = false;
			return -ENOKEY;
		}
		rc = dt181_ctr_init(&dec->ctr, key, p + 56, 16);
		if (rc)
			return rc;
		dec->active = true;
		dec->stats.iv_updates++;
		return 0;
	}
}

static int ts_feed_part(struct dt181_tsdec *dec, const u8 *data, size_t len)
{
	size_t off = 0;

	if (dec->buffer_len + len > sizeof(dec->buffer))
		return -ENOSPC;
	memcpy(dec->buffer + dec->buffer_len, data, len);
	dec->buffer_len += len;
	while (dec->buffer_len - off >= DT181_TS_PACKET_SIZE) {
		u8 *packet = dec->buffer + off;

		if (!px4_ts_has_plain_sync(packet[0])) {
			/*
			 * 同期の取り直し: 残り全体の中で、188 間隔で 0x47 が
			 * 3 つ並ぶ場所を探す。走査は残り全体に対して行う。
			 * パケット (188 バイト) の範囲だけで探すと、i+376 の
			 * 参照が範囲外になる (最初の Go 移植で踏んだ不具合で、
			 * 修正済みの Go と C の意味に合わせる)。
			 */
			const u8 *rest = dec->buffer + off;
			size_t rest_len = dec->buffer_len - off;
			size_t i = 1;

			while (i + 376 < rest_len) {
				if (px4_ts_has_plain_sync(rest[i]) &&
				    px4_ts_has_plain_sync(rest[i + 188]) &&
				    px4_ts_has_plain_sync(rest[i + 376]))
					break;
				i++;
			}
			if (i + 376 >= rest_len)
				i = rest_len > 376 ? rest_len - 376 : 0;
			dec->stats.resync += i;
			dec->active = false;
			off += i;
			if (dec->buffer_len - off < 564)
				break;
			continue;
		}
		dec->stats.input++;
		off += DT181_TS_PACKET_SIZE;
		if (!memcmp(packet, marker_head, 7) && !memcmp(packet + 8, ts_magic, 16)) {
			int rc = ts_marker(dec, packet);

			if (rc)
				return rc;
			continue;
		}
		if ((packet[3] >> 6) == 1) {
			if (!dec->active) {
				dec->stats.waiting++;
				continue;
			}
			dt181_ctr_apply(&dec->ctr, packet + 4, DT181_TS_PACKET_SIZE - 4);
			packet[3] &= 0x3f;
		}
		if (dec->sink) {
			int rc = dec->sink(dec->sink_priv, packet, DT181_TS_PACKET_SIZE);

			if (rc)
				return rc;
		}
		dec->stats.output++;
	}
	if (off) {
		memmove(dec->buffer, dec->buffer + off, dec->buffer_len - off);
		dec->buffer_len -= off;
	}
	return 0;
}

int dt181_ts_feed(struct dt181_tsdec *dec, const u8 *data, size_t len)
{
	if (dec->failed)
		return dec->failed_err;
	while (len > 0) {
		size_t take = len > DT181_TS_CHUNK_MAX ? DT181_TS_CHUNK_MAX : len;
		int rc = ts_feed_part(dec, data, take);

		if (rc) {
			dec->failed = true;
			dec->failed_err = rc;
			return rc;
		}
		data += take;
		len -= take;
	}
	return 0;
}
