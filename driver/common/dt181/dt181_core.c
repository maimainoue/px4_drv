// SPDX-License-Identifier: GPL-2.0-only
/*
 * dt181_core.c - PIX-DT181-PU0 の共通層 (dt181_core.h)
 *
 * バイト列と手順は recpixy (実機確認 2026-12-18) と pix-userland の protocol.c の
 * 観察による。暗号部品は dt181_crypto.c、TS の復号は dt181_ts.c。
 */

#include "dt181_core.h"
#include "dt181_crypto.h"

/* ---- バルク転送の薄い包み ---- */

static int bulk_out_full(struct dt181_dev *dev, u8 ep, const void *buf, size_t len, u32 timeout_ms)
{
	int rc = dev->ops->bulk_out(dev->priv, ep, buf, len, timeout_ms);

	if (rc < 0)
		return rc;
	if ((size_t)rc != len)
		return -EIO; /* 短い書き込みは成功として扱わない */
	return 0;
}

static int bulk_in_read(struct dt181_dev *dev, u8 ep, void *buf, size_t len, u32 timeout_ms)
{
	return dev->ops->bulk_in(dev->priv, ep, buf, len, timeout_ms);
}

static void sleep_ms(struct dt181_dev *dev, unsigned int ms)
{
	if (dev->ops->msleep)
		dev->ops->msleep(dev->priv, ms);
}

static int rand_bytes(struct dt181_dev *dev, void *buf, size_t len)
{
	if (!dev->ops->rand)
		return -ENOTSUP;
	return dev->ops->rand(dev->priv, buf, len);
}

/* ---- FX2 制御 (EP1) ---- */

/*
 * FX2 制御コマンドを 1 回往復させる。要求は [op, seq, param LE32, payload...] で
 * payload は 122 バイトまで。応答は 64 バイトで、応答[1] が連番と一致すること。
 * check が真なら応答[0] != 0 をエラーにする。戻り値は応答の長さまたは -errno で、
 * resp は呼び出し側の 64 バイト以上の領域。
 */
static int dt181_fx(struct dt181_dev *dev, u8 op, u32 param, const u8 *payload, size_t len,
		    bool check, u8 *resp)
{
	u8 req[6 + 122];
	int rc, n;

	if (len > 122)
		return -EINVAL;
	req[0] = op;
	dev->fxseq++;
	req[1] = dev->fxseq;
	req[2] = (u8)param;
	req[3] = (u8)(param >> 8);
	req[4] = (u8)(param >> 16);
	req[5] = (u8)(param >> 24);
	if (len)
		memcpy(req + 6, payload, len);
	rc = bulk_out_full(dev, DT181_EP_FX2_OUT, req, 6 + len, 2000);
	if (rc)
		return rc;
	n = bulk_in_read(dev, DT181_EP_FX2_IN, resp, 64, 2000);
	if (n < 0)
		return n;
	if (n < 6 || resp[1] != dev->fxseq)
		return -EPROTO;
	if (check && resp[0] != 0)
		return -EIO;
	return n;
}

/* ステータスだけを見る fx */
static int fx_simple(struct dt181_dev *dev, u8 op, u32 param, const u8 *payload, size_t len)
{
	u8 resp[64];
	int n = dt181_fx(dev, op, param, payload, len, true, resp);

	return n < 0 ? n : 0;
}

static int gpio_read(struct dt181_dev *dev, u8 g[2])
{
	u8 resp[64];
	int n = dt181_fx(dev, 7, 0, NULL, 0, true, resp);

	if (n < 0)
		return n;
	if (n < 8)
		return -EPROTO;
	g[0] = resp[6];
	g[1] = resp[7];
	return 0;
}

static int gpio_write(struct dt181_dev *dev, const u8 g[2])
{
	u8 resp[64];
	int n = dt181_fx(dev, 7, 2, g, 2, true, resp);

	return n < 0 ? n : 0;
}

/* ---- ビット展開 ---- */

void dt181_expand_chunk(u8 *out, const u8 *src, size_t len)
{
	size_t i;
	int bit;

	for (i = 0; i < len; i++) {
		for (bit = 0; bit < 8; bit++) {
			u8 v = (u8)((src[i] >> bit) & 1);

			out[16 * i + 2 * bit] = v;
			out[16 * i + 2 * bit + 1] = (u8)(v | 2);
		}
	}
}

/* ---- 電源と FPGA 投入 ---- */

int dt181_power(struct dt181_dev *dev, const u8 *fw, size_t len)
{
	static const u8 zero1[1] = { 0 };
	static const u8 one1[1] = { 1 };
	u8 g[2];
	size_t off, chunk;
	int rc;

	if (len != DT181_FPGA_SIZE)
		return -EINVAL;
	rc = fx_simple(dev, 2, 1, zero1, 1);
	if (rc)
		return rc;
	rc = fx_simple(dev, 9, 0, NULL, 0);
	if (rc)
		return rc;
	rc = gpio_read(dev, g);
	if (rc)
		return rc;
	g[1] &= 0x74;
	rc = gpio_write(dev, g);
	if (rc)
		return rc;
	sleep_ms(dev, 200);
	g[1] |= 8;
	rc = gpio_write(dev, g);
	if (rc)
		return rc;
	sleep_ms(dev, 5);
	g[0] |= 1;
	rc = gpio_write(dev, g);
	if (rc)
		return rc;
	sleep_ms(dev, 15);
	rc = fx_simple(dev, 8, 0, NULL, 0);
	if (rc)
		return rc;
	rc = fx_simple(dev, 10, 0, NULL, 0);
	if (rc)
		return rc;
	/*
	 * ビット展開しながら EP 0x08 へ流す。チャンクは確認済み実装と同じ
	 * len>>4 バイトで、展開自体は 1024 バイトずつ作業領域へ広げて送る
	 * (展開が入力 1 バイト単位で完結するため、ワイヤ上のバイト列は変わらない)。
	 */
	chunk = len >> 4;
	for (off = 0; off < len;) {
		size_t take = chunk, pos;

		if (len - off < take)
			take = len - off;
		for (pos = 0; pos < take;) {
			size_t sub = take - pos;
			int wrc;

			if (sub > sizeof(dev->expand_buf) / 16)
				sub = sizeof(dev->expand_buf) / 16;
			dt181_expand_chunk(dev->expand_buf, fw + off + pos, sub);
			wrc = bulk_out_full(dev, DT181_EP_FPGA_OUT, dev->expand_buf, sub * 16, 20000);
			if (wrc)
				return wrc;
			pos += sub;
		}
		off += take;
	}
	rc = fx_simple(dev, 11, 0, NULL, 0);
	if (rc)
		return rc;
	rc = fx_simple(dev, 12, 1, one1, 1);
	if (rc)
		return rc;
	rc = gpio_read(dev, g);
	if (rc)
		return rc;
	sleep_ms(dev, 50);
	g[1] |= 3;
	rc = gpio_write(dev, g);
	if (rc)
		return rc;
	rc = gpio_read(dev, g);
	if (rc)
		return rc;
	g[1] |= 0x80;
	rc = gpio_write(dev, g);
	if (rc)
		return rc;
	rc = fx_simple(dev, 9, 0, NULL, 0);
	if (rc)
		return rc;
	dev->powered = true;
	return 0;
}

/* セッション鍵と連番、CTR の状態、トークンを一括して破棄する (ローカル側の状態のみ) */
static void dt181_wipe_session(struct dt181_dev *dev)
{
	memset(dev->key, 0, sizeof(dev->key));
	memset(dev->tx, 0, sizeof(dev->tx));
	memset(dev->rx, 0, sizeof(dev->rx));
	memset(dev->token, 0, sizeof(dev->token));
	dev->streaming = false;
}

int dt181_shutdown(struct dt181_dev *dev)
{
	static const u8 zero1[1] = { 0 };
	static const u8 masks[3] = { 0x7f, 0xfd, 0xfe };
	u8 g[2];
	int rc = 0, i, grc;

	if (dev->streaming) {
		grc = dt181_stop(dev);
		if (grc)
			rc = grc;
	}
	if (!dev->powered) {
		dt181_wipe_session(dev);
		return rc;
	}
	dev->powered = false;
	grc = gpio_read(dev, g);
	if (grc) {
		/*
		 * 機器へ届かなくても、セッション鍵などのローカル状態は破棄する。
		 * 切断時は SetAvailability(false) が先に進むため、ここを通らないと
		 * 鍵が残り続ける。戻り値は元のエラーを保持する。
		 */
		dt181_wipe_session(dev);
		return grc;
	}
	for (i = 0; i < 3; i++) {
		g[1] &= masks[i];
		grc = gpio_write(dev, g);
		if (grc)
			rc = grc;
	}
	sleep_ms(dev, 15);
	g[0] &= 0xfe;
	grc = gpio_write(dev, g);
	if (grc)
		rc = grc;
	sleep_ms(dev, 5);
	g[1] &= 0xf7;
	grc = gpio_write(dev, g);
	if (grc)
		rc = grc;
	grc = fx_simple(dev, 12, 1, zero1, 1);
	if (grc)
		rc = grc;
	dt181_wipe_session(dev);
	return rc;
}

/* ---- FPGA コマンドチャンネル (EP 0x08 / 0x86) ---- */

int dt181_command(struct dt181_dev *dev, u8 op, const u8 *payload, size_t len, u8 flags,
		  u8 *out, size_t out_cap, size_t *out_len)
{
	u8 b[DT181_CMD_PACKET_MAX];
	u8 resp[DT181_CMD_PACKET_MAX];
	size_t off, length, roff, got;
	u8 sum;
	int rc, n;

	/*
	 * FPGA が未構成の状態でコマンドパケットを送ると、FX2 のエンドポイントが
	 * 詰まって後のビットストリーム投入がタイムアウトし、回復には USB リセット
	 * か抜き差しが要る (実機確認)。電源投入が完了していないときは、
	 * ここで転送を一切送らずに断る。
	 */
	if (!dev->powered)
		return -ENODEV;
	if (len > DT181_CMD_PAYLOAD_MAX)
		return -EINVAL;
	off = (flags & DT181_CMD_FLAG_NONCE) ? 18 : 2;
	memset(b, 0, sizeof(b));
	b[0] = flags;
	if (flags & DT181_CMD_FLAG_NONCE) {
		rc = rand_bytes(dev, dev->tx, 16);
		if (rc)
			return rc;
		memcpy(b + 1, dev->tx, 16);
	}
	dev->seq++;
	b[off - 1] = dev->seq;
	b[off] = op;
	b[off + 1] = (u8)len;
	b[off + 2] = (u8)(len >> 8);
	b[off + 3] = (u8)(len >> 16);
	b[off + 4] = (u8)(len >> 24);
	sum = 0;
	{
		size_t i;

		for (i = 0; i < off + 5; i++)
			sum = (u8)(sum + b[i]);
	}
	b[off + 5] = sum;
	if (len)
		memcpy(b + off + 6, payload, len);
	length = off + 6 + len;
	if (flags & DT181_CMD_FLAG_ENCRYPT) {
		struct dt181_ctr ctr;

		if (length < off + 16) {
			/* 暗号化する範囲は最低 16 バイト。足りない分は乱数で埋める */
			rc = rand_bytes(dev, b + length, off + 16 - length);
			if (rc)
				return rc;
			length = off + 16;
		}
		rc = dt181_ctr_init(&ctr, dev->key, dev->tx, 8);
		if (rc)
			return rc;
		dt181_ctr_apply(&ctr, b + off, length - off);
		dt181_ctr_counter(&ctr, dev->tx);
	}
	rc = bulk_out_full(dev, DT181_EP_FPGA_OUT, b, length, 2000);
	if (rc)
		return rc;
	n = bulk_in_read(dev, DT181_EP_FPGA_IN, resp, sizeof(resp), 3000);
	if (n < 0)
		return n;
	if (n < 1)
		return -EPROTO;
	roff = (resp[0] & DT181_CMD_FLAG_NONCE) ? 18 : 2;
	if ((size_t)n < roff + 6)
		return -EPROTO;
	if (resp[0] & DT181_CMD_FLAG_NONCE)
		memcpy(dev->rx, resp + 1, 16);
	if (resp[0] & DT181_CMD_FLAG_ENCRYPT) {
		struct dt181_ctr ctr;

		rc = dt181_ctr_init(&ctr, dev->key, dev->rx, 8);
		if (rc)
			return rc;
		dt181_ctr_apply(&ctr, resp + roff, (size_t)n - roff);
		dt181_ctr_counter(&ctr, dev->rx);
	}
	sum = 0;
	{
		size_t i;

		for (i = 0; i < roff + 5; i++)
			sum = (u8)(sum + resp[i]);
	}
	if (resp[roff - 1] != dev->seq || sum != resp[roff + 5])
		return -EPROTO;
	got = (size_t)resp[roff + 1] | ((size_t)resp[roff + 2] << 8) |
	      ((size_t)resp[roff + 3] << 16) | ((size_t)resp[roff + 4] << 24);
	if (got > (size_t)n - roff - 6)
		return -EPROTO;
	if (resp[roff] != 0)
		return -EIO; /* 応答の op 位置はステータス (0 = 正常) */
	if (got > out_cap)
		return -ENOSPC;
	if (got)
		memcpy(out, resp + roff + 6, got);
	if (out_len)
		*out_len = got;
	return 0;
}

/* ---- セッション ---- */

int dt181_certify(struct dt181_dev *dev)
{
	u8 p[8], r[8];
	size_t rlen = 0;
	int rc;

	rc = rand_bytes(dev, p, 4);
	if (rc)
		return rc;
	memcpy(p + 4, dev->token, 4);
	rc = dt181_command(dev, 4, p, sizeof(p), DT181_CMD_FLAGS_SESSION, r, sizeof(r), &rlen);
	if (rc)
		return rc;
	if (rlen != 8)
		return -EPROTO;
	memcpy(dev->token, r + 4, 4);
	return 0;
}

bool dt181_certify_may_retry(int rc, u64 since_ok_ms)
{
	if (rc != -ETIMEDOUT && rc != -EIO && rc != -EPROTO)
		return false;
	return since_ok_ms < DT181_CERTIFY_GRACE_MS;
}

int dt181_session(struct dt181_dev *dev, const u8 *bootstrap, const u8 *validation)
{
	u8 p[228];
	u8 reply[DT181_CMD_PAYLOAD_MAX];
	u8 mod[DT181_RSA_BYTES], priv[DT181_RSA_BYTES], secret[DT181_RSA_BYTES];
	u8 host[6];
	size_t rlen = 0;
	u32 now_s;
	int rc;

	/* バンドルの bootstrap がセッション確立前のコマンド鍵になる */
	memcpy(dev->key, bootstrap, 16);
	memset(p, 0, sizeof(p));
	rc = dt181_command(dev, 0, NULL, 0, DT181_CMD_FLAGS_SESSION, reply, sizeof(reply), &rlen);
	if (rc)
		return rc;
	if (rlen != 4)
		return -EPROTO;
	memcpy(p, reply, 4);
	now_s = dev->ops->now_ms ? (u32)(dev->ops->now_ms(dev->priv) / 1000) : 0;
	p[4] = (u8)now_s;
	p[5] = (u8)(now_s >> 8);
	p[6] = (u8)(now_s >> 16);
	p[7] = (u8)(now_s >> 24);
	/* [8..14) はゼロのまま */
	rc = rand_bytes(dev, host, sizeof(host));
	if (rc)
		return rc;
	memcpy(p + 14, host, sizeof(host));
	p[14] = (u8)((p[14] & 0xfe) | 2); /* ローカル管理アドレスの形にする */
	rc = dt181_rsa_generate(dev->ops->rand, dev->priv, mod, priv);
	if (rc)
		return rc;
	memcpy(p + 20, mod, DT181_RSA_BYTES);
	/* [148..164) はゼロのまま。validation は [164..228) */
	memcpy(p + 164, validation, 64);
	rc = dt181_command(dev, 1, p, sizeof(p), DT181_CMD_FLAG_ENCRYPT, reply, sizeof(reply), &rlen);
	if (rc)
		return rc;
	if (rlen != DT181_RSA_BYTES)
		return -EPROTO;
	rc = dt181_rsa_apply(secret, reply, priv, mod);
	if (rc)
		return rc;
	/*
	 * 新しいコマンド鍵は、応答の末尾 16 バイト (secret[112..128)) を鍵に、
	 * p[148..164) (16 バイトのゼロ) を AES-128 で暗号化したもの。
	 */
	dt181_aes_encrypt_block(secret + 112, p + 148, dev->key);
	rc = dt181_command(dev, 0x90, NULL, 0, DT181_CMD_FLAGS_SESSION, reply, sizeof(reply), &rlen);
	if (rc)
		return rc;
	return dt181_certify(dev);
}

/* ---- セッション後の操作 ---- */

int dt181_status(struct dt181_dev *dev, u8 status[9], bool *card_present)
{
	size_t rlen = 0;
	int rc = dt181_command(dev, 0x80, NULL, 0, DT181_CMD_FLAGS_SESSION, status, 9, &rlen);

	if (rc)
		return rc;
	if (rlen != 9)
		return -EPROTO;
	if (card_present)
		*card_present = status[3] != 0;
	return 0;
}

int dt181_version(struct dt181_dev *dev, u8 *out, size_t out_cap, size_t *out_len)
{
	return dt181_command(dev, 0x90, NULL, 0, DT181_CMD_FLAGS_SESSION, out, out_cap, out_len);
}

int dt181_bcas_relay(struct dt181_dev *dev, const u8 *apdu, size_t len,
		     u8 *out, size_t out_cap, size_t *out_len)
{
	return dt181_command(dev, 0x14, apdu, len, DT181_CMD_FLAGS_SESSION, out, out_cap, out_len);
}

int dt181_ecm_search_mode(struct dt181_dev *dev, u8 mode)
{
	u8 out[16];
	size_t rlen = 0;

	return dt181_command(dev, 0x20, &mode, 1, DT181_CMD_FLAGS_SESSION, out, sizeof(out), &rlen);
}

int dt181_start(struct dt181_dev *dev, u8 context[32])
{
	size_t rlen = 0;
	int rc = dt181_command(dev, 0x10, NULL, 0, DT181_CMD_FLAGS_SESSION, context, 32, &rlen);

	if (rc)
		return rc;
	if (rlen != 32)
		return -EPROTO;
	dev->streaming = true;
	return 0;
}

int dt181_stop(struct dt181_dev *dev)
{
	u8 out[16];
	size_t rlen = 0;
	int rc;

	if (!dev->streaming)
		return 0;
	/*
	 * 停止要求を送れたときだけ streaming を下ろす。乱数の失敗などで送信前に
	 * 失敗した場合は機器が受信を続けており、先に下ろすと状態が食い違う。
	 */
	rc = dt181_command(dev, 0x11, NULL, 0, DT181_CMD_FLAGS_SESSION, out, sizeof(out), &rlen);
	if (rc)
		return rc;
	dev->streaming = false;
	return 0;
}

int dt181_fifo_clear(struct dt181_dev *dev)
{
	u8 resp[64];
	int n = dt181_fx(dev, 5, 0, NULL, 0, true, resp);

	return n < 0 ? n : 0;
}

void dt181_dev_init(struct dt181_dev *dev, const struct dt181_ops *ops, void *priv)
{
	memset(dev, 0, sizeof(*dev));
	dev->ops = ops;
	dev->priv = priv;
}

/* ---- チューナー (I2C は FX2 の op 3/4 で中継) ---- */

/* 応答先頭が 1 (再試行) の間、最大 5 回まで繰り返す */
static int i2c_xfer(struct dt181_dev *dev, u8 op, const u8 *payload, size_t len, u8 *resp, int *resp_len)
{
	int i;

	for (i = 0; i < 5; i++) {
		int n = dt181_fx(dev, op, (u32)len, payload, len, false, resp);

		if (n < 0)
			return n;
		if (resp[0] == 0) {
			*resp_len = n;
			return 0;
		}
		if (resp[0] != 1)
			break;
	}
	return -EIO;
}

static int tuner_wr(struct dt181_dev *dev, u8 slave, u8 reg, u8 val)
{
	u8 payload[7] = { 2, 0, 0, 0, slave, reg, val };
	u8 resp[64];
	int resp_len;

	return i2c_xfer(dev, 3, payload, sizeof(payload), resp, &resp_len);
}

static int tuner_rd(struct dt181_dev *dev, u8 slave, u8 reg, u8 *out, size_t n)
{
	u8 payload[6] = { 1, 0, (u8)n, 0, slave, reg };
	u8 resp[64];
	int resp_len, rc;

	rc = i2c_xfer(dev, 4, payload, sizeof(payload), resp, &resp_len);
	if (rc)
		return rc;
	if (resp_len < (int)(6 + n))
		return -EPROTO;
	memcpy(out, resp + 6, n);
	return 0;
}

static int tuner_through(struct dt181_dev *dev, u8 slave, const u8 *v, size_t len)
{
	u8 payload[7 + 90];
	u8 resp[64];
	int resp_len;

	if (len > 90)
		return -EINVAL;
	memset(payload, 0, 7);
	payload[0] = (u8)(len + 2);
	payload[4] = slave;
	payload[5] = 254;
	payload[6] = 192;
	memcpy(payload + 7, v, len);
	return i2c_xfer(dev, 3, payload, 7 + len, resp, &resp_len);
}

/* (レジスタ, 値) の組を順に書く。レジスタ 255 で止まる */
static int tuner_pairs(struct dt181_dev *dev, u8 slave, const u8 *p, size_t len)
{
	size_t i;

	for (i = 0; i + 1 < len; i += 2) {
		int rc;

		if (p[i] == 255)
			break;
		rc = tuner_wr(dev, slave, p[i], p[i + 1]);
		if (rc)
			return rc;
	}
	return 0;
}

/* 初期化テーブル (確認済み実装の ofdm_init / psk_init と同じバイト列) */
static const u8 ofdm_init[] = {
	0x01, 0x00, 0x02, 0x00, 0x03, 0x00, 0x04, 0x02, 0x05, 0x00, 0x06, 0x80, 0x07, 0x00, 0x08, 0x00,
	0x0c, 0x00, 0x0f, 0x34, 0x11, 0x27, 0x12, 0x0c, 0x13, 0x33, 0x14, 0x20, 0x15, 0x40, 0x16, 0x00,
	0x17, 0x70, 0x18, 0x31, 0x19, 0x13, 0x1a, 0x31, 0x1b, 0x13, 0x1c, 0x38, 0x1d, 0x88, 0x1e, 0xa2,
	0x1f, 0x08, 0x20, 0x00, 0x21, 0xff, 0x22, 0x80, 0x23, 0x4c, 0x24, 0x4c, 0x25, 0x00, 0x26, 0x00,
	0x27, 0x0c, 0x28, 0x60, 0x29, 0x6b, 0x2a, 0x40, 0x2b, 0x40, 0x2c, 0x5a, 0x2d, 0x05, 0x2e, 0xff,
	0x2f, 0x00, 0x30, 0x20, 0x31, 0x0d, 0x32, 0x21, 0x34, 0x0f, 0x38, 0x00, 0x39, 0xaa, 0x3a, 0x2d,
	0x3b, 0x21, 0x3c, 0x3f, 0x3d, 0x10, 0x3e, 0x08, 0x3f, 0x0c, 0x40, 0x0c, 0x41, 0x00, 0x42, 0x00,
	0x43, 0x4f, 0x44, 0xff, 0x46, 0x20, 0x47, 0x00, 0x48, 0x90, 0x49, 0xe6, 0x4a, 0x02, 0x4b, 0x80,
	0x4c, 0x00, 0x4f, 0x05, 0x50, 0x00, 0x51, 0x68, 0x52, 0x20, 0x54, 0x57, 0x55, 0xf1, 0x56, 0x20,
	0x57, 0x70, 0x5c, 0x50, 0x5d, 0x00, 0x5f, 0x80, 0x70, 0x38, 0x71, 0x00, 0x72, 0x00, 0x75, 0x02,
	0x76, 0x00, 0x77, 0x01, 0x7c, 0x00, 0x7d, 0xd2, 0xba, 0x00, 0xbb, 0x00, 0xbc, 0x00, 0xc7, 0x00,
	0xe4, 0xf4, 0xec, 0x00, 0xef, 0x01,
};

static const u8 psk_init[] = {
	0x03, 0x00, 0x04, 0x02, 0x06, 0x40, 0x07, 0x41, 0x08, 0x00, 0x09, 0x00, 0x0a, 0xff, 0x0c, 0x59,
	0x0e, 0xf0, 0x0f, 0x50, 0x10, 0xb2, 0x11, 0x00, 0x12, 0x30, 0x13, 0x80, 0x14, 0x00, 0x15, 0x00,
	0x17, 0x00, 0x1a, 0x00, 0x1b, 0x00, 0x1c, 0x0a, 0x1d, 0xaa, 0x1e, 0x20, 0x1f, 0x88, 0x20, 0x00,
	0x38, 0x40, 0x39, 0x10, 0x3b, 0x90, 0x51, 0xb0, 0x52, 0x89, 0x53, 0xb3, 0x5a, 0x2d, 0x5b, 0xd3,
	0x85, 0x69, 0x87, 0x00, 0x8d, 0x00, 0xa3, 0x11, 0xa4, 0x00, 0xa5, 0x40, 0xa6, 0x04,
};

int dt181_tuner_init(struct dt181_dev *dev)
{
	static const u8 through1[1] = { 255 };
	static const u8 through2[34] = { 0x00, 0x3f, 0x02, 0, 0x03, 0x98, 4, 0, 5, 9, 6, 0x10, 0x2e, 0x15, 0x30, 0x10,
					 0x45, 0x58, 0x48, 0x19, 0x52, 3, 0x53, 0x44, 0x6a, 0x4b, 0x76, 0, 0x78, 0x18, 0x7a, 0x17,
					 0x85, 6 };
	static const u8 through3[2] = { 1, 1 };
	static const u8 sat1[2] = { 9, 3 };
	static const u8 sat2[4] = { 6, 0x2a, 0xe8, 0x84 };
	static const u8 sat3[5] = { 0x0a, 0x20, 0x78, 0x1e, 0x0a };
	static const u8 sat4[3] = { 0x0f, 8, 0x0f };
	static const u8 sat5[2] = { 0x18, 0x40 };
	static const u8 last[2] = { 4, 0 };
	int rc;

	rc = tuner_pairs(dev, 24, ofdm_init, sizeof(ofdm_init));
	if (rc)
		return rc;
	rc = tuner_through(dev, 24, through1, sizeof(through1));
	if (rc)
		return rc;
	sleep_ms(dev, 50);
	rc = tuner_through(dev, 24, through2, sizeof(through2));
	if (rc)
		return rc;
	rc = tuner_through(dev, 24, through3, sizeof(through3));
	if (rc)
		return rc;
	rc = tuner_wr(dev, 25, 1, 0x90);
	if (rc)
		return rc;
	rc = tuner_pairs(dev, 25, psk_init, sizeof(psk_init));
	if (rc)
		return rc;
	rc = tuner_through(dev, 25, sat1, sizeof(sat1));
	if (rc)
		return rc;
	rc = tuner_through(dev, 25, sat2, sizeof(sat2));
	if (rc)
		return rc;
	rc = tuner_through(dev, 25, sat3, sizeof(sat3));
	if (rc)
		return rc;
	rc = tuner_through(dev, 25, sat4, sizeof(sat4));
	if (rc)
		return rc;
	rc = tuner_through(dev, 25, sat5, sizeof(sat5));
	if (rc)
		return rc;
	return tuner_through(dev, 24, last, sizeof(last));
}

u32 dt181_uhf_freq_hz(int channel)
{
	if (channel < 13 || channel > 62)
		return 0;
	return (u32)(473142857 + (channel - 13) * 6000000);
}

/*
 * 呼び出し側の期限 (timeout_ms、0 は期限なし) を過ぎたか。選局は転送ごとに最大で
 * 転送のタイムアウトまで待つため、レジスタ設定の途中でも各手順の後に確認し、
 * 全体を期限で打ち切る。
 */
static bool tune_expired(struct dt181_dev *dev, u64 start_ms, u32 timeout_ms)
{
	return timeout_ms && dev->ops->now_ms &&
	       dev->ops->now_ms(dev->priv) - start_ms >= timeout_ms;
}

int dt181_tune_terrestrial(struct dt181_dev *dev, u32 hz, bool lna, u32 timeout_ms)
{
	static const u8 th1[2] = { 15, 0 };
	static const u8 th2[2] = { 12, 21 };
	static const u8 th3[8] = { 31, 135, 32, 31, 33, 135, 34, 31 };
	static const u8 th5[2] = { 15, 1 };
	u8 th4[4];
	u8 th6[2];
	u8 cur = 0, lna_val;
	u32 word;
	u64 start_ms = 0;
	int rc, i;

	if (timeout_ms && dev->ops->now_ms)
		start_ms = dev->ops->now_ms(dev->priv);

	rc = tuner_wr(dev, 24, 0x0f, 0x1c);
	if (rc)
		return rc;
	if (tune_expired(dev, start_ms, timeout_ms))
		return -ETIMEDOUT;
	rc = tuner_wr(dev, 25, 0x1c, 0xaa);
	if (rc)
		return rc;
	if (tune_expired(dev, start_ms, timeout_ms))
		return -ETIMEDOUT;
	rc = tuner_wr(dev, 25, 0x1f, 0xaa);
	if (rc)
		return rc;
	if (tune_expired(dev, start_ms, timeout_ms))
		return -ETIMEDOUT;
	rc = tuner_wr(dev, 24, 0x1e, 0xa2);
	if (rc)
		return rc;
	if (tune_expired(dev, start_ms, timeout_ms))
		return -ETIMEDOUT;
	rc = tuner_wr(dev, 24, 0x1f, 8);
	if (rc)
		return rc;
	if (tune_expired(dev, start_ms, timeout_ms))
		return -ETIMEDOUT;
	rc = tuner_rd(dev, 24, 0x1c, &cur, 1);
	if (rc)
		return rc;
	if (tune_expired(dev, start_ms, timeout_ms))
		return -ETIMEDOUT;
	lna_val = lna ? 32 : 48;
	rc = tuner_wr(dev, 24, 0x1c, (u8)((cur & 12) | lna_val));
	if (rc)
		return rc;
	if (tune_expired(dev, start_ms, timeout_ms))
		return -ETIMEDOUT;
	/* 周波数ワードは確認済み実装の 64 ビット演算の写し */
	word = (u32)(((u64)274877907 * (u64)(hz + 500)) >> 32) & 536870848;
	word = (u32)((((u64)274877907 * (u64)(word + 500)) >> 32) >> 6) & 65535;
	rc = tuner_wr(dev, 24, 37, 0);
	if (rc)
		return rc;
	if (tune_expired(dev, start_ms, timeout_ms))
		return -ETIMEDOUT;
	rc = tuner_wr(dev, 24, 35, 77);
	if (rc)
		return rc;
	if (tune_expired(dev, start_ms, timeout_ms))
		return -ETIMEDOUT;
	rc = tuner_through(dev, 24, th1, sizeof(th1));
	if (rc)
		return rc;
	if (tune_expired(dev, start_ms, timeout_ms))
		return -ETIMEDOUT;
	rc = tuner_through(dev, 24, th2, sizeof(th2));
	if (rc)
		return rc;
	if (tune_expired(dev, start_ms, timeout_ms))
		return -ETIMEDOUT;
	th4[0] = 13;
	th4[1] = (u8)(word & 255);
	th4[2] = 14;
	th4[3] = (u8)(word >> 8);
	rc = tuner_through(dev, 24, th4, sizeof(th4));
	if (rc)
		return rc;
	if (tune_expired(dev, start_ms, timeout_ms))
		return -ETIMEDOUT;
	rc = tuner_through(dev, 24, th3, sizeof(th3));
	if (rc)
		return rc;
	if (tune_expired(dev, start_ms, timeout_ms))
		return -ETIMEDOUT;
	th6[0] = 128;
	th6[1] = word >= 21312 ? 65 : 1;
	rc = tuner_through(dev, 24, th6, sizeof(th6));
	if (rc)
		return rc;
	if (tune_expired(dev, start_ms, timeout_ms))
		return -ETIMEDOUT;
	rc = tuner_through(dev, 24, th5, sizeof(th5));
	if (rc)
		return rc;
	if (tune_expired(dev, start_ms, timeout_ms))
		return -ETIMEDOUT;
	rc = tuner_wr(dev, 24, 1, 64);
	if (rc)
		return rc;
	if (tune_expired(dev, start_ms, timeout_ms))
		return -ETIMEDOUT;
	rc = tuner_wr(dev, 24, 35, 76);
	if (rc)
		return rc;
	if (tune_expired(dev, start_ms, timeout_ms))
		return -ETIMEDOUT;
	for (i = 0; i < 30; i++) {
		u8 a = 0, b = 0;

		sleep_ms(dev, 100);
		rc = tuner_rd(dev, 24, 128, &a, 1);
		if (rc)
			return rc;
		rc = tuner_rd(dev, 24, 176, &b, 1);
		if (rc)
			return rc;
		if ((a & 0x28) == 0 && (b & 15) > 7)
			return 0;
		if (a & 128)
			break;
		/*
		 * 呼び出し側の期限。選局はホストのロックを保持したまま待つため、
		 * 期限を超えたら回数上限を待たずに打ち切る。
		 */
		if (tune_expired(dev, start_ms, timeout_ms))
			return -ETIMEDOUT;
	}
	return -ETIMEDOUT;
}

int dt181_tune_satellite(struct dt181_dev *dev, u32 hz, bool lna)
{
	(void)dev;
	(void)hz;
	(void)lna;
	/* BS と CS は対象外。転送を送らずに断る */
	return -ENOTSUP;
}
