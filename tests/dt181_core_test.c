/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * PIX-DT181-PU0 の共通層 (driver/common/dt181/dt181_core, dt181_ts) の自動試験。
 *
 * 機器を模擬して、FX2 制御と FPGA コマンドのバイト列、CTR の連鎖、セッション確立の
 * 往復 (模擬機材側も同じ暗号部品で FPGA 役を演じる)、電源投入の失敗時に後続の
 * コマンドが転送を送らないこと、TS 復号の合成列と再同期の回帰を確認する。
 * 期待値は recpixy の自動試験 (command_test.go / ts_test.go) と同じ観点で再導出した。
 * 実機の代用ではない。
 *
 * build: gcc -Wall -Wextra -I driver/common/dt181 -I driver/common/dth11 \
 *            tests/dt181_core_test.c driver/common/dt181/dt181_core.c \
 *            driver/common/dt181/dt181_crypto.c driver/common/dt181/dt181_ts.c \
 *            driver/common/dth11/dth11_crypto.c -o dt181_core_test
 */
#include "dt181_core.h"
#include "dt181_crypto.h"
#include "dt181_ts.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static int checks, fails;

#define CHECK(c)                                                                  \
	do {                                                                      \
		checks++;                                                         \
		if (!(c)) {                                                       \
			fails++;                                                  \
			printf("FAIL %s:%d: %s\n", __func__, __LINE__, #c);       \
		}                                                                 \
	} while (0)

/* ---- 模擬機材 ---- */

#define MAX_WRITES 8192
#define MAX_RESPS 64
#define MAX_READS 8192

struct wrec {
	u8 ep;
	int len;
	bool stored;
	u8 data[4200];
};

struct resp {
	int len;
	u8 data[4200];
};

struct mock {
	struct wrec writes[MAX_WRITES];
	int nwrites;
	long write_calls;
	long read_calls;
	u8 read_eps[MAX_READS];
	int nreads;
	struct resp resps[MAX_RESPS];
	int nresp, resp_head;

	/* FX2 の自動応答 (GPIO の保持を含む) */
	bool auto_fx;
	u8 gpio[2];
	/* FPGA コマンドの失敗注入: EP8 への投入書き込みを失敗させる */
	bool fail_fpga_upload;
	/* 模擬時計: now_ms が返す値と、呼び出しごとの進み幅 */
	u64 now_value;
	u64 now_step;

	/* FPGA 役のシミュレータ (セッション試験用) */
	bool sim_armed;
	u8 sim_key[16];
	u8 sim_rx[16];
	int sim_resp_count;
	int sim_error;
	bool sim_seen_op1;
	u8 sim_host_mod[128];
	u8 sim_secret[128];
	bool sim_pending_key;
	int sim_certify_count;
	u8 sim_presented_token[4];
	u8 sim_last_token[4];

	u64 rand_s;
};

static struct mock M;
static struct dt181_dev DEV;
static u8 FW[DT181_FPGA_SIZE];

static void mock_reset(struct mock *m)
{
	u64 s = m->rand_s;

	memset(m, 0, sizeof(*m));
	m->rand_s = s ? s : 0x2545F4914F6CDD1DULL;
	m->now_value = 1700000000000ULL;
}

static void queue_resp(struct mock *m, const u8 *data, int len)
{
	struct resp *r;

	if (m->nresp >= MAX_RESPS) {
		m->sim_error = 1;
		return;
	}
	r = &m->resps[m->nresp++];
	r->len = len;
	memcpy(r->data, data, (size_t)len);
}

static void fx_auto_respond(struct mock *m, const u8 *req, int len)
{
	u8 resp[64];
	u32 param;

	memset(resp, 0, sizeof(resp));
	if (len < 6)
		return;
	param = (u32)req[2] | ((u32)req[3] << 8) | ((u32)req[4] << 16) | ((u32)req[5] << 24);
	resp[0] = 0;
	resp[1] = req[1];
	if (req[0] == 7 && param == 0) {
		resp[6] = m->gpio[0];
		resp[7] = m->gpio[1];
	} else if (req[0] == 7 && param == 2 && len >= 8) {
		m->gpio[0] = req[6];
		m->gpio[1] = req[7];
	}
	queue_resp(m, resp, 64);
}

/* FPGA 役: 受けたコマンドを復号し、op ごとに決まった応答を暗号化して返す */
static void sim_command(struct mock *m, const u8 *w, int len)
{
	u8 plain[4200];
	u8 rpayload[256];
	int rlen = 0, off, seq, op, plen, i;
	u8 flags = w[0];

	memcpy(plain, w, (size_t)len);
	off = (flags & 0x40) ? 18 : 2;
	if (flags & 0x40)
		memcpy(m->sim_rx, w + 1, 16);
	if (flags & 0x80) {
		struct dt181_ctr c;

		if (dt181_ctr_init(&c, m->sim_key, m->sim_rx, 8) != 0) {
			m->sim_error = 1;
			return;
		}
		dt181_ctr_apply(&c, plain + off, (size_t)(len - off));
		dt181_ctr_counter(&c, m->sim_rx);
	}
	seq = plain[off - 1];
	op = plain[off];
	plen = (int)((u32)plain[off + 1] | ((u32)plain[off + 2] << 8) |
		     ((u32)plain[off + 3] << 16) | ((u32)plain[off + 4] << 24));
	if (plen < 0 || plen > 4000 || off + 6 + plen > len) {
		m->sim_error = 1;
		return;
	}
	/* チェックサム (復号後の平文ヘッダで確かめる) */
	{
		u8 sum = 0;

		for (i = 0; i < off + 5; i++)
			sum = (u8)(sum + plain[i]);
		if (sum != plain[off + 5]) {
			m->sim_error = 1;
			return;
		}
	}
	switch (op) {
	case 0:
		rpayload[0] = 0x11;
		rpayload[1] = 0x22;
		rpayload[2] = 0x33;
		rpayload[3] = 0x44;
		rlen = 4;
		break;
	case 1: {
		u8 e[128];

		if (plen != 228) {
			m->sim_error = 1;
			return;
		}
		m->sim_seen_op1 = true;
		memcpy(m->sim_host_mod, plain + off + 6 + 20, 128);
		for (i = 0; i < 128; i++)
			m->sim_secret[i] = (u8)(i * 7 + 1);
		m->sim_secret[0] = 0x01; /* host の modulus 未満に収める */
		memset(e, 0, sizeof(e));
		e[125] = 0x01;
		e[127] = 0x01;
		if (dt181_rsa_apply(rpayload, m->sim_secret, e, m->sim_host_mod) != 0) {
			m->sim_error = 1;
			return;
		}
		rlen = 128;
		/* 鍵の更新は応答を組んだ後 (応答は bootstrap 側の鍵で暗号化される) */
		m->sim_pending_key = true;
		break;
	}
	case 0x90:
		rpayload[0] = 9;
		rpayload[1] = 8;
		rpayload[2] = 7;
		rlen = 3;
		break;
	case 4: {
		static const u8 apdu_resp[5] = { 0x01, 0x02, 0x03, 0x90, 0x00 };

		(void)apdu_resp;
		m->sim_certify_count++;
		memcpy(m->sim_presented_token, plain + off + 6 + 4, 4);
		memcpy(rpayload, plain + off + 6, 4);
		rpayload[4] = (u8)(0x40 + m->sim_certify_count);
		rpayload[5] = 0x41;
		rpayload[6] = 0x42;
		rpayload[7] = 0x43;
		memcpy(m->sim_last_token, rpayload + 4, 4);
		rlen = 8;
		break;
	}
	case 0x14:
		rpayload[0] = 0x01;
		rpayload[1] = 0x02;
		rpayload[2] = 0x03;
		rpayload[3] = 0x90;
		rpayload[4] = 0x00;
		rlen = 5;
		break;
	case 0x10:	/* 受信開始: context 32 バイトを返す */
		memset(rpayload, 0, 32);
		rlen = 32;
		break;
	case 0x11:	/* 受信停止: ペイロードなし */
		rlen = 0;
		break;
	default:
		m->sim_error = 1;
		return;
	}
	/* 応答は常に nonce 付き暗号化 (flags 0xc0) で返す */
	{
		u8 resp[4200];
		int roff = 18, rtotal;
		u8 sum = 0;
		struct dt181_ctr c;

		memset(resp, 0, sizeof(resp));
		resp[0] = 0xc0;
		for (i = 0; i < 16; i++)
			resp[1 + i] = (u8)(0x30 + m->sim_resp_count * 16 + i);
		m->sim_resp_count++;
		resp[roff - 1] = (u8)seq;
		resp[roff] = 0; /* ステータス */
		resp[roff + 1] = (u8)rlen;
		resp[roff + 2] = (u8)(rlen >> 8);
		resp[roff + 3] = (u8)(rlen >> 16);
		resp[roff + 4] = (u8)(rlen >> 24);
		for (i = 0; i < roff + 5; i++)
			sum = (u8)(sum + resp[i]);
		resp[roff + 5] = sum;
		memcpy(resp + roff + 6, rpayload, (size_t)rlen);
		rtotal = roff + 6 + rlen;
		if (rtotal < roff + 16)
			rtotal = roff + 16;
		if (dt181_ctr_init(&c, m->sim_key, resp + 1, 8) != 0) {
			m->sim_error = 1;
			return;
		}
		dt181_ctr_apply(&c, resp + roff, (size_t)(rtotal - roff));
		queue_resp(m, resp, rtotal);
	}
	if (m->sim_pending_key) {
		static const u8 zeros[16] = { 0 };

		m->sim_pending_key = false;
		dt181_aes_encrypt_block(m->sim_secret + 112, zeros, m->sim_key);
	}
}

static int m_bulk_out(void *priv, u8 ep, const void *buf, size_t len, u32 timeout_ms)
{
	struct mock *m = priv;
	struct wrec *w;

	(void)timeout_ms;
	m->write_calls++;
	if (m->nwrites < MAX_WRITES) {
		w = &m->writes[m->nwrites++];
		w->ep = ep;
		w->len = (int)len;
		w->stored = len <= sizeof(w->data);
		if (w->stored)
			memcpy(w->data, buf, len);
	}
	if (ep == DT181_EP_FX2_OUT && m->auto_fx)
		fx_auto_respond(m, buf, (int)len);
	if (ep == DT181_EP_FPGA_OUT) {
		if (m->sim_armed)
			sim_command(m, buf, (int)len);
		else if (m->fail_fpga_upload)
			return -EIO;
	}
	return (int)len;
}

static int m_bulk_in(void *priv, u8 ep, void *buf, size_t len, u32 timeout_ms)
{
	struct mock *m = priv;
	struct resp *r;
	int n;

	(void)timeout_ms;
	m->read_calls++;
	if (m->nreads < MAX_READS)
		m->read_eps[m->nreads++] = ep;
	if (m->resp_head >= m->nresp)
		return -ETIMEDOUT;
	r = &m->resps[m->resp_head++];
	n = r->len < (int)len ? r->len : (int)len;
	memcpy(buf, r->data, (size_t)n);
	return r->len;
}

static void m_sleep(void *priv, unsigned int ms)
{
	(void)priv;
	(void)ms;
}

static u64 m_now(void *priv)
{
	struct mock *m = priv;
	const u64 v = m->now_value;

	m->now_value += m->now_step;
	return v;
}

static int m_rand(void *priv, void *buf, size_t len)
{
	struct mock *m = priv;
	u8 *p = buf;
	size_t i;

	for (i = 0; i < len; i++) {
		m->rand_s ^= m->rand_s << 13;
		m->rand_s ^= m->rand_s >> 7;
		m->rand_s ^= m->rand_s << 17;
		p[i] = (u8)(m->rand_s >> 32);
	}
	return 0;
}

static const struct dt181_ops OPS = {
	.bulk_out = m_bulk_out,
	.bulk_in = m_bulk_in,
	.msleep = m_sleep,
	.now_ms = m_now,
	.log = NULL,
	.rand = m_rand,
};

/* nonce/暗号化なしの応答パケットを組む (recpixy の plainResponse と同じ形) */
static int plain_response(u8 *b, u8 seq, u8 status, const u8 *payload, int plen)
{
	int i;
	u8 sum = 0;

	memset(b, 0, 8 + (size_t)plen);
	b[1] = seq;
	b[2] = status;
	b[3] = (u8)plen;
	b[4] = (u8)(plen >> 8);
	b[5] = (u8)(plen >> 16);
	b[6] = (u8)(plen >> 24);
	for (i = 0; i < 7; i++)
		sum = (u8)(sum + b[i]);
	b[7] = sum;
	if (plen)
		memcpy(b + 8, payload, (size_t)plen);
	return 8 + plen;
}

/* ---- 1. 平文コマンドのフレーミング ---- */

static void test_command_plain_framing(void)
{
	u8 resp[64], out[64];
	size_t out_len = 0;
	int n;
	static const u8 want_head[7] = { 0x00, 0x01, 0x55, 4, 0, 0, 0 };
	u8 sum = 0;
	int i;

	mock_reset(&M);
	dt181_dev_init(&DEV, &OPS, &M);
	DEV.powered = true;
	n = plain_response(resp, 1, 0, (const u8 *)"xyz", 3);
	queue_resp(&M, resp, n);
	CHECK(dt181_command(&DEV, 0x55, (const u8 *)"abcd", 4, 0, out, sizeof(out), &out_len) == 0);
	CHECK(out_len == 3 && !memcmp(out, "xyz", 3));
	CHECK(M.nwrites == 1 && M.writes[0].ep == DT181_EP_FPGA_OUT && M.writes[0].len == 12);
	for (i = 0; i < 7; i++)
		sum = (u8)(sum + want_head[i]);
	CHECK(!memcmp(M.writes[0].data, want_head, 7));
	CHECK(M.writes[0].data[7] == sum);
	CHECK(!memcmp(M.writes[0].data + 8, "abcd", 4));
	CHECK(M.nreads == 1 && M.read_eps[0] == DT181_EP_FPGA_IN);

	/* ステータス非 0 はエラー */
	mock_reset(&M);
	dt181_dev_init(&DEV, &OPS, &M);
	DEV.powered = true;
	n = plain_response(resp, 1, 3, NULL, 0);
	queue_resp(&M, resp, n);
	CHECK(dt181_command(&DEV, 0x55, NULL, 0, 0, out, sizeof(out), &out_len) != 0);

	/* チェックサム不一致はエラー */
	mock_reset(&M);
	dt181_dev_init(&DEV, &OPS, &M);
	DEV.powered = true;
	n = plain_response(resp, 1, 0, (const u8 *)"xyz", 3);
	resp[7] ^= 0xff;
	queue_resp(&M, resp, n);
	CHECK(dt181_command(&DEV, 0x55, NULL, 0, 0, out, sizeof(out), &out_len) != 0);
}

/* ---- 2. CTR の連鎖 (recpixy の TestCommandCTRChaining) ---- */

static void test_command_ctr_chaining(void)
{
	static const u8 key[16] = { 0x10, 0x32, 0x54, 0x76, 0x98, 0xba, 0xdc, 0xfe,
				    0x01, 0x23, 0x45, 0x67, 0x89, 0xab, 0xcd, 0xef };
	static const u8 resp_nonce[16] = { 0xa0, 0xa1, 0xa2, 0xa3, 0xa4, 0xa5, 0xa6, 0xa7,
					   0xa8, 0xa9, 0xaa, 0xab, 0xac, 0xad, 0xae, 0xaf };
	u8 plain[18 + 6 + 3], resp2[64], out[64];
	size_t out_len = 0;
	struct dt181_ctr c;
	u8 sum = 0;
	int i, n;

	mock_reset(&M);
	dt181_dev_init(&DEV, &OPS, &M);
	DEV.powered = true;
	memcpy(DEV.key, key, 16);

	/* 1 回目の応答: nonce 付きで暗号化されたもの */
	memset(plain, 0, sizeof(plain));
	plain[0] = 0xc0;
	memcpy(plain + 1, resp_nonce, 16);
	plain[17] = 1; /* seq */
	plain[18] = 0; /* ステータス */
	plain[19] = 3;
	for (i = 0; i < 23; i++)
		sum = (u8)(sum + plain[i]);
	plain[23] = sum;
	memcpy(plain + 24, "abc", 3);
	CHECK(dt181_ctr_init(&c, key, resp_nonce, 8) == 0);
	dt181_ctr_apply(&c, plain + 18, sizeof(plain) - 18);
	queue_resp(&M, plain, (int)sizeof(plain));
	n = plain_response(resp2, 2, 0, NULL, 0);
	queue_resp(&M, resp2, n);

	CHECK(dt181_command(&DEV, 0x21, (const u8 *)"hello", 5, 0xc0, out, sizeof(out), &out_len) == 0);
	CHECK(out_len == 3 && !memcmp(out, "abc", 3));
	CHECK(M.nwrites == 1 && M.writes[0].data[0] == 0xc0);
	/* 要求の暗号化範囲を nonce で復号すると平文ヘッダが見える */
	{
		u8 nonce[16], preq[64];
		int wlen = M.writes[0].len;

		memcpy(nonce, M.writes[0].data + 1, 16);
		memcpy(preq, M.writes[0].data + 18, (size_t)(wlen - 18));
		CHECK(dt181_ctr_init(&c, key, nonce, 8) == 0);
		dt181_ctr_apply(&c, preq, (size_t)(wlen - 18));
		CHECK(preq[0] == 0x21);
		CHECK(preq[1] == 5 && preq[2] == 0 && preq[3] == 0 && preq[4] == 0);
		sum = 0;
		for (i = 0; i < 18; i++)
			sum = (u8)(sum + M.writes[0].data[i]);
		for (i = 0; i < 5; i++)
			sum = (u8)(sum + preq[i]);
		CHECK(sum == preq[5]);
		CHECK(!memcmp(preq + 6, "hello", 5));
	}
	/* 2 回目 (flags 0x80、nonce なし) は 1 回目の続きのカウンタで暗号化される */
	{
		u8 tx_after[16], preq[64];
		int wlen;

		memcpy(tx_after, DEV.tx, 16);
		CHECK(dt181_command(&DEV, 0x22, (const u8 *)"world!", 6, 0x80, out, sizeof(out), &out_len) == 0);
		CHECK(M.nwrites == 2 && M.writes[1].data[0] == 0x80);
		wlen = M.writes[1].len;
		memcpy(preq, M.writes[1].data + 2, (size_t)(wlen - 2));
		CHECK(dt181_ctr_init(&c, key, tx_after, 8) == 0);
		dt181_ctr_apply(&c, preq, (size_t)(wlen - 2));
		CHECK(preq[0] == 0x22);
		CHECK(!memcmp(preq + 6, "world!", 6));
	}
}

/* ---- 7. セッションの往復 (模擬機材が FPGA 役) ---- */

static void test_session_end_to_end(void)
{
	static const u8 bootstrap[16] = { 0x40, 0x41, 0x42, 0x43, 0x44, 0x45, 0x46, 0x47,
					  0x48, 0x49, 0x4a, 0x4b, 0x4c, 0x4d, 0x4e, 0x4f };
	u8 validation[64];
	u8 out[64];
	size_t out_len = 0;
	static const u8 apdu[5] = { 0x90, 0x32, 0x00, 0x00, 0x00 };
	static const u8 apdu_resp[5] = { 0x01, 0x02, 0x03, 0x90, 0x00 };
	u8 token1[4];

	memset(validation, 0x55, sizeof(validation));
	memset(FW, 0x5a, sizeof(FW));
	mock_reset(&M);
	M.auto_fx = true;
	dt181_dev_init(&DEV, &OPS, &M);
	CHECK(dt181_power(&DEV, FW, sizeof(FW)) == 0);
	CHECK(DEV.powered);

	memcpy(M.sim_key, bootstrap, 16);
	M.sim_armed = true;
	CHECK(dt181_session(&DEV, bootstrap, validation) == 0);
	CHECK(M.sim_error == 0);
	CHECK(M.sim_seen_op1);
	CHECK(M.sim_host_mod[0] & 0x80);
	/* セッション鍵は模擬機材が導出したものと一致する */
	CHECK(!memcmp(DEV.key, M.sim_key, 16));
	/* certify はセッション内で 1 回済み。トークンは応答のものへ進んでいる */
	CHECK(M.sim_certify_count == 1);
	CHECK(!memcmp(DEV.token, M.sim_last_token, 4));
	memcpy(token1, M.sim_last_token, 4);

	/* 2 回目の certify は 1 回目の応答のトークンを提示する */
	CHECK(dt181_certify(&DEV) == 0);
	CHECK(M.sim_certify_count == 2);
	CHECK(!memcmp(M.sim_presented_token, token1, 4));
	CHECK(!memcmp(DEV.token, M.sim_last_token, 4));

	/* BCAS リレーの往復はペイロードをそのまま返す */
	CHECK(dt181_bcas_relay(&DEV, apdu, sizeof(apdu), out, sizeof(out), &out_len) == 0);
	CHECK(out_len == sizeof(apdu_resp) && !memcmp(out, apdu_resp, sizeof(apdu_resp)));
	CHECK(M.sim_error == 0);
}

/* ---- 8. 電源投入の順序 (投入失敗後にコマンドを送らない) ---- */

static void test_power_ordering(void)
{
	u8 out[64];
	size_t out_len = 0;
	long writes_before, reads_before;

	memset(FW, 0x5a, sizeof(FW));
	mock_reset(&M);
	M.auto_fx = true;
	M.fail_fpga_upload = true;
	dt181_dev_init(&DEV, &OPS, &M);
	CHECK(dt181_power(&DEV, FW, sizeof(FW)) != 0);
	CHECK(!DEV.powered);
	writes_before = M.write_calls;
	reads_before = M.read_calls;
	CHECK(dt181_command(&DEV, 0x80, NULL, 0, 0xc0, out, sizeof(out), &out_len) == -ENODEV);
	CHECK(M.write_calls == writes_before);
	CHECK(M.read_calls == reads_before);
	/* 大きさの違うビットストリームは転送を送らずに断る */
	CHECK(dt181_power(&DEV, FW, sizeof(FW) - 1) == -EINVAL);
	CHECK(M.write_calls == writes_before);
}

/* ---- TS 復号 ---- */

struct outbuf {
	u8 data[188 * 8];
	size_t len;
};

static int sink_append(void *priv, const u8 *data, size_t len)
{
	struct outbuf *o = priv;

	if (o->len + len > sizeof(o->data))
		return -ENOSPC;
	memcpy(o->data + o->len, data, len);
	o->len += len;
	return 0;
}

static struct dt181_tsdec DEC;
static struct outbuf OUTB;

/* recpixy の TestTSDecoderSynthetic と同じ合成列 */
static void test_ts_synthetic(void)
{
	u8 context[32];
	static const u8 table_key[16] = { 0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 0x77, 0x88,
					  0x99, 0xaa, 0xbb, 0xcc, 0xdd, 0xee, 0xff, 0x00 };
	static const u8 table_iv[16] = { 0x01, 0x02, 0x03, 0x04, 0x05, 0x06, 0x07, 0x08,
					 0x09, 0x0a, 0x0b, 0x0c, 0x0d, 0x0e, 0x0f, 0x10 };
	static const u8 key_id[16] = { 0xde, 0xad, 0xbe, 0xef, 0x00, 0x11, 0x22, 0x33,
				       0x44, 0x55, 0x66, 0x77, 0x88, 0x99, 0xaa, 0xbb };
	static const u8 stream_key[16] = { 0x0f, 0x1e, 0x2d, 0x3c, 0x4b, 0x5a, 0x69, 0x78,
					   0x87, 0x96, 0xa5, 0xb4, 0xc3, 0xd2, 0xe1, 0xf0 };
	static const u8 stream_iv[16] = { 0xaa, 0xbb, 0xcc, 0xdd, 0x11, 0x22, 0x33, 0x44,
					  0x55, 0x66, 0x77, 0x88, 0x99, 0x00, 0x11, 0x22 };
	static const u8 marker_head[7] = { 0x47, 0x00, 0x00, 0x20, 0xb7, 0x02, 0xb5 };
	static const u8 magic[16] = { 0x61, 0xdd, 0x3c, 0x35, 0xee, 0xd8, 0x46, 0xb9,
				      0x87, 0x12, 0xd6, 0xdd, 0x21, 0x08, 0xbe, 0xb3 };
	u8 kk[16], table[158], frag[188], act[188], plain[2 * 188], wire[2 * 188];
	struct dt181_ctr c;
	int i, j;

	for (i = 0; i < 32; i++)
		context[i] = (u8)(0x40 + i);
	memset(&OUTB, 0, sizeof(OUTB));
	CHECK(dt181_ts_init(&DEC, context, sizeof(context), sink_append, &OUTB) == 0);

	/* 鍵テーブル: count=1、[4:20] が kk を取り出す鍵、[20:36] が IV、[36:52] 鍵 ID、[52:68] 鍵 */
	dt181_aes_decrypt_block(table_key, DEC.encrypted_kk, kk);
	memset(table, 0, sizeof(table));
	table[3] = 1; /* BE32 の count = 1 */
	memcpy(table + 4, table_key, 16);
	memcpy(table + 20, table_iv, 16);
	memcpy(table + 36, key_id, 16);
	memcpy(table + 52, stream_key, 16);
	CHECK(dt181_ctr_init(&c, kk, table_iv, 16) == 0);
	dt181_ctr_apply(&c, table + 36, 32);

	memset(frag, 0, sizeof(frag));
	memcpy(frag, marker_head, 7);
	frag[7] = 0xf0;
	memcpy(frag + 8, magic, 16);
	/* index (BE16 at 26) と last (BE16 at 28) はどちらも 0 */
	memcpy(frag + 30, table, 158);
	CHECK(dt181_ts_feed(&DEC, frag, sizeof(frag)) == 0);
	CHECK(DEC.key_count == 1);

	/* 鍵切替マーカー */
	memset(act, 0, sizeof(act));
	memcpy(act, marker_head, 7);
	act[7] = 0x00;
	memcpy(act + 8, magic, 16);
	memcpy(act + 40, key_id, 16);
	memcpy(act + 56, stream_iv, 16);
	CHECK(dt181_ts_feed(&DEC, act, sizeof(act)) == 0);
	CHECK(DEC.active);

	/* スクランブルされた TS パケットを 2 つ、CTR を続けて暗号化する */
	memset(plain, 0, sizeof(plain));
	for (i = 0; i < 2; i++) {
		u8 *p = plain + i * 188;

		p[0] = 0x47;
		p[1] = 0x40;
		p[2] = 0x00;
		p[3] = 0x10;
		for (j = 4; j < 188; j++)
			p[j] = (u8)(i * 7 + j);
	}
	memcpy(wire, plain, sizeof(wire));
	CHECK(dt181_ctr_init(&c, stream_key, stream_iv, 16) == 0);
	for (i = 0; i < 2; i++) {
		u8 *p = wire + i * 188;

		dt181_ctr_apply(&c, p + 4, 184);
		p[3] |= 0x40; /* スクランブルビット (sc=1) */
	}
	CHECK(dt181_ts_feed(&DEC, wire, sizeof(wire)) == 0);
	CHECK(OUTB.len == sizeof(plain) && !memcmp(OUTB.data, plain, sizeof(plain)));
	CHECK(DEC.stats.output == 2 && DEC.stats.key_tables == 1 && DEC.stats.iv_updates == 1);
}

/*
 * 鍵テーブルの count が範囲外の値のとき、-EPROTO で拒否し、鍵の状態を変えない。
 * count を符号付きで受けていたころは、0x80000000 以上が負になって上限の検査をすり抜け、
 * CTR の長さが巨大になって範囲外へ書き込んだ (0xffffffff でクラッシュした)。
 */
static void test_ts_key_count_range(void)
{
	static const u32 counts[] = { 0xffffffffu, 0x80000000u, 0x80000001u, 0x7fffffffu,
				      0x00000101u, 0x00000200u, 5u };
	static const u8 marker_head[7] = { 0x47, 0x00, 0x00, 0x20, 0xb7, 0x02, 0xb5 };
	static const u8 magic[16] = { 0x61, 0xdd, 0x3c, 0x35, 0xee, 0xd8, 0x46, 0xb9,
				      0x87, 0x12, 0xd6, 0xdd, 0x21, 0x08, 0xbe, 0xb3 };
	u8 context[32], frag[188];
	size_t n;

	for (n = 0; n < sizeof(context); n++)
		context[n] = (u8)(0x40 + n);
	for (n = 0; n < sizeof(counts) / sizeof(counts[0]); n++) {
		memset(&OUTB, 0, sizeof(OUTB));
		CHECK(dt181_ts_init(&DEC, context, sizeof(context), sink_append, &OUTB) == 0);
		memset(frag, 0, sizeof(frag));
		memcpy(frag, marker_head, 7);
		frag[7] = 0xf0;
		memcpy(frag + 8, magic, 16);
		/* index と last は 0 (フラグメント 1 個で完結)。table の先頭 4 バイトが count (BE32) */
		frag[30] = (u8)(counts[n] >> 24);
		frag[31] = (u8)(counts[n] >> 16);
		frag[32] = (u8)(counts[n] >> 8);
		frag[33] = (u8)counts[n];
		/* 5 は上限の中だが、1 フラグメント (158 バイト) に収まる 36 + 5 * 32 = 196 を超える */
		CHECK(dt181_ts_feed(&DEC, frag, sizeof(frag)) == -EPROTO);
		CHECK(DEC.key_count == 0 && DEC.stats.key_tables == 0);
	}
}

/* recpixy の TestTSDecoderResyncNoPanic (再同期の回帰) */
static void test_ts_resync(void)
{
	u8 context[32];
	u8 stream[500 + 4 * 188];
	int i;

	memset(context, 0, sizeof(context));
	memset(&OUTB, 0, sizeof(OUTB));
	CHECK(dt181_ts_init(&DEC, context, sizeof(context), sink_append, &OUTB) == 0);
	memset(stream, 0x11, 500);
	for (i = 0; i < 4; i++) {
		u8 *p = stream + 500 + i * 188;

		memset(p, 0, 188);
		p[0] = 0x47;
		p[1] = 0x40;
		p[3] = 0x10;
	}
	CHECK(dt181_ts_feed(&DEC, stream, sizeof(stream)) == 0);
	CHECK(DEC.stats.resync > 0);

	/* 小さい塊に分けて入れても壊れない */
	CHECK(dt181_ts_init(&DEC, context, sizeof(context), sink_append, &OUTB) == 0);
	for (i = 0; i + 100 <= (int)sizeof(stream); i += 100)
		CHECK(dt181_ts_feed(&DEC, stream + i, 100) == 0);
	CHECK(dt181_ts_feed(&DEC, stream + i, sizeof(stream) - (size_t)i) == 0);
}

/* ビット展開 (recpixy の TestExpandChunk と同じ観点) */
static void test_expand_chunk(void)
{
	u8 out[32];
	static const u8 in1[1] = { 0x01 };
	static const u8 want1[16] = { 1, 3, 0, 2, 0, 2, 0, 2, 0, 2, 0, 2, 0, 2, 0, 2 };
	static const u8 in2[1] = { 0x80 };
	static const u8 want2[16] = { 0, 2, 0, 2, 0, 2, 0, 2, 0, 2, 0, 2, 0, 2, 1, 3 };

	dt181_expand_chunk(out, in1, 1);
	CHECK(!memcmp(out, want1, 16));
	dt181_expand_chunk(out, in2, 1);
	CHECK(!memcmp(out, want2, 16));
}

/* certify の失敗後の再試行の可否 (猶予の中だけ、再実行して安全な失敗に限る) */
static void test_certify_retry_policy(void)
{
	CHECK(dt181_certify_may_retry(-ETIMEDOUT, 0));
	CHECK(dt181_certify_may_retry(-EIO, 1000));
	CHECK(dt181_certify_may_retry(-EPROTO, DT181_CERTIFY_GRACE_MS - 1));
	/* 猶予の境界ちょうどと、それを過ぎた失敗は再試行しない */
	CHECK(!dt181_certify_may_retry(-ETIMEDOUT, DT181_CERTIFY_GRACE_MS));
	CHECK(!dt181_certify_may_retry(-EIO, 60000));
	/* 切断や引数の誤りは、時間が経っていなくても回復しない */
	CHECK(!dt181_certify_may_retry(-ENODEV, 0));
	CHECK(!dt181_certify_may_retry(-EINVAL, 0));
	CHECK(!dt181_certify_may_retry(-ENOSPC, 0));
	/* 実機で通った無通信の 50 秒より、猶予は短い */
	CHECK(DT181_CERTIFY_GRACE_MS < 50000);
}

static int all_zero(const void *p, size_t n)
{
	const u8 *b = p;
	size_t i;

	for (i = 0; i < n; i++)
		if (b[i])
			return 0;
	return 1;
}

/*
 * shutdown は、機器へ届かない経路でもセッション状態を破棄する。
 * 切断時は gpio_read が失敗する側を通るため、鍵が残ると次回へ持ち越す。
 */
static void test_shutdown_wipes_session(void)
{
	/* 給電中、gpio_read の失敗 (自動応答なしで読みがタイムアウトする) */
	mock_reset(&M);
	dt181_dev_init(&DEV, &OPS, &M);
	DEV.powered = true;
	memset(DEV.key, 0xa5, sizeof(DEV.key));
	memset(DEV.tx, 0xa5, sizeof(DEV.tx));
	memset(DEV.rx, 0xa5, sizeof(DEV.rx));
	memset(DEV.token, 0xa5, sizeof(DEV.token));
	CHECK(dt181_shutdown(&DEV) != 0);
	CHECK(all_zero(DEV.key, sizeof(DEV.key)));
	CHECK(all_zero(DEV.tx, sizeof(DEV.tx)));
	CHECK(all_zero(DEV.rx, sizeof(DEV.rx)));
	CHECK(all_zero(DEV.token, sizeof(DEV.token)));

	/* 未給電でも破棄される */
	mock_reset(&M);
	dt181_dev_init(&DEV, &OPS, &M);
	memset(DEV.key, 0xa5, sizeof(DEV.key));
	memset(DEV.token, 0xa5, sizeof(DEV.token));
	CHECK(dt181_shutdown(&DEV) == 0);
	CHECK(all_zero(DEV.key, sizeof(DEV.key)));
	CHECK(all_zero(DEV.token, sizeof(DEV.token)));
}

/* 停止要求を送れなかったときは streaming を下ろさない */
static void test_stop_streaming_flag(void)
{
	static const u8 bootstrap[16] = { 0x40, 0x41, 0x42, 0x43, 0x44, 0x45, 0x46, 0x47,
					  0x48, 0x49, 0x4a, 0x4b, 0x4c, 0x4d, 0x4e, 0x4f };
	u8 validation[64];
	u8 context[32];

	memset(validation, 0x55, sizeof(validation));
	memset(FW, 0x5a, sizeof(FW));
	mock_reset(&M);
	M.auto_fx = true;
	dt181_dev_init(&DEV, &OPS, &M);
	CHECK(dt181_power(&DEV, FW, sizeof(FW)) == 0);
	memcpy(M.sim_key, bootstrap, 16);
	M.sim_armed = true;
	CHECK(dt181_session(&DEV, bootstrap, validation) == 0);

	/* 開始と停止が通れば streaming は対になる */
	CHECK(dt181_start(&DEV, context) == 0);
	CHECK(DEV.streaming);
	CHECK(dt181_stop(&DEV) == 0);
	CHECK(!DEV.streaming);

	/* 応答が無い (sim を外す) と停止は失敗し、streaming は残る */
	CHECK(dt181_start(&DEV, context) == 0);
	M.sim_armed = false;
	CHECK(dt181_stop(&DEV) != 0);
	CHECK(DEV.streaming);
}

/*
 * 選局のロック待ちは、呼び出し側の期限で打ち切る。
 * 模擬機材のチューナーは常にロックしない値を返し、時計は呼び出しごとに進む。
 */
static void test_tune_deadline(void)
{
	long full_writes, deadline_writes;

	mock_reset(&M);
	M.auto_fx = true;
	dt181_dev_init(&DEV, &OPS, &M);
	DEV.powered = true;
	CHECK(dt181_tune_terrestrial(&DEV, 491143000, false, 0) == -ETIMEDOUT);
	full_writes = M.write_calls;

	mock_reset(&M);
	M.auto_fx = true;
	M.now_step = 2000;
	dt181_dev_init(&DEV, &OPS, &M);
	DEV.powered = true;
	CHECK(dt181_tune_terrestrial(&DEV, 491143000, false, 3000) == -ETIMEDOUT);
	deadline_writes = M.write_calls;
	CHECK(deadline_writes * 2 < full_writes);

	/*
	 * レジスタ設定の途中でも期限で打ち切る。1 回の転送が長く掛かる状況を、
	 * 呼び出しごとに 2 秒進む時計で模擬する。期限 3 秒なら、設定手順 (十数回の転送) を
	 * 最後まで進めず、数回の転送で終わる。
	 */
	mock_reset(&M);
	M.auto_fx = true;
	M.now_step = 2000;
	dt181_dev_init(&DEV, &OPS, &M);
	DEV.powered = true;
	CHECK(dt181_tune_terrestrial(&DEV, 491143000, false, 3000) == -ETIMEDOUT);
	CHECK(M.write_calls <= 4);
	/* 期限なしでは、同じ時計でも設定手順を最後まで進める */
	mock_reset(&M);
	M.auto_fx = true;
	M.now_step = 2000;
	dt181_dev_init(&DEV, &OPS, &M);
	DEV.powered = true;
	CHECK(dt181_tune_terrestrial(&DEV, 491143000, false, 0) == -ETIMEDOUT);
	CHECK(M.write_calls > 10);
}

int main(void)
{
	test_expand_chunk();
	test_command_plain_framing();
	test_command_ctr_chaining();
	test_session_end_to_end();
	test_power_ordering();
	test_ts_synthetic();
	test_ts_key_count_range();
	test_ts_resync();
	test_certify_retry_policy();
	test_shutdown_wipes_session();
	test_stop_streaming_flag();
	test_tune_deadline();
	printf("%d checks, %d failures\n", checks, fails);
	return fails ? 1 : 0;
}
