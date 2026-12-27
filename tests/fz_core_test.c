// SPDX-License-Identifier: GPL-2.0-only
/*
 * GV-MVP/FZ 系の共通層 (driver/common/fz) の自動試験。
 *
 * 機器を模擬して、起動、Secure Auth の鍵導出、B-CAS 中継の暗号文、
 * 周期セキュアコマンド対のパラメータ導出、TS 復号、選局、再選局、
 * 終了処理の列を確認する。期待値は recgvmvpfz の自動試験で実機確認した
 * ゴールデンベクタ (導出鍵、INT の暗号文、周期対の導出値、合成 TS
 * パケット) と同じ値を使う。実機の代用ではない。
 *
 * build: gcc -Wall -Wextra -I driver/common/fz -I driver/common/dth11 \
 *            tests/fz_core_test.c driver/common/fz/fz_core.c \
 *            driver/common/fz/fz_bcas.c driver/common/fz/fz_tuner.c \
 *            driver/common/fz/fz_ts.c driver/common/dth11/dth11_crypto.c \
 *            -o fz_core_test
 */
#include "fz_core.h"
#include "fz_internal.h"
#include "fz_tables.h"
#include "fz_ts.h"

#include "dth11_crypto.h"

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

static int hexval(char c)
{
	if (c >= '0' && c <= '9')
		return c - '0';
	if (c >= 'a' && c <= 'f')
		return c - 'a' + 10;
	if (c >= 'A' && c <= 'F')
		return c - 'A' + 10;
	return -1;
}

static size_t unhex(u8 *out, const char *hex)
{
	size_t n = 0;

	while (hex[0] && hex[1]) {
		out[n++] = (u8)((hexval(hex[0]) << 4) | hexval(hex[1]));
		hex += 2;
	}
	return n;
}

/* ---- 模擬機材 ---- */

#define MAX_CALLS 8192
#define MAX_MSGS 128
#define MAX_SCRIPT 8
#define MAX_EVENTS 256

struct crec {
	u8 rt, req;
	u16 value, index;
	int len;
	u8 data[512];
};

struct script {
	u32 cmd_id;
	int used;
	u8 wire[FZ_SECURE_BLOCK_SIZE];
};

struct mock {
	struct crec calls[MAX_CALLS];
	int ncalls;

	u16 state;
	bool irq_ready;
	/* 真のとき、サブ 0x04 へ ACK だけを返し STATE_CHANGE を返さない
	 * (読み出しを止めた後に停止対を送った実機の失敗形) */
	bool drop_state_change;
	u8 bcas_state[2];
	u8 bcas_resp[512];

	u8 secure_in[FZ_SECURE_BLOCK_SIZE];
	u8 secure_out[FZ_SECURE_BLOCK_SIZE];
	struct script scripts[MAX_SCRIPT];
	int nscripts;

	u8 msgs[MAX_MSGS][64];
	int msg_lens[MAX_MSGS];
	int nmsg, msg_head;

	u8 bulk[870400];
	size_t bulk_len;
	int clear_halts;

	u8 i2c_regs[256];
	u8 i2c_pending;

	/* イベント列: 'A' = API (cmd, sub)、'S' = セキュア (cmd_id) */
	struct {
		char kind;
		u32 a, b;
	} events[MAX_EVENTS];
	int nevents;

	u8 last_bcas_cmd[512];
	int last_bcas_cmd_len;
};

static struct mock M;
static struct fz_dev DEV;

static void mock_reset(struct mock *m)
{
	memset(m, 0, sizeof(*m));
}

static void event(struct mock *m, char kind, u32 a, u32 b)
{
	if (m->nevents < MAX_EVENTS) {
		m->events[m->nevents].kind = kind;
		m->events[m->nevents].a = a;
		m->events[m->nevents].b = b;
		m->nevents++;
	}
}

static void queue_msg(struct mock *m, const u8 *data, int len)
{
	if (m->nmsg < MAX_MSGS) {
		memcpy(m->msgs[m->nmsg], data, (size_t)len);
		m->msg_lens[m->nmsg] = len;
		m->nmsg++;
	}
}

static void queue_ack(struct mock *m, u8 cmd)
{
	u8 ack[6] = { 0x10, 0x00, 0x03, 0x00, cmd, 0x00 };

	queue_msg(m, ack, sizeof(ack));
}

static void queue_state_change(struct mock *m)
{
	u8 sc[3] = { 0x20, 0x00, 0x00 };

	queue_msg(m, sc, sizeof(sc));
}

static u32 reg_of(u16 value, u16 index)
{
	return (((u32)value & 0xf00) << 8) | index;
}

static void split_decode(const u8 *p, u32 *v)
{
	*v = ((u32)p[0] << 16) | ((u32)p[1] << 24) | ((u32)p[2]) | ((u32)p[3] << 8);
}

/* 書かれたセキュアブロックから cmdId を読む (先頭 12 バイトは暗号化されない) */
static u32 written_cmd_id(const u8 *block)
{
	u8 head[12];
	u32 id;
	int i;

	for (i = 0; i < 12; i += 2) {
		head[i] = block[i + 1];
		head[i + 1] = block[i];
	}
	split_decode(head, &id);
	return id;
}

static void script_add(struct mock *m, u32 cmd_id, const u8 wire[FZ_SECURE_BLOCK_SIZE])
{
	struct script *s = &m->scripts[m->nscripts++];

	s->cmd_id = cmd_id;
	s->used = 0;
	memcpy(s->wire, wire, FZ_SECURE_BLOCK_SIZE);
}

static int mock_control_out(void *priv, u8 rt, u8 req, u16 value, u16 index,
			    const void *buf, size_t len, u32 timeout_ms)
{
	struct mock *m = priv;
	const u8 *data = buf;
	struct crec *c;
	u32 reg;
	(void)rt;
	(void)timeout_ms;

	if (m->ncalls < MAX_CALLS) {
		c = &m->calls[m->ncalls++];
		c->rt = rt;
		c->req = req;
		c->value = value;
		c->index = index;
		c->len = (int)len;
		memcpy(c->data, data, len < sizeof(c->data) ? len : sizeof(c->data));
	}
	if (req == FZ_REQ_REG) {
		reg = reg_of(value, index);
		if (reg >= FZ_REG_SECURE && reg < FZ_REG_SECURE + FZ_SECURE_BLOCK_SIZE)
			memcpy(m->secure_in + (reg - FZ_REG_SECURE), data, len);
		if (reg >= FZ_REG_BCAS_CMD && reg < FZ_REG_BCAS_CMD + 512) {
			if (reg == FZ_REG_BCAS_CMD) {
				m->last_bcas_cmd_len = (int)len;
				memcpy(m->last_bcas_cmd, data, len);
			}
		}
		if (reg == FZ_REG_BOOT_TRIG)
			m->state = FZ_STATE_SECURE;
		return (int)len;
	}
	if (req == FZ_REQ_API && len == 6) {
		u8 cmd = data[2], sub = data[5];

		event(m, 'A', cmd, sub);
		if (cmd == 0x08) {
			u32 id = written_cmd_id(m->secure_in);
			int i;

			event(m, 'S', id, 0);
			for (i = 0; i < m->nscripts; i++) {
				if (m->scripts[i].cmd_id == id && !m->scripts[i].used) {
					m->scripts[i].used = 1;
					memcpy(m->secure_out, m->scripts[i].wire,
					       FZ_SECURE_BLOCK_SIZE);
					break;
				}
			}
			queue_ack(m, cmd);
			return (int)len;
		}
		queue_ack(m, cmd);
		if (cmd == 0x05 && sub == 0x04) {
			if (!m->drop_state_change) {
				m->state = FZ_STATE_STOPPED;
				queue_state_change(m);
			}
		} else if (cmd == 0x05 && sub == 0x01) {
			m->state = FZ_STATE_TRC;
			queue_state_change(m);
		} else if (cmd == 0x01) {
			m->state = FZ_STATE_IDLE;
			queue_state_change(m);
		} else if (cmd == 0x04 && data[3] == 0x20) {
			m->state = FZ_STATE_TRC;
			queue_state_change(m);
		}
		return (int)len;
	}
	if (req == FZ_REQ_I2C && len == 1)
		m->i2c_pending = data[0];
	return (int)len;
}

static int mock_control_in(void *priv, u8 rt, u8 req, u16 value, u16 index,
			   void *buf, size_t len, u32 timeout_ms)
{
	struct mock *m = priv;
	u8 *data = buf;
	u32 reg;
	(void)rt;
	(void)timeout_ms;

	if (req == FZ_REQ_REG) {
		reg = reg_of(value, index);
		memset(data, 0, len);
		if (reg == FZ_REG_STATE) {
			data[0] = (u8)(m->state >> 8);
			data[1] = (u8)m->state;
		} else if (reg == FZ_REG_IRQ_STATUS) {
			data[1] = m->irq_ready ? 0x04 : 0x00;
		} else if (reg == FZ_REG_WINDOW) {
			memcpy(data, "MB8AC018", len < 8 ? len : 8);
		} else if (reg >= FZ_REG_SECURE && reg < FZ_REG_SECURE + FZ_SECURE_BLOCK_SIZE) {
			memcpy(data, m->secure_out + (reg - FZ_REG_SECURE), len);
		} else if (reg == FZ_REG_BCAS_STATE) {
			memcpy(data, m->bcas_state, len < 2 ? len : 2);
		} else if (reg >= FZ_REG_BCAS_RESP && reg < FZ_REG_BCAS_RESP + 512) {
			memcpy(data, m->bcas_resp + (reg - FZ_REG_BCAS_RESP), len);
		}
		return (int)len;
	}
	if (req == FZ_REQ_I2C) {
		if (value == 0x000f) {
			memset(data, 0, len);
		} else {
			size_t i;

			for (i = 0; i < len; i++)
				data[i] = m->i2c_regs[m->i2c_pending];
		}
		return (int)len;
	}
	return -EIO;
}

static int mock_bulk_out(void *priv, u8 ep, const void *buf, size_t len, u32 timeout_ms)
{
	struct mock *m = priv;
	(void)ep;
	(void)timeout_ms;

	if (m->bulk_len + len <= sizeof(m->bulk)) {
		memcpy(m->bulk + m->bulk_len, buf, len);
		m->bulk_len += len;
	}
	return (int)len;
}

static int mock_interrupt_in(void *priv, u8 ep, void *buf, size_t len, u32 timeout_ms)
{
	struct mock *m = priv;
	int n;
	(void)ep;
	(void)timeout_ms;

	if (m->msg_head >= m->nmsg)
		return -ETIMEDOUT;
	n = m->msg_lens[m->msg_head];
	if ((size_t)n > len)
		n = (int)len;
	memcpy(buf, m->msgs[m->msg_head], (size_t)n);
	m->msg_head++;
	return n;
}

static int mock_clear_halt(void *priv, u8 ep)
{
	struct mock *m = priv;
	(void)ep;

	m->clear_halts++;
	return 0;
}

static void mock_msleep(void *priv, unsigned int ms)
{
	(void)priv;
	(void)ms;
}

static const struct fz_ops mock_ops = {
	.control_in = mock_control_in,
	.control_out = mock_control_out,
	.bulk_out = mock_bulk_out,
	.interrupt_in = mock_interrupt_in,
	.clear_halt = mock_clear_halt,
	.msleep = mock_msleep,
};

static void setup(void)
{
	mock_reset(&M);
	fz_dev_init(&DEV, &mock_ops, &M, FZ_EP_FW_OUT, FZ_EP_TS_IN, FZ_EP_INT_IN);
}

/* ---- 応答ブロックの組み立て (試験側) ---- */

static void put_split(u8 *dst, u32 v)
{
	dst[0] = (u8)(v >> 16);
	dst[1] = (u8)(v >> 24);
	dst[2] = (u8)v;
	dst[3] = (u8)(v >> 8);
}

/* decoded の 32 ビット値 v を、wireDword で v に戻る並びで置く */
static void put_param(u8 *block, int i, u32 v)
{
	u8 *p = block + 16 + i * 4;

	p[0] = (u8)(v >> 16);
	p[1] = (u8)(v >> 24);
	p[2] = (u8)v;
	p[3] = (u8)(v >> 8);
}

static void swap16n(u8 *buf, size_t count)
{
	size_t i;

	for (i = 0; i + 1 < count; i += 2) {
		u8 t = buf[i];

		buf[i] = buf[i + 1];
		buf[i + 1] = t;
	}
}

/* 平文の応答ブロックから、平文応答の wire 形式を作る */
static void wire_plain(u8 wire[FZ_SECURE_BLOCK_SIZE], const u8 plain[FZ_SECURE_BLOCK_SIZE])
{
	memcpy(wire, plain, FZ_SECURE_BLOCK_SIZE);
	swap16n(wire, 510);
}

/* 平文の応答ブロックから、暗号化応答の wire 形式を作る */
static void wire_encrypted(u8 wire[FZ_SECURE_BLOCK_SIZE], const u8 plain[FZ_SECURE_BLOCK_SIZE],
			   const u8 key[16])
{
	struct dth11_aes aes;
	u8 prev[16];
	u8 region[496];
	size_t off;
	int i;

	memcpy(region, plain + 12, sizeof(region));
	dth11_aes_set_key(&aes, key);
	memset(prev, 0, sizeof(prev));
	for (off = 0; off < sizeof(region); off += 16) {
		u8 in[16];

		for (i = 0; i < 16; i++)
			in[i] = (u8)(region[off + i] ^ prev[i]);
		dth11_aes_encrypt_block(&aes, in, region + off);
		memcpy(prev, region + off, 16);
	}
	memcpy(wire, plain, FZ_SECURE_BLOCK_SIZE);
	for (i = 0; i < 248; i++) {
		wire[12 + i * 2] = region[i * 2 + 1];
		wire[12 + i * 2 + 1] = region[i * 2];
	}
	swap16n(wire, 510);
}

static const char golden_key_hex[] = "fef4355013e13eca50d15ed4fea9e7d8";

/* CER_START の応答 (実機の decoded 先頭 40 バイトが正本) を wire で返す */
static void script_cer_start(struct mock *m, u32 status)
{
	u8 decoded[256];
	u8 plain[FZ_SECURE_BLOCK_SIZE];
	u8 wire[FZ_SECURE_BLOCK_SIZE];
	size_t i;

	memset(decoded, 0, sizeof(decoded));
	unhex(decoded, "00000000e504b492ed8c58564ecd1a6c683f05bf933af7099e573bf67ad76b8"
		       "ecaab56d700000001");
	memset(plain, 0, sizeof(plain));
	put_split(plain, 0x01010000);
	put_split(plain + 4, status);
	put_split(plain + 8, 9);
	for (i = 0; i < 9; i++) {
		u32 v = (u32)decoded[4 + i * 4] | ((u32)decoded[5 + i * 4] << 8) |
			((u32)decoded[6 + i * 4] << 16) | ((u32)decoded[7 + i * 4] << 24);

		put_param(plain, (int)i, v);
	}
	wire_plain(wire, plain);
	script_add(m, 0x01010000, wire);
}

static void script_status(struct mock *m, u32 cmd_id, u32 status, u32 param_count)
{
	u8 plain[FZ_SECURE_BLOCK_SIZE];
	u8 wire[FZ_SECURE_BLOCK_SIZE];

	memset(plain, 0, sizeof(plain));
	put_split(plain, cmd_id);
	put_split(plain + 4, status);
	put_split(plain + 8, param_count);
	wire_plain(wire, plain);
	script_add(m, cmd_id, wire);
}

/* ---- 試験 ---- */

static void test_auth_golden(void)
{
	u8 decoded[256];
	u8 challenge_hash[20];
	u8 key[16], want[16];

	memset(decoded, 0, sizeof(decoded));
	unhex(decoded, "00000000e504b492ed8c58564ecd1a6c683f05bf933af7099e573bf67ad76b8"
		       "ecaab56d700000001");
	CHECK(fz_password_index(0x01) == 3);
	unhex(want, golden_key_hex);
	fz_derive_session_key(decoded, fz_password_list[3], challenge_hash, key);
	CHECK(!memcmp(key, want, 16));
}

static void test_auth_flow(void)
{
	u8 want[16];

	setup();
	M.state = FZ_STATE_SECURE;
	script_cer_start(&M, 0);
	script_status(&M, 0x01020000, 0, 0);
	CHECK(fz_authenticate(&DEV) == 0);
	CHECK(DEV.has_session_key);
	unhex(want, golden_key_hex);
	CHECK(!memcmp(DEV.session_key, want, 16));
	CHECK(DEV.pair_counter == 1);
}

static void test_auth_rejected(void)
{
	setup();
	M.state = FZ_STATE_SECURE;
	/* 解放済み IDLE では CER_START が status 1 で拒否される */
	script_cer_start(&M, 1);
	CHECK(fz_authenticate(&DEV) == -EACCES);
	CHECK(!DEV.has_session_key);
}

static void test_periodic_golden(void)
{
	u8 resp[FZ_SECURE_BLOCK_SIZE];
	u8 key[16], got[20], want[20];

	memset(resp, 0, sizeof(resp));
	unhex(resp, "02010200000000000000000883bbdada"
		    "4b7ce9c7542bddfdc5097d1f59f9b2597072d1a65941c9173aea33f3234a3e"
		    "ecc37e5785a4b8cedb2177567a");
	unhex(key, golden_key_hex);
	fz_secure_process_response(resp, key);
	fz_pair_params(resp, 7, got);
	unhex(want, "eacb51b09442afa25ea5d00b8e8511dd4311b3e3");
	CHECK(!memcmp(got, want, 20));
}

static void test_bcas_int_golden(void)
{
	static const u8 apdu[5] = { 0x90, 0x30, 0x00, 0x00, 0x00 };
	u8 want[16];

	setup();
	unhex(DEV.session_key, golden_key_hex);
	DEV.has_session_key = true;
	CHECK(fz_bcas_send(&DEV, apdu, sizeof(apdu)) == 0);
	unhex(want, "b2255c42d31b1b353f96713c1c57833f");
	CHECK(M.last_bcas_cmd_len == 16);
	CHECK(!memcmp(M.last_bcas_cmd, want, 16));
}

static void test_ts_golden(void)
{
	u8 key[16];
	u8 pkt[188];
	int i;

	unhex(key, "24ac99564e7c248d8e9b8a80a5446678");
	unhex(pkt, "47400090e3aa4bfdda0b894e28ec9fcf9269844f44e746f621cc99ce7950987db5a7f9"
		   "7277dde2ec975c26ce3e266a6d403e3897929516f471a268781b2bd3f8452894ab239af"
		   "8e93a4e4d2d2fa4550ff64da5da9fde6d336139cec4eb37254b641d0fdb504045d621d2"
		   "dd364bf04758a7b9e0e2a47375373833a82d863e8694495b24d53c86fabb44c743acbca"
		   "8cbbc1062c81027e2586dfd391565f64a816a3dab41d8e7d09a5dd8aeeff9409b8fff92"
		   "6b48c6f91f991978d16c04");
	CHECK(fz_ts_decrypt_packet(key, pkt));
	for (i = 0; i < 184; i++)
		CHECK(pkt[4 + i] == (u8)i);
	CHECK(pkt[3] == 0x10);
	/* 平文パケットは触らない */
	memset(pkt, 0, sizeof(pkt));
	pkt[0] = 0x47;
	pkt[3] = 0x10;
	CHECK(!fz_ts_decrypt_packet(key, pkt));
}

static void test_boot(void)
{
	u8 fw[1024];
	u16 state = 0;
	size_t i;

	setup();
	M.state = FZ_STATE_RESIDENT;
	M.irq_ready = true;
	for (i = 0; i < sizeof(fw); i++)
		fw[i] = (u8)(i * 7 + 1);
	CHECK(fz_boot(&DEV, fw, sizeof(fw), &state) == 0);
	CHECK(state == FZ_STATE_SECURE);
	CHECK(M.bulk_len == sizeof(fw));
	CHECK(!memcmp(M.bulk, fw, sizeof(fw)));
	/* 投入済みでは何もしない */
	M.bulk_len = 0;
	CHECK(fz_boot(&DEV, fw, sizeof(fw), &state) == 0);
	CHECK(M.bulk_len == 0);
}

static void test_tables(void)
{
	CHECK(FZ_TRC_PARAM_COUNT == 21);
	CHECK(FZ_SIGNAL_TABLE_COUNT == 100);
	CHECK(FZ_PID_FILTER_COUNT == 42);
	CHECK(sizeof(fz_tbl_demod_init) / sizeof(fz_tbl_demod_init[0]) == 26);
	CHECK(sizeof(fz_tbl_tuner_init) / sizeof(fz_tbl_tuner_init[0]) == 2);
	CHECK(fz_tbl_tuner_init[0].len == 36);
	/* PID フィルタ先頭はヘッダ的書き込み、続いて CAT / NIT / SDT / EIT */
	CHECK(fz_pid_filter_ch27[1][2] == 0x80 && fz_pid_filter_ch27[1][3] == 0x01);
	CHECK((((fz_pid_filter_ch27[2][2] & 0x1f) << 8) | fz_pid_filter_ch27[2][3]) == 0x010);
	CHECK((((fz_pid_filter_ch27[3][2] & 0x1f) << 8) | fz_pid_filter_ch27[3][3]) == 0x011);
	CHECK((((fz_pid_filter_ch27[4][2] & 0x1f) << 8) | fz_pid_filter_ch27[4][3]) == 0x012);
}

static void test_tune(void)
{
	bool locked = false;
	int strength = -1;
	u32 freq = 0, divider = 0;
	int i, found = 0;

	setup();
	M.i2c_regs[0x80] = 0xa8; /* (0x80 & 0x28) != 0 かつ 0x80 ビットでロック */
	M.i2c_regs[0x8b] = 0x00;
	M.i2c_regs[0x8c] = 0x00;
	M.i2c_regs[0x8d] = 21; /* raw 21 < table[0] 22 で強度 100 */
	fz_pll_divider(27, &freq, &divider);
	CHECK(freq == 557143);
	CHECK(divider == 0x8b49);
	CHECK(fz_tune(&DEV, 27, &locked, &strength) == 0);
	CHECK(locked);
	CHECK(strength == 100);
	for (i = 0; i < M.ncalls; i++) {
		static const u8 pll[6] = { 0xfe, 0xc0, 0x0d, 0x49, 0x0e, 0x8b };

		if (M.calls[i].req == FZ_REQ_I2C && M.calls[i].len == 6 &&
		    !memcmp(M.calls[i].data, pll, 6))
			found = 1;
	}
	CHECK(found);
}

/*
 * INT 応答の平文 (FF 00 FF 00 の後ろがカード応答) を作り、セッション鍵で
 * 暗号化して模擬機材へ置く。呼び出し側で DEV へセッション鍵を設定してから使う。
 * カード ID は応答の [50:58] (全体では [54:62]) に既知の値を置く。
 */
static void prepare_bcas_int(void)
{
	struct dth11_aes aes;
	u8 key[16];
	u8 plain_card[64];
	u8 prev[16];
	size_t off;
	int i;

	unhex(key, golden_key_hex);
	memset(plain_card, 0, sizeof(plain_card));
	plain_card[0] = 0xff;
	plain_card[2] = 0xff;
	{
		static const u8 id[8] = { 0xf9, 0x2e, 0xff, 0x63, 0x37, 0x08, 0x8c, 0xdb };

		memcpy(plain_card + 4 + 50, id, 8);
	}
	dth11_aes_set_key(&aes, key);
	memset(prev, 0, sizeof(prev));
	for (off = 0; off < sizeof(plain_card); off += 16) {
		u8 in[16];

		for (i = 0; i < 16; i++)
			in[i] = (u8)(plain_card[off + i] ^ prev[i]);
		dth11_aes_encrypt_block(&aes, in, M.bcas_resp + off);
		memcpy(prev, M.bcas_resp + off, 16);
	}
	M.bcas_state[0] = 0x30 | 0x00;
	M.bcas_state[1] = 62; /* 応答長 (4 + 58) */
}

static void test_bcas_init(void)
{
	static const u8 contents[16] = {
		0x01, 0x23, 0x45, 0x67, 0x89, 0xab, 0xcd, 0xef,
		0x10, 0x32, 0x54, 0x76, 0x98, 0xba, 0xdc, 0xfe,
	};
	struct fz_card_info info;
	u8 key[16];

	setup();
	unhex(key, golden_key_hex);
	memcpy(DEV.session_key, key, 16);
	DEV.has_session_key = true;
	prepare_bcas_int();

	/* 04020200 と retain の応答 */
	{
		u8 plain[FZ_SECURE_BLOCK_SIZE];
		u8 wire[FZ_SECURE_BLOCK_SIZE];

		memset(plain, 0, sizeof(plain));
		put_split(plain, 0x04020200);
		put_split(plain + 8, 4);
		wire_plain(wire, plain);
		script_add(&M, 0x04020200, wire);
		script_add(&M, 0x04020200, wire);

		memset(plain, 0, sizeof(plain));
		put_split(plain, 0x07010600);
		put_split(plain + 8, 3);
		memcpy(plain + 16, contents, 16);
		wire_encrypted(wire, plain, key);
		script_add(&M, 0x07010600, wire);
	}

	CHECK(fz_bcas_init(&DEV, &info) == 0);
	CHECK(info.card_id == 17955569565962898651ULL);
	CHECK(DEV.has_contents_key);
	CHECK(!memcmp(DEV.contents_key, contents, 16));
}

/*
 * カード提供の中継 (fz_bcas_relay) と、リーダ初期化だけの入口
 * (fz_bcas_init_reader)。リーダ初期化では Contents Key を取得せず、
 * 中継は任意の APDU を往復させて平文の応答を返す。
 */
static void test_bcas_relay(void)
{
	static const u8 apdu[5] = { 0x90, 0x30, 0x00, 0x00, 0x00 };
	static const u8 id[8] = { 0xf9, 0x2e, 0xff, 0x63, 0x37, 0x08, 0x8c, 0xdb };
	struct fz_card_info info;
	u8 key[16];
	u8 resp[512];
	size_t resp_len = 0;

	setup();
	unhex(key, golden_key_hex);
	memcpy(DEV.session_key, key, 16);
	DEV.has_session_key = true;
	prepare_bcas_int();

	/* リーダ初期化だけでは Contents Key を持たない */
	CHECK(fz_bcas_init_reader(&DEV, &info) == 0);
	CHECK(info.card_id == 17955569565962898651ULL);
	CHECK(!DEV.has_contents_key);

	/* 中継: 応答は先頭 4 バイトを取り除いた平文 (58 バイト + 埋め草 2 バイト) */
	CHECK(fz_bcas_relay(&DEV, apdu, sizeof(apdu), resp, sizeof(resp), &resp_len) == 0);
	CHECK(resp_len == 60);
	CHECK(!memcmp(resp + 50, id, 8));
	CHECK(resp[58] == 0 && resp[59] == 0);

	/* 上限ちょうどの APDU は送れる */
	{
		u8 max_apdu[FZ_BCAS_APDU_MAX];

		memset(max_apdu, 0, sizeof(max_apdu));
		CHECK(fz_bcas_send(&DEV, max_apdu, sizeof(max_apdu)) == 0);
	}

	/* 上限を超える APDU は送らずに失敗する */
	{
		u8 big[FZ_BCAS_APDU_MAX + 1];

		memset(big, 0, sizeof(big));
		CHECK(fz_bcas_relay(&DEV, big, sizeof(big), resp, sizeof(resp), &resp_len) ==
		      -EINVAL);
	}

	/* セッション鍵が無いときは中継できない */
	DEV.has_session_key = false;
	CHECK(fz_bcas_relay(&DEV, apdu, sizeof(apdu), resp, sizeof(resp), &resp_len) ==
	      -ENOKEY);
}

/*
 * 実機の応答の形に合わせた中継試験。実機の INT 応答は 272 バイトで、
 * 先頭に FF 00 FF 00 は無く、[48:64] の 16 バイト (カード ID を含む)
 * が末尾まで繰り返される。この形は参照側 (Python の初期検証と Go の
 * recgvmvpfz) でも復号後の応答としてそのまま観測されており、応答の
 * 形は機器側の性質である。ここでは中継がこの形を、窓読み 5 チャンク
 * (64, 64, 64, 64, 16) をまたいで崩さずそのまま返すことを固定する。
 */
static void prepare_bcas_resp272(u8 plain[272])
{
	static const u8 tail[16] = {
		0x58, 0x6b, 0xf9, 0x2e, 0xff, 0x63, 0x37, 0x08,
		0x8c, 0xdb, 0xac, 0x23, 0x87, 0x89, 0x6b, 0x7e,
	};
	struct dth11_aes aes;
	u8 key[16];
	u8 prev[16];
	size_t off;
	int i;

	unhex(key, golden_key_hex);
	for (i = 0; i < 48; i++)
		plain[i] = (u8)(0x40 + i);
	for (off = 48; off < 272; off += 16)
		memcpy(plain + off, tail, 16);
	dth11_aes_set_key(&aes, key);
	memset(prev, 0, sizeof(prev));
	for (off = 0; off < 272; off += 16) {
		u8 in[16];

		for (i = 0; i < 16; i++)
			in[i] = (u8)(plain[off + i] ^ prev[i]);
		dth11_aes_encrypt_block(&aes, in, M.bcas_resp + off);
		memcpy(prev, M.bcas_resp + off, 16);
	}
	M.bcas_state[0] = 0x30 | (272 >> 8); /* ニブル 3 と応答長の上位 */
	M.bcas_state[1] = 272 & 0xff;
}

static void test_bcas_relay_real_shape(void)
{
	static const u8 apdu_int[5] = { 0x90, 0x30, 0x00, 0x00, 0x00 };
	static const u8 apdu_idi[5] = { 0x90, 0x32, 0x00, 0x00, 0x00 };
	u8 key[16];
	u8 plain[272];
	u8 resp[512];
	size_t resp_len = 0;

	setup();
	unhex(key, golden_key_hex);
	memcpy(DEV.session_key, key, 16);
	DEV.has_session_key = true;
	prepare_bcas_resp272(plain);

	/* 272 バイトの応答がバイト単位でそのまま返る */
	CHECK(fz_bcas_relay(&DEV, apdu_int, sizeof(apdu_int), resp, sizeof(resp),
			    &resp_len) == 0);
	CHECK(resp_len == 272);
	CHECK(!memcmp(resp, plain, 272));

	/* IDI でも同じ形 (実機では両 APDU とも同じ 272 バイトの応答) */
	resp_len = 0;
	CHECK(fz_bcas_relay(&DEV, apdu_idi, sizeof(apdu_idi), resp, sizeof(resp),
			    &resp_len) == 0);
	CHECK(resp_len == 272);
	CHECK(!memcmp(resp, plain, 272));
}

/* API イベント (cmd, sub) の最初の出現位置。無ければ -1 */
static int event_index(struct mock *m, u8 cmd, u8 sub)
{
	int i;

	for (i = 0; i < m->nevents; i++) {
		if (m->events[i].kind == 'A' && m->events[i].a == cmd &&
		    m->events[i].b == sub)
			return i;
	}
	return -1;
}

static int event_count(struct mock *m, u8 cmd, u8 sub)
{
	int i, n = 0;

	for (i = 0; i < m->nevents; i++) {
		if (m->events[i].kind == 'A' && m->events[i].a == cmd &&
		    m->events[i].b == sub)
			n++;
	}
	return n;
}

/*
 * 再選局の列: TRC 状態 (受信中の定常値 0x0002) から、停止対 (0x04 → 0x01)、
 * 選局、START の順で進み、TRC ファームの再投入 (API 0x04 とバルク送信) が
 * 無いことを確認する。
 */
static void test_retune(void)
{
	bool locked = false;
	int strength = -1;
	u16 state = 0;
	int i04, i01, i02;

	setup();
	M.state = FZ_STATE_TRC_IRQ;
	M.i2c_regs[0x80] = 0xa8; /* test_tune と同じロック条件 */
	M.i2c_regs[0x8b] = 0x00;
	M.i2c_regs[0x8c] = 0x00;
	M.i2c_regs[0x8d] = 21;

	CHECK(fz_stop_pair(&DEV, &state) == 0);
	CHECK(state == FZ_STATE_TRC);
	CHECK(fz_tune(&DEV, 27, &locked, &strength) == 0);
	CHECK(locked);
	CHECK(fz_start_stream(&DEV) == 0);

	i04 = event_index(&M, 0x05, 0x04);
	i01 = event_index(&M, 0x05, 0x01);
	i02 = event_index(&M, 0x05, 0x02);
	CHECK(i04 >= 0);
	CHECK(i01 > i04);
	CHECK(i02 > i01);
	/* TRC の再投入は無い (投入開始と有効化はどちらも API 0x04) */
	CHECK(event_index(&M, 0x04, 0x00) < 0);
	CHECK(M.bulk_len == 0);
}

static void test_stop_pair_states(void)
{
	u16 state = 0;

	/* TRC (0x0001) からは両段を送る */
	setup();
	M.state = FZ_STATE_TRC;
	CHECK(fz_stop_pair(&DEV, &state) == 0);
	CHECK(state == FZ_STATE_TRC);
	CHECK(event_count(&M, 0x05, 0x04) == 1);
	CHECK(event_count(&M, 0x05, 0x01) == 1);

	/* 受信中の定常値 (0x0002) からも両段を送る */
	setup();
	M.state = FZ_STATE_TRC_IRQ;
	CHECK(fz_stop_pair(&DEV, &state) == 0);
	CHECK(state == FZ_STATE_TRC);
	CHECK(event_count(&M, 0x05, 0x04) == 1);
	CHECK(event_count(&M, 0x05, 0x01) == 1);

	/* 停止の 1 段目が済んだ状態 (0x0004) からは 2 段目だけを送る */
	setup();
	M.state = FZ_STATE_STOPPED;
	CHECK(fz_stop_pair(&DEV, &state) == 0);
	CHECK(state == FZ_STATE_TRC);
	CHECK(event_count(&M, 0x05, 0x04) == 0);
	CHECK(event_count(&M, 0x05, 0x01) == 1);

	/* IDLE からは対の対象ではなく、何も送らずに失敗する */
	setup();
	M.state = FZ_STATE_IDLE;
	CHECK(fz_stop_pair(&DEV, &state) != 0);
	CHECK(state == FZ_STATE_IDLE);
	CHECK(M.nevents == 0);
}

/*
 * 実機で観測された失敗の形: サブ 0x04 へ ACK は返るが STATE_CHANGE が
 * 来ず、STATE も動かない (読み出しを止めた後に停止対を送った場合)。
 * このとき停止対は 2 段目へ進まず、失敗として返ることを確認する
 * (対が進んだ前提で選局へ進ませないため)。
 */
static void test_stop_pair_stuck(void)
{
	u16 state = 0;

	setup();
	M.state = FZ_STATE_TRC_IRQ;
	M.drop_state_change = true;
	CHECK(fz_stop_pair(&DEV, &state) == -ETIMEDOUT);
	CHECK(state == FZ_STATE_TRC_IRQ);
	CHECK(event_count(&M, 0x05, 0x04) == 1);
	CHECK(event_count(&M, 0x05, 0x01) == 0);
}

static void test_shutdown(void)
{
	u16 state = 0;
	int i, s_count = 0;
	static const char want_seq[] = "SAAASS";
	char seq[16];
	int n = 0;

	setup();
	M.state = FZ_STATE_TRC_IRQ;
	unhex(DEV.session_key, golden_key_hex);
	DEV.has_session_key = true;
	/* 解放の status は公式の実測どおり (3, 2) = 2、(9, 0) = 0x00020018 */
	script_status(&M, 0x07030400, 2, 0);
	script_status(&M, 0x07030400, 0, 0);
	script_status(&M, 0x07030400, 0x00020018, 0);
	fz_shutdown(&DEV);
	CHECK(fz_read_state(&DEV, &state) == 0);
	CHECK(state == FZ_STATE_IDLE);
	for (i = 0; i < M.nevents && n < 15; i++) {
		if (M.events[i].kind == 'S') {
			CHECK(M.events[i].a == 0x07030400);
			seq[n++] = 'S';
			s_count++;
		} else if (M.events[i].kind == 'A' && M.events[i].a != 0x08) {
			seq[n++] = 'A';
		}
	}
	seq[n] = '\0';
	CHECK(s_count == 3);
	CHECK(!strcmp(seq, want_seq));
	/* 終了後はセッション状態が破棄されている */
	CHECK(!DEV.has_session_key);
	CHECK(!DEV.has_contents_key);
	CHECK(DEV.pair_counter == 0);
}

int main(void)
{
	test_auth_golden();
	test_auth_flow();
	test_auth_rejected();
	test_periodic_golden();
	test_bcas_int_golden();
	test_ts_golden();
	test_boot();
	test_tables();
	test_tune();
	test_bcas_init();
	test_bcas_relay();
	test_bcas_relay_real_shape();
	test_retune();
	test_stop_pair_states();
	test_stop_pair_stuck();
	test_shutdown();
	printf("fz_core_test: %d checks, %d failures\n", checks, fails);
	return fails ? 1 : 0;
}
