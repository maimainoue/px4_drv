/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * GV-MVP/HZ2W の受信の共通層 (driver/common/hz2w/hz2w_rx.c) の自動試験。
 *
 * 確認するのは、次の点。
 *   - 復調器の初期化、解除、選局、ストリームの開始、ロックと C/N の読み出し、停止が、rechz2w (MIT) の同じ手順が出す
 *     制御転送と待ちの列 (tests/hz2w_rx_golden.inc) と、1 件ずつ一致すること。応答は列の値を返し、結果も確かめる。
 *   - 各区間で、どの制御転送が失敗 (-EIO、-ENODEV)、短い転送、状態の異常になっても、関数が失敗を返し、
 *     その後の制御転送と待ちを出さないこと。
 *   - 範囲外の引数が、制御転送を出さずに失敗すること。周波数、C/N の換算。
 *   - ロックの待ちが、絶対期限で有限時間に終わること (読み出しや待ちで期限が延びない)。
 * 列は、rechz2w を模擬の制御転送の上で動かして出したもので、実機の通信記録ではない。実機の代用ではない。
 *
 * build: gcc -Wall -Wextra -I driver/common/hz2w -I driver/common/asv5211 tests/hz2w_rx_test.c \
 *            driver/common/hz2w/hz2w_rx.c driver/common/hz2w/hz2w_auth.c driver/common/asv5211/asv5211.c -o hz2w_rx_test
 */
#include "hz2w_rx.h"
#include "hz2w_auth.h"
#include "asv5211_internal.h"

#include <stdarg.h>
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

struct event {
	char kind; /* 'M' 区間の名前、'C' 制御転送、'S' 待ち */
	u8 request;
	u16 value;
	u16 index;
	u16 length;
	const char *text; /* M: 名前、C: 応答の 16 進 */
};

static const struct event golden[] = {
#include "hz2w_rx_golden.inc"
};
#define GOLDEN_COUNT (sizeof(golden) / sizeof(golden[0]))

struct freq_entry {
	unsigned int channel;
	u32 hz;
	u16 code;
};
static const struct freq_entry freqs[] = {
#include "hz2w_rx_freq.inc"
};

/* ---- 列を再生する模擬機材 ---- */

struct replay {
	size_t pos;
	unsigned int calls;	/* 制御転送の呼び出し回数 (失敗した呼び出しも含む) */
	int mismatch;		/* 列と合わない要求の数 */
	int fail_call;		/* この番号 (0 から) の制御転送を失敗させる。-1 は失敗させない */
	int fail_code;
	int short_call;		/* この番号の制御転送を 1 バイト短く返す */
	int bad_status_call;	/* この番号の応答の先頭 (状態) を 0 にする */
	u64 clock_ms;
};

static void replay_reset(struct replay *r, size_t pos)
{
	memset(r, 0, sizeof(*r));
	r->pos = pos;
	r->fail_call = r->short_call = r->bad_status_call = -1;
	r->clock_ms = 1000;
}

static int hexval(char c)
{
	return c >= 'a' ? c - 'a' + 10 : c - '0';
}

static int replay_control(void *priv, u8 request_type, u8 request, u16 value, u16 index, void *buf, u16 len)
{
	struct replay *r = priv;
	const struct event *e;
	const unsigned int call = r->calls++;
	size_t i, n;
	u8 *out = buf;

	if (request_type != 0xc0 || r->pos >= GOLDEN_COUNT || golden[r->pos].kind != 'C') {
		r->mismatch++;
		return -EIO;
	}
	e = &golden[r->pos];
	if (e->request != request || e->value != value || e->index != index || e->length != len) {
		printf("MISMATCH at event %zu: got req %02x val %04x idx %04x len %u, want req %02x val %04x idx %04x len %u\n",
		       r->pos, request, value, index, len, e->request, e->value, e->index, e->length);
		r->mismatch++;
		return -EIO;
	}
	r->pos++;
	if ((int)call == r->fail_call)
		return r->fail_code;
	n = strlen(e->text) / 2;
	for (i = 0; i < n && i < len; i++)
		out[i] = (u8)((hexval(e->text[2 * i]) << 4) | hexval(e->text[2 * i + 1]));
	if ((int)call == r->bad_status_call && len)
		out[0] = 0;
	if ((int)call == r->short_call)
		return len - 1;
	return len;
}

static void replay_msleep(void *priv, unsigned int ms)
{
	struct replay *r = priv;

	if (r->pos >= GOLDEN_COUNT || golden[r->pos].kind != 'S' || golden[r->pos].value != ms) {
		printf("MISMATCH at event %zu: unexpected sleep %u ms\n", r->pos, ms);
		r->mismatch++;
		return;
	}
	r->pos++;
	r->clock_ms += ms;
}

static u64 replay_now(void *priv)
{
	return ((struct replay *)priv)->clock_ms;
}

static void replay_log(void *priv, int level, const char *fmt, ...)
{
	(void)priv;
	(void)level;
	(void)fmt;
}

static const struct asv5211_ops replay_ops = { replay_control, replay_msleep, replay_now, replay_log };

/* ---- 区間 ---- */

#define FREQ_27CH_HZ 557142857u

static int run_demod_init0(struct asv5211_bridge *b) { return hz2w_rx_demod_init(b, 0); }
static int run_demod_init1(struct asv5211_bridge *b) { return hz2w_rx_demod_init(b, 1); }
static int run_unlock(struct asv5211_bridge *b) { return hz2w_rx_unlock(b); }
static int run_tune0(struct asv5211_bridge *b) { return hz2w_rx_tune(b, 0, FREQ_27CH_HZ); }
static int run_tune1(struct asv5211_bridge *b) { return hz2w_rx_tune(b, 1, FREQ_27CH_HZ); }
static int run_start0(struct asv5211_bridge *b) { return hz2w_rx_stream_start(b, 0); }
static int run_start1(struct asv5211_bridge *b) { return hz2w_rx_stream_start(b, 1); }
static int run_stop0(struct asv5211_bridge *b) { return hz2w_rx_stream_stop(b, 0); }
static int run_stop1(struct asv5211_bridge *b) { return hz2w_rx_stream_stop(b, 1); }

static int run_lock(struct asv5211_bridge *b, unsigned int tuner)
{
	bool locked = false;
	u8 r80 = 0xee, rb0 = 0xee;
	int ret = hz2w_rx_lock(b, tuner, &locked, &r80, &rb0);

	if (ret)
		return ret;
	/* 列の応答: 0x80 は 0x00、0xb0 は 0xa9 (ロック) */
	return locked && r80 == 0x00 && rb0 == 0xa9 ? 0 : -EPROTO;
}
static int run_lock0(struct asv5211_bridge *b) { return run_lock(b, 0); }
static int run_lock1(struct asv5211_bridge *b) { return run_lock(b, 1); }

static int run_cnr(struct asv5211_bridge *b, unsigned int tuner)
{
	u32 raw = 0;
	int ret = hz2w_rx_cnr_raw(b, tuner, &raw);

	if (ret)
		return ret;
	/* 列の応答: 0x00 0x3a 0x98 (15000)。32 - 15000 / 2000 = 24.5 dB */
	return raw == 15000 && hz2w_rx_cnr_centi_db(raw) == 2450 ? 0 : -EPROTO;
}
static int run_cnr0(struct asv5211_bridge *b) { return run_cnr(b, 0); }
static int run_cnr1(struct asv5211_bridge *b) { return run_cnr(b, 1); }

struct segment {
	const char *name;
	int (*run)(struct asv5211_bridge *b);
};

static const struct segment segments[] = {
	{ "t0.init_demod", run_demod_init0 }, { "t0.unlock", run_unlock }, { "t0.tune", run_tune0 },
	{ "t0.stream_start", run_start0 }, { "t0.lock", run_lock0 }, { "t0.cnr", run_cnr0 },
	{ "t0.stream_stop", run_stop0 },
	{ "t1.init_demod0", run_demod_init0 }, { "t1.init_demod", run_demod_init1 }, { "t1.unlock", run_unlock },
	{ "t1.tune", run_tune1 }, { "t1.stream_start", run_start1 }, { "t1.lock", run_lock1 },
	{ "t1.cnr", run_cnr1 }, { "t1.stream_stop", run_stop1 },
};
#define SEGMENT_COUNT (sizeof(segments) / sizeof(segments[0]))

/* 区間の名前の位置 (名前の次のイベントの番号)。なければ GOLDEN_COUNT */
static size_t segment_start(const char *name)
{
	size_t i;

	for (i = 0; i < GOLDEN_COUNT; i++)
		if (golden[i].kind == 'M' && !strcmp(golden[i].text, name))
			return i + 1;
	return GOLDEN_COUNT;
}

/* 区間の終わり (次の名前か、列の終わり) */
static size_t segment_end(size_t start)
{
	size_t i = start;

	while (i < GOLDEN_COUNT && golden[i].kind != 'M')
		i++;
	return i;
}

/* 全区間を、列の順に続けて実行する。1 件でも違えば、不一致として数える。 */
static void test_golden_sequence(void)
{
	struct replay r;
	struct asv5211_bridge b;
	size_t s;

	/* 列の区間の順序が、この試験の区間の表と同じこと */
	{
		size_t i, k = 0;

		for (i = 0; i < GOLDEN_COUNT; i++)
			if (golden[i].kind == 'M') {
				CHECK(k < SEGMENT_COUNT && !strcmp(golden[i].text, segments[k].name));
				k++;
			}
		CHECK(k == SEGMENT_COUNT);
	}
	replay_reset(&r, 0);
	asv5211_bridge_init(&b, &replay_ops, &r);
	for (s = 0; s < SEGMENT_COUNT; s++) {
		/* 次のイベントが、この区間の名前であること。名前を読み進めて実行する */
		CHECK(r.pos < GOLDEN_COUNT && golden[r.pos].kind == 'M' && !strcmp(golden[r.pos].text, segments[s].name));
		r.pos++;
		CHECK(segments[s].run(&b) == 0);
		/* 区間の最後まで消費していること (出し足りない要求がない) */
		CHECK(r.pos >= GOLDEN_COUNT || golden[r.pos].kind == 'M');
	}
	CHECK(r.pos == GOLDEN_COUNT);
	CHECK(r.mismatch == 0);
}

static bool status_checked(u8 request)
{
	/* 応答の先頭が状態 (1 でなければ失敗) の要求。0x1a は状態を持たず、0x09、0x06、0x07 の 1 バイトの意味は未確認。 */
	return request == 0x03 || request == 0x04 || request == 0x05 || request == 0x0d || request == 0x0e ||
	       request == 0x19 || request == 0x1c;
}

/* 各区間の各制御転送を、失敗させる。失敗を返し、その後の要求を出さないこと。 */
static void test_failures(void)
{
	size_t s;

	for (s = 0; s < SEGMENT_COUNT; s++) {
		const size_t start = segment_start(segments[s].name);
		const size_t end = segment_end(start);
		size_t i;
		unsigned int call = 0;

		for (i = start; i < end; i++) {
			unsigned int mode;

			if (golden[i].kind != 'C')
				continue;
			for (mode = 0; mode < 4; mode++) {
				struct replay r;
				struct asv5211_bridge b;
				int ret;

				if (mode == 3 && !status_checked(golden[i].request))
					continue;
				replay_reset(&r, start);
				asv5211_bridge_init(&b, &replay_ops, &r);
				if (mode == 0) {
					r.fail_call = (int)call;
					r.fail_code = -EIO;
				} else if (mode == 1) {
					r.fail_call = (int)call;
					r.fail_code = -ENODEV;
				} else if (mode == 2) {
					r.short_call = (int)call;
				} else {
					r.bad_status_call = (int)call;
				}
				ret = segments[s].run(&b);
				CHECK(ret == (mode == 1 ? -ENODEV : -EIO));
				/* 失敗した要求の次へ進んでいないこと (続きの要求も待ちも出していない) */
				CHECK(r.pos == i + 1);
				CHECK(r.mismatch == 0);
			}
			call++;
		}
	}
}

static void test_invalid_arguments(void)
{
	struct replay r;
	struct asv5211_bridge b;
	bool locked;
	u32 raw, hz;

	replay_reset(&r, 0);
	asv5211_bridge_init(&b, &replay_ops, &r);
	CHECK(hz2w_rx_tune(&b, 0, HZ2W_RX_FREQ_MIN_HZ - 1) == -EINVAL);
	CHECK(hz2w_rx_tune(&b, 0, HZ2W_RX_FREQ_MAX_HZ + 1) == -EINVAL);
	CHECK(hz2w_rx_tune(&b, 2, FREQ_27CH_HZ) == -EINVAL);
	CHECK(hz2w_rx_demod_init(&b, 2) == -EINVAL);
	CHECK(hz2w_rx_stream_start(&b, 2) == -EINVAL);
	CHECK(hz2w_rx_stream_stop(&b, 2) == -EINVAL);
	CHECK(hz2w_rx_lock(&b, 2, &locked, NULL, NULL) == -EINVAL);
	CHECK(hz2w_rx_lock(&b, 0, NULL, NULL, NULL) == -EINVAL);
	CHECK(hz2w_rx_cnr_raw(&b, 2, &raw) == -EINVAL);
	CHECK(hz2w_rx_uhf_channel_hz(12, &hz) == -EINVAL);
	CHECK(hz2w_rx_uhf_channel_hz(63, &hz) == -EINVAL);
	/* どれも、制御転送を出していない */
	CHECK(r.calls == 0 && r.mismatch == 0);
}

static void test_frequency(void)
{
	size_t i;
	u32 hz;

	size_t count = sizeof(freqs) / sizeof(freqs[0]);

	CHECK(count == 50);
	for (i = 0; i < sizeof(freqs) / sizeof(freqs[0]); i++) {
		CHECK(hz2w_rx_uhf_channel_hz(freqs[i].channel, &hz) == 0 && hz == freqs[i].hz);
		CHECK(hz2w_rx_freq_code(freqs[i].hz) == freqs[i].code);
		/* 選局の範囲に収まること */
		CHECK(freqs[i].hz >= HZ2W_RX_FREQ_MIN_HZ && freqs[i].hz <= HZ2W_RX_FREQ_MAX_HZ);
	}
	/* 27ch と、選局の範囲の両端 (90 MHz は 5760、774 MHz は 49536) */
	CHECK(hz2w_rx_freq_code(557142857) == 0x8b49);
	CHECK(hz2w_rx_freq_code(HZ2W_RX_FREQ_MIN_HZ) == 0x1680);
	CHECK(hz2w_rx_freq_code(HZ2W_RX_FREQ_MAX_HZ) == 0xc180);
}

static void test_cnr_conversion(void)
{
	u32 raw;

	CHECK(hz2w_rx_cnr_centi_db(0) == 2500);
	CHECK(hz2w_rx_cnr_centi_db(2000) == 3100);
	CHECK(hz2w_rx_cnr_centi_db(15000) == 2450);
	/* 下限 5 dB の境界: 32 - raw / 2000 = 5 になる raw = 54000 */
	CHECK(hz2w_rx_cnr_centi_db(53980) == 501);
	CHECK(hz2w_rx_cnr_centi_db(54000) == 500);
	CHECK(hz2w_rx_cnr_centi_db(0xffffff) == 500);
	/* 上限 35 dB は、換算式 (最大 32 dB) では現れない。常に 5〜35 dB の範囲に収まること */
	for (raw = 0; raw < 0x1000000; raw += 997) {
		const u32 v = hz2w_rx_cnr_centi_db(raw);

		if (v < 500 || v > 3500) {
			CHECK(v >= 500 && v <= 3500);
			break;
		}
	}
}

/* ---- ロックの待ち ---- */

struct lockmock {
	u8 pending[8];
	u8 last[8];
	u8 last_len;
	unsigned int polls;	/* 0xb0 を読んだ回数 */
	unsigned int lock_at;	/* この回数目の読み出しでロックする (0 のとき、ロックしない) */
	unsigned int calls;
	int fail_call;
	u64 clock_ms;
	unsigned int control_cost_ms;
	unsigned int sleeps;
	int force;		/* 真なら、0x80 と 0xb0 の読み値を v80、vb0 に固定する */
	u8 v80, vb0;
};

static int lock_control(void *priv, u8 request_type, u8 request, u16 value, u16 index, void *buf, u16 len)
{
	struct lockmock *m = priv;
	u8 *out = buf;
	unsigned int n;

	(void)request_type;
	if ((int)m->calls++ == m->fail_call)
		return -EIO;
	m->clock_ms += m->control_cost_ms;
	memset(out, 0, len);
	out[0] = 1;
	if (request == 0x0d) {
		const unsigned int off = value & 0xff;

		n = len - 1;
		if (off == 0)
			memset(m->pending, 0, sizeof(m->pending));
		if (n >= 1)
			m->pending[off] = (u8)(value >> 8);
		if (n >= 2)
			m->pending[off + 1] = (u8)index;
		if (n >= 3)
			m->pending[off + 2] = (u8)(index >> 8);
	} else if (request == 0x0e) {
		m->last_len = (u8)(len - 1);
		memcpy(m->last, m->pending, sizeof(m->last));
	} else if (request == 0x19 && m->last_len == 2) {
		if (m->last[1] == 0x80) {
			out[1] = m->force ? m->v80 : m->lock_at && m->polls + 1 >= m->lock_at ? 0x00 : 0xaf;
		} else if (m->last[1] == 0xb0) {
			out[1] = m->force ? m->vb0 : m->lock_at && m->polls + 1 >= m->lock_at ? 0xa9 : 0xa0;
			m->polls++;
		}
	}
	return len;
}

static void lock_msleep(void *priv, unsigned int ms)
{
	struct lockmock *m = priv;

	m->clock_ms += ms;
	m->sleeps++;
}

static u64 lock_now(void *priv)
{
	return ((struct lockmock *)priv)->clock_ms;
}

static const struct asv5211_ops lock_ops = { lock_control, lock_msleep, lock_now, replay_log };

static void lockmock_reset(struct lockmock *m, unsigned int lock_at)
{
	memset(m, 0, sizeof(*m));
	m->lock_at = lock_at;
	m->fail_call = -1;
	m->clock_ms = 5000;
}

static void test_wait_lock(void)
{
	struct lockmock m;
	struct asv5211_bridge b;
	u8 r80 = 0, rb0 = 0;

	asv5211_bridge_init(&b, &lock_ops, &m);

	/* 3 回目の読み出しでロックする: 待ちは 250 ミリ秒を 2 回 */
	lockmock_reset(&m, 3);
	CHECK(hz2w_rx_wait_lock(&b, 0, 5000, &r80, &rb0) == 0);
	CHECK(m.polls == 3 && m.sleeps == 2 && r80 == 0x00 && rb0 == 0xa9);
	CHECK(m.clock_ms == 5000 + 2 * HZ2W_RX_LOCK_POLL_MS);

	/* すぐにロックする: 待たない */
	lockmock_reset(&m, 1);
	CHECK(hz2w_rx_wait_lock(&b, 1, 5000, &r80, &rb0) == 0);
	CHECK(m.polls == 1 && m.sleeps == 0);

	/* ロックしない: 絶対期限 (1000 ミリ秒) で -ETIMEDOUT。読み出しは 5 回 (0、250、500、750、1000 ミリ秒) */
	lockmock_reset(&m, 0);
	CHECK(hz2w_rx_wait_lock(&b, 0, 1000, &r80, &rb0) == -ETIMEDOUT);
	CHECK(m.polls == 5 && m.sleeps == 4 && m.clock_ms == 5000 + 1000);
	CHECK(r80 == 0xaf && rb0 == 0xa0);	/* 最後の読み値を返す */

	/* 制御転送が遅い (1 回 400 ミリ秒): 1 回の読み出し (6 転送で 2400 ミリ秒) で期限を過ぎ、待ちを足さずに終わる */
	lockmock_reset(&m, 0);
	m.control_cost_ms = 400;
	CHECK(hz2w_rx_wait_lock(&b, 0, 1000, &r80, &rb0) == -ETIMEDOUT);
	CHECK(m.polls == 1 && m.sleeps == 0);

	/* 制御転送が遅く、最初の読み出しでロックを観測できても、返ったときに期限を過ぎていれば成功にしない */
	lockmock_reset(&m, 1);
	m.control_cost_ms = 400;
	CHECK(hz2w_rx_wait_lock(&b, 0, 1000, &r80, &rb0) == -ETIMEDOUT);
	CHECK(m.polls == 1 && m.sleeps == 0);

	/* 期限 0: 1 回だけ読んで終わる */
	lockmock_reset(&m, 0);
	CHECK(hz2w_rx_wait_lock(&b, 0, 0, &r80, &rb0) == -ETIMEDOUT);
	CHECK(m.polls == 1 && m.sleeps == 0);

	/* 読み出しの失敗は、その誤りを返し、待ちを続けない */
	lockmock_reset(&m, 0);
	m.fail_call = 3;
	CHECK(hz2w_rx_wait_lock(&b, 0, 5000, &r80, &rb0) == -EIO);
	CHECK(m.sleeps == 0 && m.calls == 4);
}

/* ロックの条件: 0x80 の下位 6 ビットが 0 で、0xb0 の下位 4 ビットが 8 以上 */
static void test_lock_conditions(void)
{
	static const struct {
		u8 v80, vb0;
		bool locked;
	} cases[] = {
		{ 0x00, 0xa9, true }, { 0x00, 0xa8, true }, { 0x00, 0xa7, false }, { 0x00, 0xaf, true },
		{ 0x01, 0xa9, false }, { 0x20, 0xa9, false }, { 0x3f, 0xa9, false },
		/* 上位 2 ビットは見ない */
		{ 0x40, 0xa9, true }, { 0x80, 0xa9, true }, { 0xc0, 0x08, true }, { 0x00, 0xf7, false },
	};
	unsigned int i;

	for (i = 0; i < sizeof(cases) / sizeof(cases[0]); i++) {
		struct lockmock m;
		struct asv5211_bridge b;
		bool locked = !cases[i].locked;
		u8 r80 = 0, rb0 = 0;

		lockmock_reset(&m, 0);
		m.force = 1;
		m.v80 = cases[i].v80;
		m.vb0 = cases[i].vb0;
		asv5211_bridge_init(&b, &lock_ops, &m);
		CHECK(hz2w_rx_lock(&b, 0, &locked, &r80, &rb0) == 0);
		CHECK(locked == cases[i].locked && r80 == cases[i].v80 && rb0 == cases[i].vb0);
	}
}

int main(void)
{
	test_golden_sequence();
	test_failures();
	test_invalid_arguments();
	test_frequency();
	test_cnr_conversion();
	test_wait_lock();
	test_lock_conditions();
	printf("%d checks, %d failures\n", checks, fails);
	return fails ? 1 : 0;
}
