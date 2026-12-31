/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * GV-MACTV の共通層 (driver/common/mactv) の自動試験。
 *
 * ASV5211 と ASIE5606 (0x48)、SMT-MJ110 の復調器 (0x30) を、要求の記録と最小の応答だけで模擬する。
 * 確認するのは、起動の順序 (識別情報 → FE 電源と初期化 → ASIC のリセットと版の確認)、
 * FE 電源の GPIO 列とリセットのパルスの待ち時間、選局の PLL フレーム (ch27 で fe c0 14 49 15 8b)、
 * ロック判定と C/N の換算、ストリームの仕上げ (ガード付きの 0 の書き込み) とフィルタ経路、
 * 閉じる手順、カードのアドレス (0x48) の伝わり方。
 * 実機の代用ではない (値の出どころは recasv の GV-MACTV 実機確認)。
 *
 * build: gcc -Wall -Wextra -I driver/common/mactv -I driver/common/asie5606 -I driver/common/hz2w -I driver/common/asv5211 tests/mactv_core_test.c \
 *            driver/common/mactv/mactv_core.c driver/common/asie5606/asie5606_stream.c \
 *            driver/common/hz2w/hz2w_core.c driver/common/hz2w/hz2w_card.c driver/common/asv5211/asv5211.c -o mactv_core_test
 */
#include "mactv_core.h"
#include "hz2w_internal.h"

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

static const u8 guard_table[16] = {
	0x39, 0x72, 0x30, 0xc3, 0xad, 0xd4, 0x46, 0x36,
	0xba, 0xe5, 0x5f, 0x48, 0xae, 0x14, 0x06, 0xc1,
};

/* ---- 模擬機材 ---- */

#define MAX_CALLS 4096
#define MAX_FRAMES 256

struct call {
	u8 request;
	u16 value;
	u16 index;
	u16 len;
};

static struct call calls[MAX_CALLS];
static int ncalls;
static unsigned int sleeps[MAX_CALLS];
static int nsleeps;
static u64 now_ms_value;

/* I2C の溜める要求 (0x0d) から組み立て直したフレーム (0x0e の送信で確定) */
static struct {
	u8 target;
	u8 data[40];
	unsigned int len;
} frames[MAX_FRAMES];
static int nframes;
static u8 staging[40];
static unsigned int staging_len;

/* 模擬の応答を変えるための上書き (負は既定値を使う) */
static int override_version = -1;	/* ASIC (0x48) の reg 0x09 */
static int override_reg80 = -1;		/* 復調器の reg 0x80 */
static int override_pid = -1;		/* CusInfo の PID 下位 (既定 0x23) */

static u8 reg_value(u8 addr, u8 reg)
{
	if (addr == MACTV_ASIE_ADDR && reg == 0x09)
		return override_version >= 0 ? (u8)override_version : 0x06;
	if (addr == MACTV_ASIE_ADDR && reg == 0x04)
		return 0x01;	/* カード有り */
	if (addr == 0x30 && reg == 0x80)
		return override_reg80 >= 0 ? (u8)override_reg80 : 0x00;
	if (addr == 0x30 && reg == 0xb0)
		return 0xa9;
	if (addr == 0x30 && reg == 0x8b)
		return 0x00;
	if (addr == 0x30 && reg == 0x8c)
		return 0x16;
	if (addr == 0x30 && reg == 0x8d)
		return 0x7a;
	return 0;
}

static int mock_control(void *priv, u8 request_type, u8 request, u16 value, u16 index, void *buf, u16 len)
{
	u8 *b = buf;

	(void)priv;
	(void)request_type;
	if (ncalls < MAX_CALLS) {
		calls[ncalls].request = request;
		calls[ncalls].value = value;
		calls[ncalls].index = index;
		calls[ncalls].len = len;
		ncalls++;
	}
	memset(b, 0, len);
	if (len)
		b[0] = 1;	/* 状態は成功 */
	switch (request) {
	case 0x0c:	/* CusInfo */
		if (len >= 7) {
			b[3] = 0x04;
			b[4] = 0xbb;
			b[5] = 0x05;
			b[6] = override_pid >= 0 ? (u8)override_pid : 0x23;
		}
		break;
	case 0x02:	/* レジスタ読み */
		if (len >= 2)
			b[1] = reg_value((u8)(value & 0xff), (u8)(value >> 8));
		break;
	case 0x1a:	/* nonce */
	{
		u16 i;

		for (i = 0; i < len; i++)
			b[i] = (u8)(i * 7 + 1);
		break;
	}
	case 0x0d:	/* I2C の溜める要求: バイト列を組み立て直す */
	{
		const unsigned int offset = value & 0xff;
		const unsigned int n = (unsigned int)len - 1;

		if (offset + n <= sizeof(staging)) {
			staging[offset] = (u8)(value >> 8);
			if (n >= 2)
				staging[offset + 1] = (u8)(index & 0xff);
			if (n >= 3)
				staging[offset + 2] = (u8)(index >> 8);
			if (offset + n > staging_len)
				staging_len = offset + n;
		}
		break;
	}
	case 0x0e:	/* I2C の送信: フレームを確定する */
		if (nframes < MAX_FRAMES) {
			frames[nframes].target = (u8)(value & 0xff);
			frames[nframes].len = staging_len;
			memcpy(frames[nframes].data, staging, staging_len);
			nframes++;
		}
		staging_len = 0;
		break;
	default:
		break;
	}
	return len;
}

static void mock_msleep(void *priv, unsigned int ms)
{
	(void)priv;
	if (nsleeps < MAX_CALLS)
		sleeps[nsleeps++] = ms;
	now_ms_value += ms;
}

static u64 mock_now_ms(void *priv)
{
	(void)priv;
	return now_ms_value;
}

static void mock_log(void *priv, int level, const char *fmt, ...)
{
	(void)priv;
	(void)level;
	(void)fmt;
}

static const struct asv5211_ops mock_ops = {
	.control = mock_control,
	.msleep = mock_msleep,
	.now_ms = mock_now_ms,
	.log = mock_log,
};

static struct asv5211_bridge bridge;

static void mock_reset(void)
{
	ncalls = 0;
	nsleeps = 0;
	nframes = 0;
	staging_len = 0;
	now_ms_value = 0;
	override_version = -1;
	override_reg80 = -1;
	override_pid = -1;
	asv5211_bridge_init(&bridge, &mock_ops, NULL);
}

/* request が一致する呼び出しを数える。value が負なら value は見ない */
static int count_calls(u8 request, int value)
{
	int i, n = 0;

	for (i = 0; i < ncalls; i++)
		if (calls[i].request == request && (value < 0 || calls[i].value == (u16)value))
			n++;
	return n;
}

/* n 番目 (0 から) に request が一致する呼び出し */
static const struct call *nth_call(u8 request, int n)
{
	int i;

	for (i = 0; i < ncalls; i++)
		if (calls[i].request == request && n-- == 0)
			return &calls[i];
	return NULL;
}

/* 復調器 (0x30) へのレジスタ書き込み (要求 0x03) を数える */
static int count_demod_writes(void)
{
	int i, n = 0;

	for (i = 0; i < ncalls; i++)
		if (calls[i].request == 0x03 && (calls[i].value & 0xff) == 0x30)
			n++;
	return n;
}

static bool frame_seen(const u8 *data, unsigned int len)
{
	int i;

	for (i = 0; i < nframes; i++)
		if (frames[i].len == len && memcmp(frames[i].data, data, len) == 0)
			return true;
	return false;
}

/* ---- 試験 ---- */

static void test_board_open(void)
{
	static const u8 ff_frame[] = { 0xfe, 0xc0, 0xff };
	const struct call *c;

	mock_reset();
	CHECK(mactv_board_open(&bridge) == 0);
	/* 最初は識別情報の確認 */
	CHECK(ncalls > 0 && calls[0].request == 0x0c);
	/* FE 電源の GPIO 列 (値とマスク) */
	c = nth_call(0x08, 0);
	CHECK(c && c->value == (0x08 | (0x7c << 8)));
	c = nth_call(0x08, 1);
	CHECK(c && c->value == (0x00 | (0x08 << 8)));
	c = nth_call(0x08, 2);
	CHECK(c && c->value == (0x60 | (0x60 << 8)));
	c = nth_call(0x08, 3);
	CHECK(c && c->value == (0x04 | (0x04 << 8)));
	/* 電源列の待ち (50, 70, 30, 10 ms) が先頭に並ぶ */
	CHECK(nsleeps >= 4 && sleeps[0] == 50 && sleeps[1] == 70 && sleeps[2] == 30 && sleeps[3] == 10);
	/* チューナーの ff フレームが復調器の中継で届く */
	CHECK(frame_seen(ff_frame, sizeof(ff_frame)));
	/* 復調表は 2 回 (25 件ずつ) */
	CHECK(count_demod_writes() == 50);
	/* チューナー表の最後は 0x10 = 0x40 の前に 19 件 */
	CHECK(count_calls(0x0e, 0x30) == 1 + 1 + 19 + 1);
	/* ASIC のリセットのパルス (mask 0x11 で ff, 00, ff。待ちは 50, 50, 100 ms) */
	c = nth_call(0x08, 4);
	CHECK(c && c->value == (0xff | (0x11 << 8)));
	c = nth_call(0x08, 5);
	CHECK(c && c->value == (0x00 | (0x11 << 8)));
	c = nth_call(0x08, 6);
	CHECK(c && c->value == (0xff | (0x11 << 8)));
	CHECK(nsleeps >= 7 && sleeps[4] == 500 && sleeps[5] == 50 && sleeps[6] == 50);
	/* 0x23 は ASIC のアドレス、0x21 は 0x0100 */
	c = nth_call(0x23, 0);
	CHECK(c && c->value == MACTV_ASIE_ADDR && c->len == 1);
	c = nth_call(0x21, 0);
	CHECK(c && c->value == 0x0100 && c->len == 1);
	/* 版の確認は 0x48 の reg 0x09 */
	c = nth_call(0x02, 0);
	CHECK(c && c->value == (MACTV_ASIE_ADDR | (0x09 << 8)));
}

static void test_board_open_failures(void)
{
	/* 識別情報が GV-MACTV でなければ、GPIO を送る前に失敗する */
	mock_reset();
	override_pid = 0x26;	/* HZ2W の PID */
	CHECK(mactv_board_open(&bridge) == -ENODEV);
	CHECK(count_calls(0x08, -1) == 0);

	/* ASIC の版が 0x06 でなければ失敗する */
	mock_reset();
	override_version = 0x05;
	CHECK(mactv_board_open(&bridge) == -ENODEV);
}

static void test_tune_and_lock(void)
{
	static const u8 pll_frame[] = { 0xfe, 0xc0, 0x14, 0x49, 0x15, 0x8b };
	bool locked = false;
	u32 raw = 0;

	mock_reset();
	CHECK(mactv_tune(&bridge, 557143) == 0);
	/* PLL は 0x14 = 下位 (0x49)、0x15 = 上位 (0x8b) を 1 フレームで送る (V = 35657) */
	CHECK(frame_seen(pll_frame, sizeof(pll_frame)));
	/* 復調器への書き込みは選局の 11 件 */
	CHECK(count_demod_writes() == 11);
	/* チューナーへのフレームは 11=00、13=15、PLL、11=02 の 4 件 */
	CHECK(nframes == 4);

	CHECK(mactv_is_locked(&bridge, &locked) == 0);
	CHECK(locked);
	override_reg80 = 0xaf;	/* アンテナを抜いたときの値 */
	CHECK(mactv_is_locked(&bridge, &locked) == 0);
	CHECK(!locked);
	override_reg80 = -1;

	CHECK(mactv_read_cnr_raw(&bridge, &raw) == 0);
	CHECK(raw == 0x167a);
	/* 32.0 − 0x167a / 2000 = 29.13 dB (実機の C/N 約 29.1 dB と一致) */
	CHECK(mactv_cnr_centi_db(raw) == 2913);
	CHECK(mactv_cnr_centi_db(0) == 3200);
	CHECK(mactv_cnr_centi_db(0xffffff) == 0);
}

static void test_prepare_and_stream(void)
{
	const struct call *c;
	int i, guarded = 0;

	mock_reset();
	CHECK(mactv_prepare_stream(&bridge) == 0);
	/* 先頭は ASIC の reg 0x05 へ 0x81 (要求 0x03、wIndex が値) */
	CHECK(ncalls > 0 && calls[0].request == 0x03 &&
	      calls[0].value == (MACTV_ASIE_ADDR | (0x05 << 8)) && calls[0].index == 0x81);
	/* 続いて reg 0x10 から 0x1f へ、nonce (0x1a) とガード付き書き込み (0x1c) が 16 組 */
	for (i = 0; i < ncalls; i++) {
		if (calls[i].request != 0x1c)
			continue;
		CHECK((calls[i].value & 0xff) == MACTV_ASIE_ADDR);
		CHECK((calls[i].value >> 8) == 0x10 + guarded);
		/* 値 0、r = 0xcd のときの符号化: e = guard[0xcd & 15] ^ nonce[0xcd >> 4]、wIndex = e | (r ^ e) << 8 */
		{
			const u8 e = (u8)(guard_table[0xcd & 15] ^ (u8)((12 * 7 + 1) & 0xff));

			CHECK(calls[i].index == (u16)(e | ((0xcd ^ e) << 8)));
		}
		guarded++;
	}
	CHECK(guarded == 16);
	CHECK(count_calls(0x1a, -1) == 16);

	mock_reset();
	CHECK(mactv_stream_start(&bridge) == 0);
	/* フィルタ経路: 表読み (0x04、66 バイト) → リセット (0x09) → 150 ms → 書き込み (0x05) ×3 → 開始 (0x06) */
	CHECK(ncalls == 6);
	CHECK(calls[0].request == 0x04 && calls[0].len == 66);
	CHECK(calls[1].request == 0x09 && calls[1].value == (0 | (1 << 8)));
	CHECK(nsleeps == 1 && sleeps[0] == 150);
	c = &calls[2];
	CHECK(c->request == 0x05 && c->value == (0x3f | (0x00 << 8)) && c->index == 0x000f);
	c = &calls[3];
	CHECK(c->request == 0x05 && c->value == (0x41 | (0x1f << 8)) && c->index == 0x00ff);
	c = &calls[4];
	CHECK(c->request == 0x05 && c->value == (0x43 | (0x1f << 8)) && c->index == 0x00ff);
	CHECK(calls[5].request == 0x06);

	mock_reset();
	CHECK(mactv_stream_stop(&bridge) == 0);
	CHECK(ncalls == 1 && calls[0].request == 0x07);
}

static void test_close_and_card(void)
{
	struct hz2w_card card;
	bool present = false;
	const struct call *c;

	mock_reset();
	mactv_board_close(&bridge);
	/* 停止 (0x07) → ASIC の reg 0x80、0x04、0x00 を 0 → 0x21 (0) → GPIO の後始末 */
	CHECK(ncalls == 7);
	CHECK(calls[0].request == 0x07);
	CHECK(calls[1].request == 0x03 && calls[1].value == (MACTV_ASIE_ADDR | (0x80 << 8)));
	CHECK(calls[2].request == 0x03 && calls[2].value == (MACTV_ASIE_ADDR | (0x04 << 8)));
	CHECK(calls[3].request == 0x03 && calls[3].value == (MACTV_ASIE_ADDR | (0x00 << 8)));
	CHECK(calls[4].request == 0x21 && calls[4].value == 0);
	CHECK(calls[5].request == 0x08 && calls[5].value == (0x00 | (0xd4 << 8)));
	CHECK(calls[6].request == 0x08 && calls[6].value == (0x08 | (0x08 << 8)));

	/* カードの初期化はアドレス 0x48 で、keep_ic_state が真 */
	mock_reset();
	mactv_card_init(&card, &bridge);
	CHECK(card.addr == MACTV_ASIE_ADDR);
	CHECK(card.keep_ic_state);
	CHECK(hz2w_card_detect(&card, &present) == 0);
	CHECK(present);
	c = nth_call(0x02, 0);
	CHECK(c && c->value == (MACTV_ASIE_ADDR | (0x04 << 8)));

	/* 周期処理のカード状態の読みもアドレスを渡せる */
	mock_reset();
	CHECK(hz2w_keepalive_card_state_addr(&bridge, MACTV_ASIE_ADDR) == 0);
	c = nth_call(0x02, 0);
	CHECK(c && c->value == (MACTV_ASIE_ADDR | (0x04 << 8)));
}

int main(void)
{
	test_board_open();
	test_board_open_failures();
	test_tune_and_lock();
	test_prepare_and_stream();
	test_close_and_card();
	printf("%d checks, %d failures\n", checks, fails);
	return fails ? 1 : 0;
}
