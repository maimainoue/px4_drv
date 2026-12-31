/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * MB86 系の全機種 (GV-MVP/FZ、PIX-DT295、GV-MVP/XZ、torne) が使う TS の切り出し (torne_framer) の自動試験。
 *
 * 機材は 192 バイト単位 (4 バイトの到着時刻 + 188 バイトの TS) を送る。確認するのは、読み出しの切れ目が単位の途中に
 * あっても TS が欠けないこと、同期を失った後に次の単位から回復すること、TS の中身にある 0x47 を境界と誤らないこと、
 * リセット (選局) の後に前の端数を引き継がないこと。
 *
 * build: gcc -Wall -Wextra -fsanitize=address,undefined -I driver/common/torne tests/torne_framer_test.c \
 *            driver/common/torne/torne_bridge.c -o torne_framer_test
 */
#include "torne_core.h"

#include <stdio.h>

#define UNIT TORNE_SOURCE_PACKET_SIZE
#define PACKET TORNE_TS_PACKET_SIZE
#define COUNT 400	/* 76,800 バイト。バッファの容量 (32,768 バイト) の 2 倍を超える */

static int checks, fails;

#define CHECK(c)                                                                  \
	do {                                                                      \
		checks++;                                                         \
		if (!(c)) {                                                       \
			fails++;                                                  \
			printf("FAIL %s:%d: %s\n", __func__, __LINE__, #c);       \
		}                                                                 \
	} while (0)

static u8 raw[COUNT * UNIT + UNIT];
static u8 expect[COUNT * PACKET];
static u8 out[COUNT * PACKET + 2 * PACKET];
static struct torne_framer framer;

/* 先頭の skip バイトを空けて、単位の列を作る。中身は 0x47 を避け、番号から決まる値にする。 */
static void build(size_t skip)
{
	size_t n, i;

	memset(raw, 0, sizeof(raw));
	for (n = 0; n < COUNT && skip + (n + 1) * UNIT <= sizeof(raw); ++n) {
		u8 *ts = raw + skip + n * UNIT + (UNIT - PACKET);

		ts[0] = 0x47;
		for (i = 1; i < PACKET; ++i) {
			ts[i] = (u8)(n * 31 + i);
			if (ts[i] == 0x47)
				ts[i] = 0;
		}
		memcpy(expect + n * PACKET, ts, PACKET);
	}
	memset(out, 0, sizeof(out));
	torne_framer_reset(&framer);
}

/* 切れ目がどこにあっても、全部の TS が順に出て、端数が残らない */
static void test_split(void)
{
	size_t at, step, pos, total;

	for (at = 0; at <= 2 * UNIT; ++at) {
		build(0);
		total = torne_framer_feed(&framer, raw, at, out);
		CHECK(total == at / UNIT * PACKET);
		total += torne_framer_feed(&framer, raw + at, 2 * UNIT - at, out + total);
		CHECK(total == 2 * PACKET && framer.len == 0 && !memcmp(out, expect, total));
	}
	/* 1 バイトずつと、単位と互いに素な長さ */
	for (step = 1; step <= 509; step += 127) {
		build(0);
		for (pos = total = 0; pos < 20 * UNIT; pos += step) {
			size_t len = 20 * UNIT - pos < step ? 20 * UNIT - pos : step;

			total += torne_framer_feed(&framer, raw + pos, len, out + total);
		}
		CHECK(total == 20 * PACKET && framer.len == 0 && !memcmp(out, expect, total));
	}
	/* バッファの容量を超える長さを 1 回で渡す */
	build(0);
	total = torne_framer_feed(&framer, raw, COUNT * UNIT, out);
	CHECK(total == COUNT * PACKET && framer.len == 0 && !memcmp(out, expect, total));
}

/* 単位の途中から始まっても、最初の完全な単位から出る */
static void test_leading_garbage(void)
{
	size_t skip, total;

	for (skip = 1; skip < UNIT; ++skip) {
		build(skip);
		total = torne_framer_feed(&framer, raw, skip + 8 * UNIT, out);
		CHECK(total == 8 * PACKET && framer.len == 0 && !memcmp(out, expect, total));
	}
}

/* 途中でバイトが欠けると、欠けた単位と次の単位を失い、その次から回復する */
static void test_lost_bytes(void)
{
	const size_t lost = 10, cut = 2 * UNIT + 100;
	size_t total;

	build(0);
	memmove(raw + cut, raw + cut + lost, 8 * UNIT - cut - lost);
	total = torne_framer_feed(&framer, raw, 8 * UNIT - lost, out);
	/* 0、1、壊れた 2、4〜7 */
	CHECK(total == 7 * PACKET && framer.len == 0);
	CHECK(!memcmp(out, expect, 2 * PACKET));
	CHECK(!memcmp(out + 3 * PACKET, expect + 4 * PACKET, 4 * PACKET));
}

/* 回復の途中にある、TS の中身の 0x47 (192 バイト先に同期が無い) は境界にしない */
static void test_false_sync(void)
{
	size_t total;

	build(50);
	raw[20] = 0x47;
	raw[40] = 0x47;
	total = torne_framer_feed(&framer, raw, 50 + 8 * UNIT, out);
	CHECK(total == 8 * PACKET && !memcmp(out, expect, total));
	/* 同期している間は、中身の 0x47 に影響されない */
	build(0);
	memset(raw + 5, 0x47, PACKET - 1);
	memset(raw + UNIT, 0x47, 4);
	total = torne_framer_feed(&framer, raw, 8 * UNIT, out);
	CHECK(total == 8 * PACKET && !memcmp(out + PACKET, expect + PACKET, 7 * PACKET));
}

/* リセットの後は、前の端数を次の TS へ混ぜない */
static void test_reset(void)
{
	size_t total;

	build(0);
	CHECK(torne_framer_feed(&framer, raw, 100, out) == 0 && framer.len == 100);
	torne_framer_reset(&framer);
	CHECK(framer.len == 0);
	total = torne_framer_feed(&framer, raw + 4 * UNIT, 4 * UNIT, out);
	CHECK(total == 4 * PACKET && !memcmp(out, expect + 4 * PACKET, total));
}

int main(void)
{
	test_split();
	test_leading_garbage();
	test_lost_bytes();
	test_false_sync();
	test_reset();
	printf("torne_framer_test: %d checks, %d failed\n", checks, fails);
	return fails ? 1 : 0;
}
