/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * GV-MVP/HZ2W のチューナー直接 I2C の認証の計算 (driver/common/hz2w/hz2w_auth.c) の自動試験。
 *
 * 確認するのは、次の 3 点。
 *   - ベンダーのドライバーの通信記録の 4 組 (問い 4 バイトと答え 8 バイト。docs/devices/hz2w_records.md) と一致すること。
 *   - rechz2w (MIT) の実装が、境界の値と固定の種の乱数の入力に対して出した答えと一致すること
 *     (tests/hz2w_auth_vectors.inc。出典は、そのファイルの冒頭)。
 *   - 入力を書き換えず、出力の領域の外へ書かず、同じ入力でいつも同じ答えになること。
 * 実機の代用ではない。
 *
 * build: gcc -Wall -Wextra -I driver/common/hz2w -I driver/common/asv5211 tests/hz2w_auth_test.c \
 *            driver/common/hz2w/hz2w_auth.c -o hz2w_auth_test
 */
#include "hz2w_auth.h"

#include <stdio.h>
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

struct vector {
	u8 challenge[HZ2W_AUTH_CHALLENGE_SIZE];
	u8 response[HZ2W_AUTH_RESPONSE_SIZE];
};

/* 先頭の 4 組がベンダーの記録、続くものが rechz2w の出力 */
static const struct vector vectors[] = {
#include "hz2w_auth_vectors.inc"
};

#define VENDOR_PAIRS 4

static void test_vendor_pairs(void)
{
	/* ベンダーの通信記録 (docs/devices/hz2w_records.md)。vectors の先頭と同じ値を、ここにも書いて、取り違えを防ぐ。 */
	static const struct vector vendor[VENDOR_PAIRS] = {
		{ { 0x63, 0x6a, 0x64, 0x59 }, { 0x99, 0xe4, 0xea, 0xd8, 0xbc, 0xf1, 0x08, 0x6c } },
		{ { 0x95, 0xc5, 0xa0, 0x99 }, { 0x9f, 0x5c, 0x43, 0x12, 0x27, 0xcd, 0xf8, 0xe6 } },
		{ { 0x02, 0x28, 0x83, 0x08 }, { 0xd8, 0xfd, 0x19, 0x9d, 0xc9, 0x85, 0x78, 0xf3 } },
		{ { 0xc7, 0x7b, 0x31, 0x0d }, { 0x2d, 0x14, 0xff, 0xcd, 0x58, 0xb0, 0xe8, 0x6d } },
	};
	unsigned int i;

	for (i = 0; i < VENDOR_PAIRS; i++) {
		u8 out[HZ2W_AUTH_RESPONSE_SIZE];

		hz2w_auth_response(vendor[i].challenge, out);
		CHECK(!memcmp(out, vendor[i].response, sizeof(out)));
		/* 出力ファイルの先頭の 4 組も、同じ組であること */
		CHECK(!memcmp(vectors[i].challenge, vendor[i].challenge, sizeof(vendor[i].challenge)));
		CHECK(!memcmp(vectors[i].response, vendor[i].response, sizeof(vendor[i].response)));
	}
}

static void test_reference_vectors(void)
{
	unsigned int i;
	size_t count = sizeof(vectors) / sizeof(vectors[0]);

	CHECK(count == 58);
	for (i = 0; i < sizeof(vectors) / sizeof(vectors[0]); i++) {
		u8 out[HZ2W_AUTH_RESPONSE_SIZE];

		hz2w_auth_response(vectors[i].challenge, out);
		CHECK(!memcmp(out, vectors[i].response, sizeof(out)));
	}
}

static void test_purity(void)
{
	/* 出力の前後の 8 バイトへ書かず、入力を変えず、同じ入力で同じ答えを返す */
	struct {
		u8 pre[8];
		u8 out[HZ2W_AUTH_RESPONSE_SIZE];
		u8 post[8];
	} guard;
	u8 challenge[HZ2W_AUTH_CHALLENGE_SIZE] = { 0x63, 0x6a, 0x64, 0x59 };
	const u8 original[HZ2W_AUTH_CHALLENGE_SIZE] = { 0x63, 0x6a, 0x64, 0x59 };
	u8 again[HZ2W_AUTH_RESPONSE_SIZE];

	memset(&guard, 0xa5, sizeof(guard));
	hz2w_auth_response(challenge, guard.out);
	CHECK(!memcmp(challenge, original, sizeof(challenge)));
	{
		unsigned int i;
		int clean = 1;

		for (i = 0; i < 8; i++)
			clean &= guard.pre[i] == 0xa5 && guard.post[i] == 0xa5;
		CHECK(clean);
	}
	hz2w_auth_response(challenge, again);
	CHECK(!memcmp(again, guard.out, sizeof(again)));
	/* 出力の領域が入力と重ならない通常の使い方のほか、呼び出しの間に状態を持たないこと (別の入力を挟んでも同じ) */
	{
		const u8 other[HZ2W_AUTH_CHALLENGE_SIZE] = { 0x01, 0x02, 0x03, 0x04 };
		u8 scratch[HZ2W_AUTH_RESPONSE_SIZE];

		hz2w_auth_response(other, scratch);
		hz2w_auth_response(challenge, again);
		CHECK(!memcmp(again, guard.out, sizeof(again)));
	}
}

int main(void)
{
	test_vendor_pairs();
	test_reference_vectors();
	test_purity();
	printf("%d checks, %d failures\n", checks, fails);
	return fails ? 1 : 0;
}
