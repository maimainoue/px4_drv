/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * PIX-DT181-PU0 の暗号部品 (driver/common/dt181/dt181_crypto) の自動試験。
 *
 * 確認するのは、AES-CTR を分割して呼んでも 1 回で呼んだときと同じ列になり、
 * カウンターが末尾 counter_bytes バイトだけ進むこと、RSA-1024 の生の冪乗が
 * 既知のベクトル (Python で生成し検証済み) と一致すること、鍵生成の往復が
 * 元に戻ること、受け付け条件 (modulus の形、in >= modulus) を断ること。
 * 期待値は recpixy の crypto_test.go / ts_test.go と同じ観点で再導出した。
 *
 * build: gcc -Wall -Wextra -I driver/common/dt181 -I driver/common/dth11 \
 *            tests/dt181_crypto_test.c driver/common/dt181/dt181_crypto.c \
 *            driver/common/dth11/dth11_crypto.c -o dt181_crypto_test
 */
#include "dt181_crypto.h"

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

/* 試験用の決定的な乱数 (xorshift64) */
struct test_rand {
	u64 s;
};

static int test_rand_fn(void *priv, void *buf, size_t len)
{
	struct test_rand *r = priv;
	u8 *p = buf;
	size_t i;

	for (i = 0; i < len; i++) {
		r->s ^= r->s << 13;
		r->s ^= r->s >> 7;
		r->s ^= r->s << 17;
		p[i] = (u8)(r->s >> 32);
	}
	return 0;
}

static int hexval(char c)
{
	if (c >= '0' && c <= '9')
		return c - '0';
	if (c >= 'a' && c <= 'f')
		return c - 'a' + 10;
	return c - 'A' + 10;
}

static void unhex(u8 *out, const char *hex, size_t len)
{
	size_t i;

	for (i = 0; i < len; i++)
		out[i] = (u8)((hexval(hex[2 * i]) << 4) | hexval(hex[2 * i + 1]));
}

/* recpixy の TestCTRSplitAndAdvance と同じ観点 */
static void test_ctr_split_and_advance(void)
{
	static const u8 key[16] = { 0x00, 0x01, 0x02, 0x03, 0x04, 0x05, 0x06, 0x07,
				    0x08, 0x09, 0x0a, 0x0b, 0x0c, 0x0d, 0x0e, 0x0f };
	static const u8 iv[16] = { 0xf0, 0xe1, 0xd2, 0xc3, 0xb4, 0xa5, 0x96, 0x87,
				   0x78, 0x69, 0x5a, 0x4b, 0x3c, 0x2d, 0x1e, 0x0f };
	u8 data[40], a[40], b[40], ctr[16], want[16];
	struct dt181_ctr one, two;

	memset(data, 0x5a, sizeof(data));
	memcpy(a, data, sizeof(a));
	memcpy(b, data, sizeof(b));
	CHECK(dt181_ctr_init(&one, key, iv, 8) == 0);
	dt181_ctr_apply(&one, a, sizeof(a));
	CHECK(dt181_ctr_init(&two, key, iv, 8) == 0);
	dt181_ctr_apply(&two, b, 13); /* ブロック境界でない位置で区切る */
	dt181_ctr_apply(&two, b + 13, sizeof(b) - 13);
	CHECK(!memcmp(a, b, sizeof(a)));
	/* 40 バイト = 3 ブロック消費 → IV の末尾 8 バイトが +3 (先頭 8 バイトは不変) */
	memcpy(want, iv, 16);
	want[15] += 3;
	dt181_ctr_counter(&one, ctr);
	CHECK(!memcmp(ctr, want, 16));
	dt181_ctr_counter(&two, ctr);
	CHECK(!memcmp(ctr, want, 16));
	/* counter_bytes の範囲外は断る */
	CHECK(dt181_ctr_init(&one, key, iv, 0) == -EINVAL);
	CHECK(dt181_ctr_init(&one, key, iv, 17) == -EINVAL);
}

/* Python で生成し検証済みの RSA-1024 ベクトル */
static const char vec_n[] =
	"ed8f340f7f01cea385ef44c0940a2c011408bd56d9af7515369d9c1c64ee0c91"
	"fa35a162a8bad13e8f1f550820ec0b644a99a445adc2d26b2033f0472d26075f"
	"c5023b53f3478d1eca6d60c366e14bc3823399279d12a3e37fd79aa5df603ae"
	"0f5f1fa506b46500d98536224226097bd3d9ee5079fc84dcd3130c3867e649ccf";
static const char vec_d[] =
	"923a850c48dcbeeacf65e2073cd92a0f1bdae9598db3c039679e0adb3b9180b1"
	"56b82e78416e85a0a18ee2d397185546cdd8d75280cc1ca40e758a20f5fca3a"
	"a3344b9353c27c67fdc425c3588ae14755ef1782fe35356250446c2dee5c788"
	"79c28d2c765361738e0fd818ffdef2d5f9ba496ed4fe455a20e2097dc7395b0b29";
static const char vec_msg[] =
	"010306090c0f1215181b1e2124272a2d303336393c3f4245484b4e5154575a5d"
	"606366696c6f7275787b7e8184878a8d909396999c9fa2a5a8abaeb1b4b7babd"
	"c0c3c6c9cccfd2d5d8dbdee1e4e7eaedf0f3f6f9fcff0205080b0e1114171a1d"
	"202326292c2f3235383b3e4144474a4d505356595c5f6265686b6e7174777a7d";
static const char vec_enc[] =
	"a3c32925b99ef90973008b533f7a1af7d77b00ccf8a1a0820877cc3bf13bbb98"
	"0bb2bfc4c975b436b8f6e8f9494530dadb4ddaccb854857171b92a0dbb36e324"
	"10c86534d59c045f81cc14875067b2213c40f37c322204f5d20d6df6d7bc3de"
	"15f28736618c1c5d7d68f879999a50adf433d4bf40425af2d2275849f87b788bd";

static void test_rsa_vectors(void)
{
	u8 n[128], d[128], msg[128], enc[128], out[128], e[128];

	unhex(n, vec_n, 128);
	unhex(d, vec_d, 128);
	unhex(msg, vec_msg, 128);
	unhex(enc, vec_enc, 128);
	memset(e, 0, sizeof(e));
	e[125] = 0x01; /* 65537 = 0x010001 (ビッグエンディアンの末尾 3 バイト) */
	e[126] = 0x00;
	e[127] = 0x01;
	CHECK(dt181_rsa_apply(out, msg, e, n) == 0);
	CHECK(!memcmp(out, enc, 128));
	CHECK(dt181_rsa_apply(out, enc, d, n) == 0);
	CHECK(!memcmp(out, msg, 128));
	/* in == n は受け付けない */
	CHECK(dt181_rsa_apply(out, n, e, n) == -EINVAL);
	/* modulus が偶数なら受け付けない */
	n[127] &= 0xfe;
	CHECK(dt181_rsa_apply(out, msg, e, n) == -EINVAL);
	unhex(n, vec_n, 128);
	/* modulus の最上位ビットが立たない (1024 ビット未満) なら受け付けない */
	n[0] &= 0x7f;
	CHECK(dt181_rsa_apply(out, msg, e, n) == -EINVAL);
}

static void test_rsa_generate_roundtrip(void)
{
	struct test_rand rnd = { 0x9e3779b97f4a7c15ULL };
	u8 mod[128], priv[128], e[128], msg[128], enc[128], dec[128];
	size_t i;

	CHECK(dt181_rsa_generate(test_rand_fn, &rnd, mod, priv) == 0);
	/* modulus は 1024 ビット (最上位ビットが立つ) */
	CHECK(mod[0] & 0x80);
	memset(e, 0, sizeof(e));
	e[125] = 0x01;
	e[126] = 0x00;
	e[127] = 0x01;
	for (i = 0; i < sizeof(msg); i++)
		msg[i] = (u8)(i * 3);
	msg[0] = 0x01;
	CHECK(dt181_rsa_apply(enc, msg, e, mod) == 0);
	CHECK(dt181_rsa_apply(dec, enc, priv, mod) == 0);
	CHECK(!memcmp(dec, msg, 128));
	/* in == n は受け付けない */
	CHECK(dt181_rsa_apply(enc, mod, e, mod) == -EINVAL);
}

int main(void)
{
	test_ctr_split_and_advance();
	test_rsa_vectors();
	test_rsa_generate_roundtrip();
	printf("%d checks, %d failures\n", checks, fails);
	return fails ? 1 : 0;
}
