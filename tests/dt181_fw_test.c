// SPDX-License-Identifier: GPL-2.0-only
/*
 * fwtool の DT181 バンドル組み立て (dt181fw.c) の単体試験。
 *
 * 実アプリと実バイナリはリポジトリに含められないため、Base64、Mach-O の
 * 対応読み出し、P181A1 の並び、検証での棄却を合成フィクスチャで確かめる。
 * 実アプリから生成した束が dt181.bin と一致する確認は手作業で行う
 * (docs/20261218_dt181_design.md の段階 1)。
 */

#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "dt181fw.h"
#include "sha256.h"
#include "md5.h"

static int failures;
static int checks;

#define CHECK(cond) \
	do { \
		checks++; \
		if (!(cond)) { \
			fprintf(stderr, "%s:%d: CHECK failed: %s\n", __FILE__, __LINE__, #cond); \
			failures++; \
		} \
	} while (0)

static void put_le32(uint8_t *p, uint32_t v)
{
	p[0] = (uint8_t)v;
	p[1] = (uint8_t)(v >> 8);
	p[2] = (uint8_t)(v >> 16);
	p[3] = (uint8_t)(v >> 24);
}

static uint32_t get_le32(const uint8_t *p)
{
	return (uint32_t)p[0] | (uint32_t)p[1] << 8 | (uint32_t)p[2] << 16 | (uint32_t)p[3] << 24;
}

static void test_sha256(void)
{
	char hex[65];
	uint8_t digest[32];
	struct sha256_ctx ctx;
	static const uint8_t expect_abc[32] = {
		0xba, 0x78, 0x16, 0xbf, 0x8f, 0x01, 0xcf, 0xea, 0x41, 0x41, 0x40, 0xde, 0x5d, 0xae, 0x22, 0x23,
		0xb0, 0x03, 0x61, 0xa3, 0x96, 0x17, 0x7a, 0x9c, 0xb4, 0x10, 0xff, 0x61, 0xf2, 0x00, 0x15, 0xad
	};
	int i;

	sha256_hex("", 0, hex);
	CHECK(!strcmp(hex, "e3b0c44298fc1c149afbf4c8996fb92427ae41e4649b934ca495991b7852b855"));
	sha256_calc("abc", 3, digest);
	CHECK(!memcmp(digest, expect_abc, 32));

	/* 1 バイトずつ流しても一括と同じになること */
	sha256_init(&ctx);
	for (i = 0; i < 3; i++)
		sha256_update(&ctx, "abc" + i, 1);
	sha256_final(&ctx, digest);
	CHECK(!memcmp(digest, expect_abc, 32));
}

static void test_md5(void)
{
	uint8_t digest[16];
	struct md5_ctx ctx;
	static const uint8_t expect_empty[16] = {
		0xd4, 0x1d, 0x8c, 0xd9, 0x8f, 0x00, 0xb2, 0x04, 0xe9, 0x80, 0x09, 0x98, 0xec, 0xf8, 0x42, 0x7e
	};
	static const uint8_t expect_abc[16] = {
		0x90, 0x01, 0x50, 0x98, 0x3c, 0xd2, 0x4f, 0xb0, 0xd6, 0x96, 0x3f, 0x7d, 0x28, 0xe1, 0x7f, 0x72
	};
	int i;

	md5_calc("", 0, digest);
	CHECK(!memcmp(digest, expect_empty, 16));
	md5_calc("abc", 3, digest);
	CHECK(!memcmp(digest, expect_abc, 16));

	md5_init(&ctx);
	for (i = 0; i < 3; i++)
		md5_update(&ctx, "abc" + i, 1);
	md5_final(&ctx, digest);
	CHECK(!memcmp(digest, expect_abc, 16));
}

static void check_b64(const char *in, const char *expect, size_t expect_len)
{
	uint8_t out[64];
	size_t out_len = 0;

	CHECK(dt181_base64_decode(in, strlen(in), out, sizeof(out), &out_len) == 0);
	CHECK(out_len == expect_len);
	CHECK(!memcmp(out, expect, expect_len));
}

static void test_base64(void)
{
	uint8_t out[64];
	size_t out_len = 0;

	check_b64("", "", 0);
	check_b64("TWFu", "Man", 3);
	check_b64("TWE=", "Ma", 2);
	check_b64("TQ==", "M", 1);
	check_b64("aGVsbG8sIHdvcmxkIQ==", "hello, world!", 13);

	/* 長さだけを先に聞けること */
	CHECK(dt181_base64_decode("TWFu", 4, NULL, 0, &out_len) == 0);
	CHECK(out_len == 3);

	/* 不正な入力は失敗すること */
	CHECK(dt181_base64_decode("TWF", 3, out, sizeof(out), &out_len) != 0);
	CHECK(dt181_base64_decode("TW$u", 4, out, sizeof(out), &out_len) != 0);
	CHECK(dt181_base64_decode("TW=u", 4, out, sizeof(out), &out_len) != 0);
	CHECK(dt181_base64_decode("TWFu", 4, out, 2, &out_len) != 0);
}

/* 合成した 32 ビット Mach-O: ヘッダ 28 バイト、LC_SEGMENT 1 つ
 * (vmaddr 0x1000、fileoff 84、filesize 16)、本体 16 バイト。 */
static void build_macho(uint8_t *bin, size_t *size)
{
	size_t i;

	memset(bin, 0, 100);
	bin[0] = 0xce; bin[1] = 0xfa; bin[2] = 0xed; bin[3] = 0xfe;
	put_le32(bin + 16, 1);		/* ncmds */
	put_le32(bin + 20, 56);		/* sizeofcmds */
	put_le32(bin + 28, 1);		/* LC_SEGMENT */
	put_le32(bin + 32, 56);		/* cmdsize */
	put_le32(bin + 28 + 24, 0x1000);	/* vmaddr */
	put_le32(bin + 28 + 28, 16);	/* vmsize */
	put_le32(bin + 28 + 32, 84);	/* fileoff */
	put_le32(bin + 28 + 36, 16);	/* filesize */
	for (i = 0; i < 16; i++)
		bin[84 + i] = (uint8_t)(i * 3 + 1);
	*size = 100;
}

static void test_macho_read(void)
{
	uint8_t bin[100], out[16];
	size_t size, i;

	build_macho(bin, &size);

	CHECK(dt181_macho_read(bin, size, 0x1000, 16, out) == 0);
	for (i = 0; i < 16; i++)
		CHECK(out[i] == (uint8_t)(i * 3 + 1));

	CHECK(dt181_macho_read(bin, size, 0x1004, 8, out) == 0);
	CHECK(out[0] == bin[88] && out[7] == bin[95]);

	/* セグメントの外、末尾を越える読みは失敗すること */
	CHECK(dt181_macho_read(bin, size, 0x1010, 1, out) != 0);
	CHECK(dt181_macho_read(bin, size, 0x0ff0, 16, out) != 0);
	CHECK(dt181_macho_read(bin, size, 0x1008, 16, out) != 0);

	/* 形式不正は失敗すること */
	bin[0] = 0xcf;
	CHECK(dt181_macho_read(bin, size, 0x1000, 16, out) != 0);
	bin[0] = 0xce;
	CHECK(dt181_macho_read(bin, 20, 0x1000, 16, out) != 0);
	put_le32(bin + 16, 100);	/* 実在しないコマンド数 */
	CHECK(dt181_macho_read(bin, size, 0x2000, 4, out) != 0);
}

static void test_pack(void)
{
	uint8_t fpga[100], bootstrap[16], validation[64];
	uint8_t out[8 + 12 + 100 + 16 + 64];
	struct dt181_expect expect;
	size_t out_len = 0, i;

	for (i = 0; i < sizeof(fpga); i++)
		fpga[i] = (uint8_t)(i + 1);
	for (i = 0; i < sizeof(bootstrap); i++)
		bootstrap[i] = (uint8_t)(0xa0 + i);
	for (i = 0; i < sizeof(validation); i++)
		validation[i] = (uint8_t)(0x50 + i);

	memset(&expect, 0, sizeof(expect));
	expect.fpga_size = sizeof(fpga);
	expect.bootstrap_size = sizeof(bootstrap);
	expect.validation_size = sizeof(validation);
	sha256_hex(fpga, sizeof(fpga), expect.fpga_sha256);
	sha256_hex(bootstrap, sizeof(bootstrap), expect.bootstrap_sha256);
	sha256_hex(validation, sizeof(validation), expect.validation_sha256);

	CHECK(dt181_pack(fpga, sizeof(fpga), bootstrap, sizeof(bootstrap),
			 validation, sizeof(validation), &expect,
			 out, sizeof(out), &out_len) == 0);
	CHECK(out_len == sizeof(out));
	CHECK(!memcmp(out, "P181A1\0\0", 8));
	CHECK(get_le32(out + 8) == sizeof(fpga));
	CHECK(get_le32(out + 12) == sizeof(bootstrap));
	CHECK(get_le32(out + 16) == sizeof(validation));
	CHECK(!memcmp(out + 20, fpga, sizeof(fpga)));
	CHECK(!memcmp(out + 20 + sizeof(fpga), bootstrap, sizeof(bootstrap)));
	CHECK(!memcmp(out + 20 + sizeof(fpga) + sizeof(bootstrap), validation, sizeof(validation)));

	/* 出力先が足りない場合は失敗すること */
	CHECK(dt181_pack(fpga, sizeof(fpga), bootstrap, sizeof(bootstrap),
			 validation, sizeof(validation), &expect,
			 out, sizeof(out) - 1, &out_len) != 0);

	/* 大きさが期待値と違う場合は失敗すること */
	CHECK(dt181_pack(fpga, sizeof(fpga) - 1, bootstrap, sizeof(bootstrap),
			 validation, sizeof(validation), &expect,
			 out, sizeof(out), &out_len) != 0);
}

static void test_pack_rejects_hash_mismatch(void)
{
	/* manifest と同じ大きさでも、中身が違えば SHA-256 で棄却されること */
	uint8_t *fpga = (uint8_t *)calloc(1, DT181_FPGA_SIZE);
	uint8_t bootstrap[DT181_BOOTSTRAP_SIZE] = { 0 };
	uint8_t validation[DT181_VALIDATION_SIZE] = { 0 };
	uint8_t *out = (uint8_t *)malloc(DT181_BUNDLE_SIZE);
	size_t out_len = 0;

	CHECK(fpga != NULL && out != NULL);
	if (!fpga || !out) {
		free(fpga);
		free(out);
		return;
	}
	CHECK(dt181_pack(fpga, DT181_FPGA_SIZE, bootstrap, sizeof(bootstrap),
			 validation, sizeof(validation), &dt181_expect_default,
			 out, DT181_BUNDLE_SIZE, &out_len) != 0);
	free(fpga);
	free(out);
}

int main(void)
{
	test_sha256();
	test_md5();
	test_base64();
	test_macho_read();
	test_pack();
	test_pack_rejects_hash_mismatch();

	if (failures) {
		fprintf(stderr, "dt181_fw_test: %d of %d checks FAILED\n", failures, checks);
		return 1;
	}
	printf("dt181_fw_test: all %d checks passed\n", checks);
	return 0;
}
