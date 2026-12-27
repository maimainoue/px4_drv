// SPDX-License-Identifier: GPL-2.0-only
/*
 * fwtool の FZ ファームウェア抽出 (fzfw.c) の単体試験。
 *
 * 公式パッケージと実ファームウェアはリポジトリに含められないため、
 * 大きさとマジックだけを満たす合成ファイルで、検証での棄却と
 * サブディレクトリ探索、2 本そろわない場合に何も返さないことを確かめる。
 * 実パッケージから取り出した 2 本が既知のファイルと一致する確認は
 * 手作業で行う (docs/20261224_fz_design.md の段階 1)。
 */

#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <sys/stat.h>

#include "fzfw.h"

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

static void write_fw(const char *path, size_t len, int good_magic, uint8_t seed)
{
	FILE *fp = fopen(path, "wb");
	uint8_t buf[4096];
	size_t off = 0;

	if (!fp) {
		perror(path);
		exit(2);
	}
	memset(buf, seed, sizeof(buf));
	if (good_magic)
		memcpy(buf, FZFW_MAGIC, FZFW_MAGIC_SIZE);
	while (off < len) {
		size_t n = len - off;
		if (n > sizeof(buf))
			n = sizeof(buf);
		if (fwrite(buf, n, 1, fp) < 1) {
			perror("fwrite");
			exit(2);
		}
		off += n;
		memset(buf, seed, sizeof(buf));
	}
	fclose(fp);
}

static void join(char *out, size_t cap, const char *a, const char *b)
{
	snprintf(out, cap, "%s/%s", a, b);
}

static void test_validate(void)
{
	static uint8_t buf[FZFW_IDLE_SIZE];

	memset(buf, 0, sizeof(buf));
	CHECK(fzfw_validate(buf, sizeof(buf), FZFW_IDLE_SIZE) != 0);
	memcpy(buf, FZFW_MAGIC, FZFW_MAGIC_SIZE);
	CHECK(fzfw_validate(buf, sizeof(buf), FZFW_IDLE_SIZE) == 0);
	CHECK(fzfw_validate(buf, sizeof(buf) - 1, FZFW_IDLE_SIZE) != 0);
	CHECK(fzfw_validate(buf, sizeof(buf), FZFW_TRC_SIZE) != 0);
	CHECK(fzfw_validate(NULL, sizeof(buf), FZFW_IDLE_SIZE) != 0);
}

static void test_extract(void)
{
	char dir[] = "/tmp/fzfw_test_XXXXXX";
	char sub[1200], path[1200];
	uint8_t *idle = NULL, *trc = NULL;
	size_t idle_len = 0, trc_len = 0;

	CHECK(mkdtemp(dir) != NULL);

	/* パッケージ直下に idle、Driver/x64 に trc がある形 */
	join(path, sizeof(path), dir, "gvmvpfz_idle.bin");
	write_fw(path, FZFW_IDLE_SIZE, 1, 0x11);
	join(sub, sizeof(sub), dir, "Driver");
	CHECK(mkdir(sub, 0777) == 0);
	join(sub, sizeof(sub), dir, "Driver/x64");
	CHECK(mkdir(sub, 0777) == 0);
	join(path, sizeof(path), sub, "gvmvpfz_trc.bin");
	write_fw(path, FZFW_TRC_SIZE, 1, 0x22);

	CHECK(fzfw_extract(dir, &idle, &idle_len, &trc, &trc_len) == 0);
	CHECK(idle_len == FZFW_IDLE_SIZE);
	CHECK(trc_len == FZFW_TRC_SIZE);
	if (idle && idle_len == FZFW_IDLE_SIZE) {
		CHECK(!memcmp(idle, FZFW_MAGIC, FZFW_MAGIC_SIZE));
		CHECK(idle[FZFW_MAGIC_SIZE] == 0x11);
	}
	if (trc && trc_len == FZFW_TRC_SIZE)
		CHECK(trc[FZFW_MAGIC_SIZE] == 0x22);
	free(idle);
	free(trc);
	idle = trc = NULL;

	/* trc のマジックが壊れていると、2 本とも返らない */
	join(path, sizeof(path), sub, "gvmvpfz_trc.bin");
	write_fw(path, FZFW_TRC_SIZE, 0, 0x22);
	CHECK(fzfw_extract(dir, &idle, &idle_len, &trc, &trc_len) != 0);
	CHECK(idle == NULL && trc == NULL);

	/* idle の大きさが違う場合も失敗する */
	join(path, sizeof(path), sub, "gvmvpfz_trc.bin");
	write_fw(path, FZFW_TRC_SIZE, 1, 0x22);
	join(path, sizeof(path), dir, "gvmvpfz_idle.bin");
	write_fw(path, FZFW_IDLE_SIZE - 1, 1, 0x11);
	CHECK(fzfw_extract(dir, &idle, &idle_len, &trc, &trc_len) != 0);
	CHECK(idle == NULL && trc == NULL);

	/* 存在しないディレクトリは失敗する */
	CHECK(fzfw_extract("/nonexistent-fzfw-dir", &idle, &idle_len, &trc, &trc_len) != 0);
}

int main(void)
{
	test_validate();
	test_extract();
	printf("fz_fw_test: %d checks, %d failures\n", checks, failures);
	return failures ? 1 : 0;
}
