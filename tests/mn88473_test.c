/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Astrometa T2hybrid の復調器共通層 (driver/common/demod/mn88473.c) の自動試験。
 *
 * 公式 Windows ドライバーの USB 通信の採取から取り出した、選局 1 回分の復調器の書き込み
 * (選局準備の 1 回と、DVB-C 設定の 50 回。26 回の選局で全部同一) を期待列にして、この層が同じ順序、
 * 同じ値で、1 レジスタずつ書くことを確認する。ほかに、ファームウェアの転送 (cold と warm、区切り、
 * パリティ検査)、ロックの判定、C/N の計算、失敗と切断の扱いを確認する。
 * 実機の代用ではない。実機で確認した範囲は docs/20261129_t2hybrid_design.md を参照。
 *
 * 期待列は、採取 (usbmon) から次の方針で取り出して、定数として写した。採取ファイルは含めない。
 *   - 含める: I2C アドレス 0x18、0x1a、0x1c (bank 0、1、2) への、選局の前後の書き込みと読み出し。
 *   - 含めない: 約 0.93 秒ごとのステータスのポーリング。
 *
 * build: cc -Wall -Wextra -I driver/common/demod tests/mn88473_test.c \
 *            driver/common/demod/mn88473.c -o mn88473_test
 */
#include "mn88473.h"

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

struct op {
	u8 bank, reg;
	bool is_read;
	u8 val;
};

/* 公式の選局準備: チューナーの設定の前に、bank 2 のレジスタ 0x05 へ 0x00 */
static const struct op official_prepare[] = {
	{ 2, 0x05, false, 0x00 },
};

/* 公式の DVB-C 設定: チューナーの設定の後 (50 回。読み出しの val は、採取で返った値)。26 回の選局で同一。 */
static const struct op official_config[] = {
	{ 2, 0x00, false, 0x18 },
	{ 2, 0x01, false, 0x01 },
	{ 2, 0x02, false, 0x21 },
	{ 2, 0x03, false, 0x04 },
	{ 2, 0x0b, false, 0x00 },
	{ 2, 0x10, false, 0x33 },
	{ 2, 0x11, false, 0xea },
	{ 2, 0x12, false, 0xb3 },
	{ 2, 0x13, false, 0xaf },
	{ 2, 0x14, false, 0x00 },
	{ 2, 0x15, false, 0x00 },
	{ 2, 0x16, false, 0x11 },
	{ 2, 0x17, false, 0xec },
	{ 2, 0x18, false, 0x11 },
	{ 2, 0x19, false, 0xec },
	{ 2, 0x2d, false, 0x3b },
	{ 2, 0x2e, false, 0x00 },
	{ 2, 0x56, false, 0x0d },
	{ 0, 0x02, false, 0x13 },
	{ 0, 0x03, false, 0x80 },
	{ 0, 0x04, false, 0xba },
	{ 0, 0x05, false, 0x91 },
	{ 0, 0x08, false, 0x28 },
	{ 0, 0x0a, false, 0x1a },
	{ 0, 0x13, false, 0x1f },
	{ 0, 0x19, false, 0x03 },
	{ 0, 0x1d, false, 0xb0 },
	{ 0, 0x2a, false, 0x72 },
	{ 0, 0x2d, false, 0x00 },
	{ 0, 0x3c, false, 0x00 },
	{ 0, 0x3f, false, 0xf8 },
	{ 0, 0x40, false, 0xf4 },
	{ 0, 0x41, false, 0x08 },
	{ 0, 0xd2, false, 0x29 },
	{ 0, 0xd4, false, 0x55 },
	{ 0, 0xd7, false, 0x04 },
	{ 1, 0x10, false, 0x10 },
	{ 1, 0x11, false, 0xab },
	{ 1, 0x12, false, 0x0d },
	{ 1, 0x13, false, 0xae },
	{ 1, 0x14, false, 0x1d },
	{ 1, 0x15, false, 0x9d },
	{ 1, 0xbe, false, 0x08 },
	{ 1, 0xc6, false, 0x22 },
	{ 2, 0x09, true, 0x08 },
	{ 2, 0x09, false, 0x08 },
	{ 2, 0x08, false, 0x1d },
	{ 0, 0xb2, false, 0x37 },
	{ 0, 0xd7, false, 0x04 },
	{ 2, 0xf8, false, 0x9f },
};


/* 公式の定期処理 1 周期 (21 操作) の採取 3 周期。ロック中が 2 周期、不ロックが 1 周期。 */
struct poll_vec {
	const char *label;
	const struct op *ops;
	bool locked;
	u8 status83;
	s32 cnr_mdb;
	u8 agc86, agc87;
	u8 ber[5];
};

static const struct op poll_ops_0[] = {
	{ 1, 0x85, true, 0x9f },
	{ 1, 0x89, true, 0x03 },
	{ 2, 0x7b, false, 0x01 },
	{ 2, 0x86, true, 0x89 },
	{ 2, 0x87, true, 0x40 },
	{ 1, 0xa1, true, 0x1a },
	{ 1, 0xa2, true, 0x77 },
	{ 1, 0xa3, true, 0x00 },
	{ 1, 0xa4, true, 0x37 },
	{ 0, 0x5b, true, 0x59 },
	{ 0, 0x5b, false, 0x59 },
	{ 0, 0x60, true, 0x05 },
	{ 0, 0x60, false, 0x05 },
	{ 0, 0x92, true, 0x00 },
	{ 0, 0x93, true, 0x00 },
	{ 0, 0x94, true, 0x00 },
	{ 0, 0x95, true, 0x3a },
	{ 0, 0x96, true, 0x5b },
	{ 1, 0x83, true, 0x80 },
	{ 1, 0x85, true, 0x9f },
	{ 1, 0x89, true, 0x03 },
};
static const struct op poll_ops_1[] = {
	{ 1, 0x85, true, 0x1d },
	{ 1, 0x89, true, 0x06 },
	{ 2, 0x7b, false, 0x01 },
	{ 2, 0x86, true, 0xd7 },
	{ 2, 0x87, true, 0x80 },
	{ 1, 0xa1, true, 0x7f },
	{ 1, 0xa2, true, 0xff },
	{ 1, 0xa3, true, 0x7f },
	{ 1, 0xa4, true, 0xff },
	{ 0, 0x5b, true, 0x59 },
	{ 0, 0x5b, false, 0x59 },
	{ 0, 0x60, true, 0x05 },
	{ 0, 0x60, false, 0x05 },
	{ 0, 0x92, true, 0xff },
	{ 0, 0x93, true, 0xff },
	{ 0, 0x94, true, 0xff },
	{ 0, 0x95, true, 0x00 },
	{ 0, 0x96, true, 0x00 },
	{ 1, 0x83, true, 0x01 },
	{ 1, 0x85, true, 0x14 },
	{ 1, 0x89, true, 0x06 },
};
static const struct op poll_ops_2[] = {
	{ 1, 0x85, true, 0x9f },
	{ 1, 0x89, true, 0x03 },
	{ 2, 0x7b, false, 0x01 },
	{ 2, 0x86, true, 0x77 },
	{ 2, 0x87, true, 0x00 },
	{ 1, 0xa1, true, 0x1a },
	{ 1, 0xa2, true, 0x78 },
	{ 1, 0xa3, true, 0x00 },
	{ 1, 0xa4, true, 0x2f },
	{ 0, 0x5b, true, 0x59 },
	{ 0, 0x5b, false, 0x59 },
	{ 0, 0x60, true, 0x05 },
	{ 0, 0x60, false, 0x05 },
	{ 0, 0x92, true, 0x01 },
	{ 0, 0x93, true, 0x3b },
	{ 0, 0x94, true, 0x83 },
	{ 0, 0x95, true, 0x38 },
	{ 0, 0x96, true, 0x7a },
	{ 1, 0x83, true, 0x80 },
	{ 1, 0x85, true, 0x9f },
	{ 1, 0x89, true, 0x03 },
};
static const struct poll_vec poll_vecs[] = {
	{ "win_369", poll_ops_0, true, 0x80, 29936, 0x89, 0x40, { 0x00, 0x00, 0x00, 0x3a, 0x5b } },
	{ "win_93", poll_ops_1, false, 0x01, 9031, 0xd7, 0x80, { 0xff, 0xff, 0xff, 0x00, 0x00 } },
	{ "win_uhf2", poll_ops_2, true, 0x80, 30620, 0x77, 0x00, { 0x01, 0x3b, 0x83, 0x38, 0x7a } },
};

#define COUNT(a) (sizeof(a) / sizeof((a)[0]))
#define LOG_MAX 4096

struct logged {
	bool is_read;
	u8 bank, reg;
	u16 len;
	u8 first;
};

struct mock {
	/* レジスタファイルの模擬。読み出しはここから返し、書き込みはここへ入れる (ファームウェアの 0xf6 を除く)。 */
	u8 regs[MN88473_NUM_BANKS][256];
	struct logged log[LOG_MAX];
	unsigned int calls;
	/* 通し番号 (0 起点) calls が fail_at の呼び出しで fail_ret を返す。-1 は注入しない。 */
	int fail_at;
	int fail_ret;
	/* ファームウェアとして 0xf6 へ書かれたバイト列 */
	u8 fw_seen[4096];
	size_t fw_seen_len;
	unsigned int fw_writes;
	unsigned int max_fw_chunk;
	/* 1 バイト書き込み以外の書き込み (ファームウェアを除く) の回数 */
	unsigned int multi_byte_writes;
	/* 期待列との照合 */
	const struct op *expect;
	unsigned int expect_count;
	unsigned int pos;
	unsigned int mismatches;
};

static int mock_write(void *priv, u8 bank, u8 reg, const u8 *data, u16 len)
{
	struct mock *m = priv;
	unsigned int n = m->calls++;

	if (n < LOG_MAX) {
		m->log[n].is_read = false;
		m->log[n].bank = bank;
		m->log[n].reg = reg;
		m->log[n].len = len;
		m->log[n].first = data[0];
	}
	if (m->fail_at >= 0 && n == (unsigned int)m->fail_at)
		return m->fail_ret;
	if (bank == 0 && reg == 0xf6) {
		if (m->fw_seen_len + len <= sizeof(m->fw_seen))
			memcpy(m->fw_seen + m->fw_seen_len, data, len);
		m->fw_seen_len += len;
		m->fw_writes++;
		if (len > m->max_fw_chunk)
			m->max_fw_chunk = len;
		return 0;
	}
	if (len != 1)
		m->multi_byte_writes++;
	if (m->expect) {
		const struct op *e = m->pos < m->expect_count ? &m->expect[m->pos] : NULL;

		if (!e || e->is_read || e->bank != bank || e->reg != reg || len != 1 || e->val != data[0])
			m->mismatches++;
		m->pos++;
	}
	m->regs[bank][reg] = data[0];
	return 0;
}

static int mock_read(void *priv, u8 bank, u8 reg, u8 *data, u16 len)
{
	struct mock *m = priv;
	unsigned int n = m->calls++;
	u16 i;

	if (n < LOG_MAX) {
		m->log[n].is_read = true;
		m->log[n].bank = bank;
		m->log[n].reg = reg;
		m->log[n].len = len;
		m->log[n].first = 0;
	}
	if (m->fail_at >= 0 && n == (unsigned int)m->fail_at)
		return m->fail_ret;
	if (m->expect) {
		const struct op *e = m->pos < m->expect_count ? &m->expect[m->pos] : NULL;

		if (!e || !e->is_read || e->bank != bank || e->reg != reg || len != 1)
			m->mismatches++;
		else
			m->regs[bank][reg] = e->val;
		m->pos++;
	}
	for (i = 0; i < len; i++)
		data[i] = m->regs[bank][(u8)(reg + i)];
	return 0;
}

static const struct mn88473_ops ops = { mock_write, mock_read, NULL };

static void setup(struct mock *m, struct mn88473 *dev)
{
	memset(m, 0, sizeof(*m));
	m->fail_at = -1;
	mn88473_init_struct(dev, &ops, m);
}

/* ファームウェアが動作中 (warm) の状態へする。 */
static void make_active(struct mock *m, struct mn88473 *dev)
{
	m->regs[0][0xf5] = 0x00;
	CHECK(mn88473_init(dev, NULL, 0) == 0);
	CHECK(dev->active);
	m->calls = 0;
}

static void test_official_prepare_and_config(void)
{
	struct mock m;
	struct mn88473 dev;
	unsigned int all = MN88473_CFG_OFFICIAL_BANK2_13_19 | MN88473_CFG_OFFICIAL_BANK1_C6;

	setup(&m, &dev);
	make_active(&m, &dev);
	m.expect = official_prepare;
	m.expect_count = COUNT(official_prepare);
	CHECK(mn88473_prepare_tune(&dev) == 0);
	CHECK(m.mismatches == 0 && m.pos == m.expect_count);

	setup(&m, &dev);
	make_active(&m, &dev);
	m.expect = official_config;
	m.expect_count = COUNT(official_config);
	CHECK(mn88473_set_dvbc(&dev, all) == 0);
	CHECK(m.mismatches == 0);
	CHECK(m.pos == m.expect_count);
	/* 設定の書き込みは、1 レジスタずつ。複数バイトの一括書き込みは、ブリッジの I2C で EPIPE になった実績がある。 */
	CHECK(m.multi_byte_writes == 0);
	CHECK(COUNT(official_config) == 50);
}

/* 公式だけの書き込みを外せること。外した列は、公式の列から該当の書き込みを除いたものと一致する。 */
static bool is_bank2_13_19(const struct op *o)
{
	return o->bank == 2 && o->reg >= 0x13 && o->reg <= 0x19;
}

static bool is_bank1_c6(const struct op *o)
{
	return o->bank == 1 && o->reg == 0xc6;
}

static void check_flags(unsigned int flags)
{
	struct mock m;
	struct mn88473 dev;
	struct op expect[COUNT(official_config)];
	unsigned int n = 0;
	unsigned int i;

	for (i = 0; i < COUNT(official_config); i++) {
		const struct op *o = &official_config[i];

		if (is_bank2_13_19(o) && !(flags & MN88473_CFG_OFFICIAL_BANK2_13_19))
			continue;
		if (is_bank1_c6(o) && !(flags & MN88473_CFG_OFFICIAL_BANK1_C6))
			continue;
		expect[n++] = *o;
	}
	setup(&m, &dev);
	make_active(&m, &dev);
	m.expect = expect;
	m.expect_count = n;
	CHECK(mn88473_set_dvbc(&dev, flags) == 0);
	CHECK(m.mismatches == 0 && m.pos == n);
	CHECK(n == COUNT(official_config) - ((flags & MN88473_CFG_OFFICIAL_BANK2_13_19) ? 0 : 7) -
			   ((flags & MN88473_CFG_OFFICIAL_BANK1_C6) ? 0 : 1));
}

static void test_optional_official_writes(void)
{
	check_flags(0);
	check_flags(MN88473_CFG_OFFICIAL_BANK2_13_19);
	check_flags(MN88473_CFG_OFFICIAL_BANK1_C6);
}

/* 設定のどの位置で失敗しても、その転送で中断し、次へ進まない。 */
static void test_config_failure_aborts(void)
{
	unsigned int k;

	for (k = 0; k < COUNT(official_config); k++) {
		struct mock m;
		struct mn88473 dev;

		setup(&m, &dev);
		make_active(&m, &dev);
		m.fail_at = (int)k;
		m.fail_ret = -EPIPE;
		CHECK(mn88473_set_dvbc(&dev, 3) == -EPIPE);
		CHECK(m.calls == k + 1);
		CHECK(dev.available && dev.active);
	}
}

/* ファームウェア: 公式と同じ長さ (2271 バイト) で、cold のとき、転送する。 */
static void test_firmware_cold(void)
{
	struct mock m;
	struct mn88473 dev;
	u8 fw[2271];
	unsigned int i;
	size_t pos;

	for (i = 0; i < sizeof(fw); i++)
		fw[i] = (u8)(i * 7 + 3);
	setup(&m, &dev);
	m.regs[0][0xf5] = 0x01; /* cold */
	m.regs[0][0xf8] = 0x00; /* パリティ正常 */
	CHECK(mn88473_init(&dev, fw, sizeof(fw)) == 0);
	CHECK(dev.active);
	/* 順序: 0xf5 を読む、0xf5=0x03、0xf6 へ区切って書く、0xf8 を読む、0xf5=0x00 */
	CHECK(m.log[0].is_read && m.log[0].bank == 0 && m.log[0].reg == 0xf5);
	CHECK(!m.log[1].is_read && m.log[1].reg == 0xf5 && m.log[1].first == 0x03);
	CHECK(m.fw_seen_len == sizeof(fw));
	CHECK(!memcmp(m.fw_seen, fw, sizeof(fw)));
	CHECK(m.max_fw_chunk == MN88473_DEFAULT_FW_CHUNK);
	CHECK(m.fw_writes == (sizeof(fw) + MN88473_DEFAULT_FW_CHUNK - 1) / MN88473_DEFAULT_FW_CHUNK);
	pos = 2 + m.fw_writes;
	CHECK(m.log[pos].is_read && m.log[pos].reg == 0xf8);
	CHECK(!m.log[pos + 1].is_read && m.log[pos + 1].reg == 0xf5 && m.log[pos + 1].first == 0x00);
	CHECK(m.calls == pos + 2);
}

static void test_firmware_chunk_size_follows_setting(void)
{
	struct mock m;
	struct mn88473 dev;
	u8 fw[40] = { 1 };

	setup(&m, &dev);
	dev.fw_chunk = 7;
	m.regs[0][0xf5] = 0x01;
	CHECK(mn88473_init(&dev, fw, sizeof(fw)) == 0);
	CHECK(m.max_fw_chunk == 7 && m.fw_writes == 6 && m.fw_seen_len == 40);
}

/* warm: ファームウェアが動作中なら、転送しない。 */
static void test_firmware_warm(void)
{
	struct mock m;
	struct mn88473 dev;
	u8 fw[16] = { 0 };

	setup(&m, &dev);
	m.regs[0][0xf5] = 0x00;
	CHECK(mn88473_init(&dev, fw, sizeof(fw)) == 0);
	CHECK(dev.active && m.calls == 1 && m.fw_writes == 0);
}

/* cold でファームウェアが無い: -ENOENT。書き込みはせず、動作中にもしない。 */
static void test_firmware_missing(void)
{
	struct mock m;
	struct mn88473 dev;

	setup(&m, &dev);
	m.regs[0][0xf5] = 0x01;
	CHECK(mn88473_init(&dev, NULL, 0) == -ENOENT);
	CHECK(!dev.active && m.calls == 1);
	CHECK(mn88473_prepare_tune(&dev) == -ENXIO);
	CHECK(mn88473_set_dvbc(&dev, 0) == -ENXIO);
}

/* パリティ検査の失敗: -EBADMSG。ファームウェアを動作させない (0xf5 = 0x00 を書かない)。 */
static void test_firmware_parity_failure(void)
{
	struct mock m;
	struct mn88473 dev;
	u8 fw[30] = { 5 };
	unsigned int i;

	setup(&m, &dev);
	m.regs[0][0xf5] = 0x01;
	m.regs[0][0xf8] = 0x10;
	CHECK(mn88473_init(&dev, fw, sizeof(fw)) == -EBADMSG);
	CHECK(!dev.active);
	for (i = 0; i < m.calls; i++)
		CHECK(!(!m.log[i].is_read && m.log[i].reg == 0xf5 && m.log[i].first == 0x00));
}

/* ファームウェアの転送のどの位置で失敗しても、そこで中断し、動作中にしない。 */
static void test_firmware_failure_aborts(void)
{
	u8 fw[40] = { 9 };
	unsigned int total, k;
	struct mock m;
	struct mn88473 dev;

	setup(&m, &dev);
	m.regs[0][0xf5] = 0x01;
	CHECK(mn88473_init(&dev, fw, sizeof(fw)) == 0);
	total = m.calls;
	for (k = 0; k < total; k++) {
		setup(&m, &dev);
		m.regs[0][0xf5] = 0x01;
		m.fail_at = (int)k;
		m.fail_ret = -EIO;
		CHECK(mn88473_init(&dev, fw, sizeof(fw)) == -EIO);
		CHECK(m.calls == k + 1);
		CHECK(!dev.active);
	}
}

/* 切断: 以後の要求を転送せずに断り、動作中の記録を捨てる。 */
static void test_disconnect(void)
{
	struct mock m;
	struct mn88473 dev;
	bool locked;
	unsigned int calls;

	setup(&m, &dev);
	make_active(&m, &dev);
	m.fail_at = 2;
	m.fail_ret = -ENODEV;
	CHECK(mn88473_set_dvbc(&dev, 0) == -ENODEV);
	CHECK(!dev.available && !dev.active);
	calls = m.calls;
	CHECK(mn88473_prepare_tune(&dev) == -ENODEV);
	CHECK(mn88473_read_lock(&dev, &locked) == -ENODEV);
	CHECK(mn88473_init(&dev, NULL, 0) == -ENODEV);
	CHECK(m.calls == calls);
	mn88473_set_available(&dev, true);
	CHECK(dev.available && !dev.active);
	CHECK(mn88473_prepare_tune(&dev) == -ENXIO);
	CHECK(m.calls == calls);
}

/* ロック: bank 1 のレジスタ 0x85 のビット 6 が 0 で、0x89 のビット 0 が 1 のとき。公式の採取の値の組を含む。 */
static void check_lock(u8 r85, u8 r89, bool expect_locked, unsigned int expect_reads)
{
	struct mock m;
	struct mn88473 dev;
	bool locked = !expect_locked;

	setup(&m, &dev);
	make_active(&m, &dev);
	m.regs[1][0x85] = r85;
	m.regs[1][0x89] = r89;
	CHECK(mn88473_read_lock(&dev, &locked) == 0);
	CHECK(locked == expect_locked);
	CHECK(m.calls == expect_reads);
}

static void test_lock(void)
{
	check_lock(0x9f, 0x03, true, 2);  /* 採取: ロック中 (0x83 は 0x80) */
	check_lock(0x14, 0x02, false, 2); /* 採取: 選局直後 (0x83 は 0x01)。0x89 のビット 0 が 0 */
	check_lock(0x54, 0x03, false, 1); /* 0x85 のビット 6 が 1: 0x89 を読まずに、非ロック */
	check_lock(0x00, 0x01, true, 2);
}

static void check_cnr(u16 s, u16 n, s32 expect_mdb)
{
	s32 v = mn88473_cnr_mdb(s, n);
	s32 d = v - expect_mdb;

	if (d < 0)
		d = -d;
	if (d > 3)
		printf("  cnr(%u,%u) = %d, expected %d\n", s, n, v, expect_mdb);
	CHECK(d <= 3);
}

static void test_cnr(void)
{
	struct mock m;
	struct mn88473 dev;
	s32 v = 0;

	/* 期待値は、10 × log10(8 × signal / noise) を倍精度で計算した値 (0.001 dB)。誤差は 3 以内。 */
	check_cnr(6090, 29, 32253);   /* 採取: Linux の 93 MHz (ドライバーの表示 32.25 dB) */
	check_cnr(6780, 54, 30019);   /* 採取: 公式の 369 MHz */
	check_cnr(4096, 4096, 9031);
	check_cnr(1, 1, 9031);
	check_cnr(8, 1, 18062);
	check_cnr(65535, 1, 57196);
	check_cnr(1, 65535, -39134);
	check_cnr(300, 190, 11015);
	check_cnr(40, 194, 2173);
	check_cnr(540, 180, 13802);
	check_cnr(65535, 65535, 9031);
	check_cnr(12345, 678, 21634);
	CHECK(mn88473_cnr_mdb(0, 10) == 0);
	CHECK(mn88473_cnr_mdb(10, 0) == 0);

	setup(&m, &dev);
	make_active(&m, &dev);
	m.regs[1][0xa1] = 0x17; /* 6090 = 0x17ca */
	m.regs[1][0xa2] = 0xca;
	m.regs[1][0xa3] = 0x00;
	m.regs[1][0xa4] = 0x1d; /* 29 */
	CHECK(mn88473_read_cnr(&dev, &v) == 0);
	CHECK(v >= 32250 && v <= 32256);
	/* 公式は 1 バイトずつ読む */
	CHECK(m.calls == 4 && m.log[0].len == 1 && m.log[3].reg == 0xa4);
}

static void test_agc(void)
{
	struct mock m;
	struct mn88473 dev;
	u8 a = 0, b = 0;

	setup(&m, &dev);
	make_active(&m, &dev);
	m.regs[2][0x86] = 0x89;
	m.regs[2][0x87] = 0x40;
	CHECK(mn88473_read_agc(&dev, &a, &b) == 0);
	CHECK(a == 0x89 && b == 0x40);
	CHECK(mn88473_read_agc(&dev, NULL, &b) == -EINVAL);
}

/* 動作中にする前の要求は、転送せずに断る。 */
static void test_requires_active(void)
{
	struct mock m;
	struct mn88473 dev;
	bool locked;
	s32 v;
	u8 a, b;

	setup(&m, &dev);
	CHECK(mn88473_prepare_tune(&dev) == -ENXIO);
	CHECK(mn88473_set_dvbc(&dev, 0) == -ENXIO);
	CHECK(mn88473_read_lock(&dev, &locked) == -ENXIO);
	CHECK(mn88473_read_cnr(&dev, &v) == -ENXIO);
	CHECK(mn88473_read_agc(&dev, &a, &b) == -ENXIO);
	CHECK(m.calls == 0);
}

/* ファームウェアの 1 回の書き込みの既定の長さは、ブリッジの I2C の最大長 (16 バイト) からレジスタ番号の 1 バイトを引いた 15。 */
static void test_default_firmware_chunk(void)
{
	struct mock m;
	struct mn88473 dev;

	CHECK(MN88473_DEFAULT_FW_CHUNK == 15);
	setup(&m, &dev);
	CHECK(dev.fw_chunk == 15);
}


/* 定期処理 1 周期が、公式の採取の操作の順序と値、結果の解釈 (ロック、C/N、AGC、BER の計数) と一致する。 */
static void test_poll_replays_official(void)
{
	unsigned int i;

	for (i = 0; i < sizeof(poll_vecs) / sizeof(poll_vecs[0]); i++) {
		struct mock m;
		struct mn88473 dev;
		struct mn88473_poll r;
		s32 d;

		setup(&m, &dev);
		make_active(&m, &dev);
		memset(&r, 0, sizeof(r));
		m.expect = poll_vecs[i].ops;
		m.expect_count = 21;
		CHECK(mn88473_poll(&dev, &r) == 0);
		CHECK(m.mismatches == 0 && m.pos == 21 && m.calls == 21);
		/* 1 レジスタずつの書き込みと読み出し (一括の書き込みはない) */
		CHECK(m.multi_byte_writes == 0);
		CHECK(r.locked == poll_vecs[i].locked);
		CHECK(r.status83 == poll_vecs[i].status83);
		d = r.cnr_mdb - poll_vecs[i].cnr_mdb;
		CHECK(d >= -3 && d <= 3);
		CHECK(r.agc86 == poll_vecs[i].agc86 && r.agc87 == poll_vecs[i].agc87);
		CHECK(!memcmp(r.ber, poll_vecs[i].ber, sizeof(r.ber)));
	}
	CHECK(MN88473_POLL_PERIOD_MS == 930);
}

/* 0x5b と 0x60 は、読んだ値をそのまま書き戻す (採取では常に同じ値だが、定数を書くのではない)。 */
static void test_poll_writes_back_read_values(void)
{
	struct mock m;
	struct mn88473 dev;
	struct mn88473_poll r;
	unsigned int i, found5b = 0, found60 = 0, found7b = 0;

	setup(&m, &dev);
	make_active(&m, &dev);
	m.regs[0][0x5b] = 0x77;
	m.regs[0][0x60] = 0x11;
	CHECK(mn88473_poll(&dev, &r) == 0);
	for (i = 0; i < m.calls; i++) {
		if (m.log[i].is_read)
			continue;
		if (m.log[i].bank == 0 && m.log[i].reg == 0x5b) {
			CHECK(m.log[i].first == 0x77);
			found5b++;
		}
		if (m.log[i].bank == 0 && m.log[i].reg == 0x60) {
			CHECK(m.log[i].first == 0x11);
			found60++;
		}
		if (m.log[i].bank == 2 && m.log[i].reg == 0x7b) {
			CHECK(m.log[i].first == 0x01);
			found7b++;
		}
	}
	CHECK(found5b == 1 && found60 == 1 && found7b == 1);
}

/* 定期処理のどの操作で失敗しても、そこで中断し、次へ進まない。 */
static void test_poll_failure_aborts(void)
{
	unsigned int k;

	for (k = 0; k < 21; k++) {
		struct mock m;
		struct mn88473 dev;
		struct mn88473_poll r;

		setup(&m, &dev);
		make_active(&m, &dev);
		m.fail_at = (int)k;
		m.fail_ret = -EPIPE;
		CHECK(mn88473_poll(&dev, &r) == -EPIPE);
		CHECK(m.calls == k + 1);
		CHECK(dev.available && dev.active);
	}
}

static void test_poll_disconnect_and_state(void)
{
	struct mock m;
	struct mn88473 dev;
	struct mn88473_poll r;
	unsigned int calls;

	setup(&m, &dev);
	CHECK(mn88473_poll(&dev, &r) == -ENXIO);
	CHECK(mn88473_poll(&dev, NULL) == -EINVAL);
	CHECK(m.calls == 0);
	make_active(&m, &dev);
	m.fail_at = 7;
	m.fail_ret = -ENODEV;
	CHECK(mn88473_poll(&dev, &r) == -ENODEV);
	CHECK(!dev.available && !dev.active);
	calls = m.calls;
	CHECK(mn88473_poll(&dev, &r) == -ENODEV);
	CHECK(m.calls == calls);
}

/* IF レジスタの値は、IF 5.07 MHz とクロック 25 MHz からの計算と一致する。 */
static void test_if_register(void)
{
	const u64 if_hz = 5070000ULL, clk_hz = 25000000ULL;
	u64 v = (if_hz * 0x1000000ULL + clk_hz / 2) / clk_hz;

	CHECK(v == MN88473_IF_REG_VALUE);
	CHECK(MN88473_IF_REG_VALUE == 0x33eab3);
}

int main(void)
{
	test_official_prepare_and_config();
	test_optional_official_writes();
	test_config_failure_aborts();
	test_firmware_cold();
	test_firmware_chunk_size_follows_setting();
	test_firmware_warm();
	test_firmware_missing();
	test_firmware_parity_failure();
	test_firmware_failure_aborts();
	test_disconnect();
	test_lock();
	test_cnr();
	test_agc();
	test_requires_active();
	test_if_register();
	test_poll_replays_official();
	test_poll_writes_back_read_values();
	test_poll_failure_aborts();
	test_poll_disconnect_and_state();
	test_default_firmware_chunk();
	printf("mn88473_test: %d checks, %d failures\n", checks, fails);
	return fails ? 1 : 0;
}
