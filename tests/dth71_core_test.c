/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * DT-H71/U2 (USB 0411:01ff) の地上波側 (SMT_LJ101 hw 0x102、TC90517 系 + MxL13xRF) を扱う
 * 共通層 (driver/common/dth11/dth11_core) の自動試験。
 *
 * 機器 (EVA01 ブリッジ) を模擬して、要求の列と符号化を確認する。確認するのは、機器情報 TLV の解析、
 * 起動、停止、選局、状態の読み出しの制御転送の列、ロックの判定、C/N の換算、転送の失敗を成功として
 * 扱わないこと。起動、停止、選局、状態の期待値は、DT-H71/U2 の実機 (ファームウェア 1.0.18、
 * ハードウェア 0x102、チューナー #0 だけを使う) で dth v2.0.0 が行った制御転送を usbmon で捕捉した列から、
 * ISDB-S 側 (チューナー #1) と DT-H71/U2 の層が行わない操作 (アッテネーター) を除いたもの。
 * 実機の代用ではない。
 *
 * build: gcc -Wall -Wextra -I driver/common/dth11 tests/dth71_core_test.c \
 *            driver/common/dth11/dth11_core.c -lm -o dth71_core_test
 */
#include "dth11_core.h"

#include <math.h>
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

/* DT-H71/U2 の機器情報 TLV 全体 (136 バイト)。シリアル番号は実機のものから置き換えてある */
static const u8 devinfo[136] = {
	0x81, 0x40, 0x85, 0x82, 0x84, 0x43, 0x6f, 0x44, 0x50, 0x83, 0x81, 0x01,
	0x90, 0x81, 0x01, 0x91, 0x82, 0x04, 0x11, 0x92, 0x82, 0x01, 0xff, 0x93,
	0x81, 0x01, 0x99, 0x89, 0x44, 0x54, 0x2d, 0x48, 0x37, 0x31, 0x2f, 0x55,
	0x32, 0x9c, 0x8c, 0x42, 0x75, 0x66, 0x66, 0x61, 0x6c, 0x6f, 0x20, 0x49,
	0x6e, 0x63, 0x2e, 0x9d, 0x83, 0x68, 0x37, 0x30, 0xd0, 0x89, 0x53, 0x4d,
	0x54, 0x5f, 0x4c, 0x4a, 0x31, 0x30, 0x31, 0xd1, 0x81, 0x00, 0xd2, 0x81,
	0x03, 0xd3, 0x84, 0x00, 0x18, 0x20, 0x20, 0xd4, 0x84, 0x00, 0x10, 0x00,
	0x00, 0xd5, 0x84, 0x00, 0x08, 0x00, 0x00, 0xd6, 0x81, 0x18, 0xd7, 0x81,
	0x60, 0xd8, 0x81, 0x00, 0xd9, 0x81, 0x10, 0xda, 0x82, 0x80, 0x00, 0xe0,
	0x82, 0x01, 0x02, 0xe5, 0x81, 0x01, 0x94, 0x94, 0x30, 0x34, 0x31, 0x31,
	0x30, 0x31, 0x46, 0x46, 0x2d, 0x30, 0x30, 0x30, 0x30, 0x30, 0x30, 0x4e,
	0x30, 0x30, 0x30, 0x30,
};

struct golden {
	int in; /* 1: IN、0: OUT */
	u16 value, index, len;
	const char *hex; /* OUT のデータ (16 進) */
};

static const struct golden golden_start[] = {
	{ 0, 0x0000, 0x1004, 12, "000000000000180000001800" }, /* 捕捉 8 */
	{ 0, 0x0000, 0x1006, 12, "000000000000180000000000" }, /* 捕捉 9 */
	{ 0, 0x0000, 0x1006, 12, "000000000000100000001000" }, /* 捕捉 10 */
	{ 0, 0x0000, 0x1006, 12, "000000000000080000000800" }, /* 捕捉 11 */
	{ 0, 0x2b00, 0x0000, 150, "000200300100000200300200000200300300000200300402000200300500000200300680000200300700000200300800000200300c00000200300f3400020030112700020030120c000200301333000200301420000200301540000200301600000200301770000200301831000200301913000200301a31000200301b13000200301c28000200301d88000200301ea2000200301f08" }, /* 捕捉 12 */
	{ 0, 0x2b00, 0x0000, 168, "0002003020000002003021ff00020030228000020030234c00020030244c00020030250000020030260000020030270c00020030286000020030296b000200302a40000200302b40000200302c5a000200302d05000200302eff000200302f0000020030302000020030310d00020030322100020030340f0002003038000002003039aa000200303a2d000200303b21000200303c3f000200303d10000200303e08000200303f0c" }, /* 捕捉 13 */
	{ 0, 0x2b00, 0x0000, 138, "00020030400c00020030410000020030420000020030434f0002003044ff0002003046200002003047000002003048900002003049e6000200304a02000200304b80000200304c00000200304f050002003050000002003051680002003052200002003054570002003055f1000200305620000200305770000200305c50000200305d00000200305f80" }, /* 捕捉 14 */
	{ 0, 0x2b00, 0x0000, 90, "000200307038000200307100000200307200000200307500000200307600000200307701000200307c00000200307dd200020030ba0000020030bb0000020030bc0000020030c70000020030e4f400020030ec0000020030ef01" }, /* 捕捉 15 */
	{ 0, 0x2d18, 0x0075, 1, "02" }, /* 捕捉 16 */
	{ 0, 0x2c18, 0x0030, 3, "fec0ff" }, /* 捕捉 17 */
	{ 0, 0x2c18, 0x0030, 38, "fec0003f020003980400050906102e15301045584819520353446a4b760078187a1785060101" }, /* 捕捉 18 */
	{ 0, 0x2c18, 0x0030, 6, "fec001000f00" }, /* 捕捉 19 */
	{ 0, 0x2b00, 0x0000, 12, "000200301eaa000200301fa8" }, /* 捕捉 20 */
	{ 1, 0x2d18, 0x001c, 1, "" }, /* 捕捉 21 */
	{ 0, 0x2b00, 0x0000, 12, "000200301ca8000200300390" }, /* 捕捉 22 */
	{ 0, 0x0000, 0x0010, 0, "" }, /* 捕捉 43 */
	{ 0, 0x2d18, 0x0003, 1, "00" }, /* 捕捉 44 */
	{ 1, 0x2d18, 0x001c, 1, "" }, /* 捕捉 45 */
	{ 0, 0x2d18, 0x001c, 1, "28" }, /* 捕捉 46 */
	{ 0, 0x2c18, 0x0030, 4, "fec00101" }, /* 捕捉 47 */
};

static const struct golden golden_stop[] = {
	{ 0, 0x2c18, 0x0030, 6, "fec001000f00" }, /* 捕捉 19 */
	{ 0, 0x2b00, 0x0000, 12, "000200301eaa000200301fa8" }, /* 捕捉 20 */
	{ 1, 0x2d18, 0x001c, 1, "" }, /* 捕捉 21 */
	{ 0, 0x2b00, 0x0000, 12, "000200301ca8000200300390" }, /* 捕捉 22 */
};

static const struct golden golden_tune[] = {
	{ 0, 0x2b00, 0x0000, 12, "000200301eaa000200301fa8" }, /* 捕捉 51 */
	{ 1, 0x2d18, 0x0023, 1, "" }, /* 捕捉 52 */
	{ 0, 0x2b00, 0x0000, 12, "00020030250000020030234d" }, /* 捕捉 53 */
	{ 0, 0x2c18, 0x0030, 22, "fec00f000c150d490e8b1f87201f2187221f80410f01" }, /* 捕捉 54 */
	{ 0, 0x2c18, 0x0030, 4, "fec0fbd8" }, /* 捕捉 55 */
	{ 0, 0x2c18, 0x0030, 2, "fec1" }, /* 捕捉 56 */
	{ 1, 0x2c18, 0x0033, 1, "" }, /* 捕捉 57 */
	{ 0, 0x2c18, 0x0030, 4, "fec0fbd8" }, /* 捕捉 58 */
	{ 0, 0x2c18, 0x0030, 2, "fec1" }, /* 捕捉 59 */
	{ 1, 0x2c18, 0x0033, 1, "" }, /* 捕捉 60 */
	{ 0, 0x2d18, 0x0001, 1, "40" }, /* 捕捉 61 */
	{ 1, 0x2d18, 0x0023, 1, "" }, /* 捕捉 62 */
	{ 0, 0x2d18, 0x0023, 1, "4c" }, /* 捕捉 63 */
	{ 0, 0x2b00, 0x0000, 12, "000200301ea2000200301f08" }, /* 捕捉 64 */
};

static const struct golden golden_signal[] = {
	{ 1, 0x2d18, 0x00b0, 1, "" }, /* 捕捉 65 */
	{ 1, 0x2d18, 0x0080, 1, "" }, /* 捕捉 66 */
	{ 1, 0x2d18, 0x008b, 3, "" }, /* 捕捉 68 */
	{ 0, 0x2c18, 0x0030, 4, "fec0fbcc" }, /* 捕捉 69 */
	{ 0, 0x2c18, 0x0030, 2, "fec1" }, /* 捕捉 70 */
	{ 1, 0x2c18, 0x0033, 1, "" }, /* 捕捉 71 */
	{ 0, 0x2c18, 0x0030, 4, "fec0fbba" }, /* 捕捉 72 */
	{ 0, 0x2c18, 0x0030, 2, "fec1" }, /* 捕捉 73 */
	{ 1, 0x2c18, 0x0033, 1, "" }, /* 捕捉 74 */
};

#define EV_MAX 4096

struct ev {
	u8 type, req;
	u16 value, index, len;
	u8 data[0x1000];
};

struct mock {
	struct ev *ev;
	int n;
	/* この番号 (0 起点) から fail_n 件の転送を失敗させる。fail_at が負なら失敗させない */
	int fail_at;
	int fail_n;
	int fail_errno;
	u8 regs[256]; /* 復調器 (0x18) のレジスタ。バッチと直接の書き込みで更新し、読み出しで返す */
	u8 tuner_reg[256];
	u8 tuner_sel;
};

static int m_control(void *priv, u8 type, u8 req, u16 value, u16 index, void *buf, u16 len)
{
	struct mock *m = priv;
	struct ev *e;
	int idx = m->n;
	u16 k;

	if (m->n >= EV_MAX)
		return -ENOMEM;
	e = &m->ev[m->n++];
	e->type = type;
	e->req = req;
	e->value = value;
	e->index = index;
	e->len = len;
	if (!(type & 0x80) && len <= sizeof(e->data) && len)
		memcpy(e->data, buf, len);
	if (m->fail_at >= 0 && idx >= m->fail_at && idx < m->fail_at + m->fail_n)
		return -m->fail_errno;
	if (type & 0x80) {
		memset(buf, 0, len);
		if (value == 0 && index == 0xc0de) {
			size_t n = len < sizeof(devinfo) ? len : sizeof(devinfo);

			memcpy(buf, devinfo, n);
			return (int)n;
		}
		if ((value & 0xff00) == 0x2d00) {
			for (k = 0; k < len; k++)
				((u8 *)buf)[k] = m->regs[(index + k) & 0xff];
		}
		if ((value & 0xff00) == 0x2c00 && index == 0x33 && len == 1)
			*(u8 *)buf = m->tuner_reg[m->tuner_sel];
		return len;
	}
	if (value == 0x2b00) {
		/* バッチ: 1 件は {0, 2, 0, addr << 1, reg, val} */
		const u8 *p = buf;

		for (k = 0; k + 6 <= len; k += 6)
			if (p[k + 3] == (0x18 << 1))
				m->regs[p[k + 4]] = p[k + 5];
	} else if (value == 0x2d18 && len == 1) {
		m->regs[index & 0xff] = *(const u8 *)buf;
	} else if (value == 0x2c18 && index == 0x30 && len == 4 && ((const u8 *)buf)[0] == 0xfe &&
		   ((const u8 *)buf)[2] == 0xfb) {
		/* 中継経由のチューナーへの {FB, reg} は、続く 1 バイトの読み出しで返すレジスタの選択 */
		m->tuner_sel = ((const u8 *)buf)[3];
	}
	return len;
}

static void m_sleep(void *priv, unsigned int ms)
{
	(void)priv;
	(void)ms;
}

static u64 m_now(void *priv)
{
	(void)priv;
	return 0;
}

static const struct dth11_ops ops = { .control = m_control, .msleep = m_sleep, .now_ms = m_now, .log = NULL };

static void mock_init(struct mock *m)
{
	memset(m, 0, sizeof(*m));
	m->ev = calloc(EV_MAX, sizeof(struct ev));
	m->fail_at = -1;
	m->fail_n = EV_MAX;
	m->fail_errno = EIO;
	/* 実機の読み出し値 */
	m->tuner_reg[0xd8] = 0x0f;
	m->tuner_reg[0xcc] = 0x55;
	m->tuner_reg[0xba] = 0x03;
}

static void mock_free(struct mock *m)
{
	free(m->ev);
}

static struct dth11_info info_ok(void)
{
	struct dth11_info info;

	CHECK(dth11_parse_info(devinfo, sizeof(devinfo), &info) == 0);
	return info;
}

static int hex_value(char c)
{
	return c >= '0' && c <= '9' ? c - '0' : c - 'a' + 10;
}

/* 模擬機材が受けた転送のうち、from 番目から n 件が、捕捉した列と同じことを確認する */
static void expect_golden(const char *what, const struct mock *m, int from, const struct golden *g, int n)
{
	int i;

	checks++;
	if (m->n < from + n) {
		fails++;
		printf("FAIL %s: %d 件の転送があるはずが %d 件\n", what, n, m->n - from);
		return;
	}
	for (i = 0; i < n; i++) {
		const struct ev *e = &m->ev[from + i];
		size_t k, hl = g[i].hex ? strlen(g[i].hex) : 0;
		int ok = e->value == g[i].value && e->index == g[i].index && e->len == g[i].len &&
			 ((e->type & 0x80) != 0) == (g[i].in != 0) && e->req == (g[i].in ? 0x01 : 0x02);

		if (ok && !g[i].in) {
			ok = hl == (size_t)g[i].len * 2;
			for (k = 0; ok && k < g[i].len; k++)
				ok = e->data[k] == (u8)((hex_value(g[i].hex[2 * k]) << 4) | hex_value(g[i].hex[2 * k + 1]));
		}
		if (!ok) {
			fails++;
			printf("FAIL %s: %d 件目 (value %04x index %04x len %u) が捕捉と一致しない\n", what, i + 1,
			       e->value, e->index, e->len);
			return;
		}
	}
}

#define NG(a) ((int)(sizeof(a) / sizeof((a)[0])))

static void test_parse_info(void)
{
	struct dth11_info info;
	u8 bad[sizeof(devinfo)];

	CHECK(dth11_parse_info(devinfo, sizeof(devinfo), &info) == 0);
	CHECK(info.kit == DTH11_KIT_LJ101);
	CHECK(!strcmp(info.model_name, "DT-H71/U2"));
	CHECK(!strcmp(info.maker, "Buffalo Inc."));
	CHECK(!strcmp(info.serial, "041101FF-000000N0000"));
	CHECK(!strcmp(info.kit_name, "SMT_LJ101"));
	CHECK(info.id == 0 && info.flags == 3 && info.stream_param == 0);
	CHECK(info.demod_addr == 0x18 && info.tuner_addr == 0x60);
	CHECK(info.gpio_mask_a == 0x100000 && info.gpio_mask_b == 0x080000 && info.gpio_mask_c == 0);
	CHECK(info.hw_version == 0x102 && !(info.present & DTH11_PRESENT_IF));

	/* ISDB-S 側 (hw 0x402) の機器情報は、この層で扱わない */
	memcpy(bad, devinfo, sizeof(bad));
	CHECK(bad[0x6d] == 0x01 && bad[0x6e] == 0x02);
	bad[0x6d] = 0x04;
	CHECK(dth11_parse_info(bad, sizeof(bad), &info) == -ENODEV);

	/* 復調器のアドレスが 0x18 でない (設定ブロックは 0x18 固定) */
	memcpy(bad, devinfo, sizeof(bad));
	CHECK(bad[0x5b] == 0xd6 && bad[0x5d] == 0x18);
	bad[0x5d] = 0x19;
	CHECK(dth11_parse_info(bad, sizeof(bad), &info) == -ENOTSUP);

	/* チューナーを直接つなぐ構成 (フラグのビット 3) は未対応 */
	memcpy(bad, devinfo, sizeof(bad));
	CHECK(bad[0x46] == 0xd2 && bad[0x48] == 0x03);
	bad[0x48] = 0x0b;
	CHECK(dth11_parse_info(bad, sizeof(bad), &info) == -ENOTSUP);

	/* 別のキット名 */
	memcpy(bad, devinfo, sizeof(bad));
	CHECK(bad[0x3a] == 'S' && bad[0x3b] == 'M');
	bad[0x3a] = 'X';
	CHECK(dth11_parse_info(bad, sizeof(bad), &info) == -ENODEV);
}

static void test_read_info_over_bridge(void)
{
	struct mock m;
	struct dth11_bridge br;
	struct dth11_info info;

	mock_init(&m);
	dth11_bridge_init(&br, &ops, &m);
	CHECK(dth11_read_info(&br, &info) == 0 && info.kit == DTH11_KIT_LJ101);
	CHECK(m.n == 1 && m.ev[0].type == 0xc0 && m.ev[0].req == 0x01 && m.ev[0].value == 0 && m.ev[0].index == 0xc0de);
	mock_free(&m);
}

static void test_start_matches_capture(void)
{
	struct mock m;
	struct dth11_bridge br;
	struct dth11_info info = info_ok();

	mock_init(&m);
	dth11_bridge_init(&br, &ops, &m);
	CHECK(dth11_start(&br, &info) == 0);
	expect_golden("start", &m, 0, golden_start, NG(golden_start));
	CHECK(m.n == NG(golden_start));
	mock_free(&m);
}

static void test_stop_matches_capture(void)
{
	struct mock m;
	struct dth11_bridge br;
	struct dth11_info info = info_ok();

	mock_init(&m);
	dth11_bridge_init(&br, &ops, &m);
	m.regs[0x1c] = 0x28;
	CHECK(dth11_stop(&br, &info) == 0);
	expect_golden("stop", &m, 0, golden_stop, NG(golden_stop));
	CHECK(m.n == NG(golden_stop));
	mock_free(&m);
}

static void test_tune_matches_capture(void)
{
	struct mock m;
	struct dth11_bridge br;
	struct dth11_info info = info_ok();
	int from;

	mock_init(&m);
	dth11_bridge_init(&br, &ops, &m);
	CHECK(dth11_start(&br, &info) == 0);
	from = m.n;
	/* 13 から 62 の UHF。27ch の中心周波数は 557.142857 MHz */
	CHECK(dth11_uhf_freq_hz(27) == 557142857u);
	CHECK(dth11_tune(&br, &info, dth11_uhf_freq_hz(27)) == 0);
	expect_golden("tune", &m, from, golden_tune, NG(golden_tune));
	CHECK(m.n - from == NG(golden_tune));
	mock_free(&m);
}

static void test_signal_matches_capture(void)
{
	struct mock m;
	struct dth11_bridge br;
	struct dth11_info info = info_ok();
	struct dth11_signal sig;
	int from;

	mock_init(&m);
	dth11_bridge_init(&br, &ops, &m);
	CHECK(dth11_start(&br, &info) == 0);
	CHECK(dth11_tune(&br, &info, dth11_uhf_freq_hz(27)) == 0);
	from = m.n;
	m.regs[0xb0] = 0x00;
	m.regs[0x80] = 0x6f;
	CHECK(dth11_read_signal(&br, &info, &sig) == 0);
	expect_golden("signal", &m, from, golden_signal, NG(golden_signal));
	CHECK(m.n - from == NG(golden_signal));
	/* 未ロック (同期状態 0、エラーフラグあり) でも C/N と強度は読む。C/N の測定は常に有効 */
	CHECK(!sig.locked && sig.sync_state == 0 && sig.valid_cnr && sig.cnr_raw == 0);
	/* 強度は MxL の式: 1000 * (113 - ba - cc) = 1000 * (113 - 3 - 0x55) */
	CHECK(sig.strength == 1000 * (113 - 3 - 0x55));
	mock_free(&m);
}

static void test_lock_decision(void)
{
	struct mock m;
	struct dth11_bridge br;
	struct dth11_info info = info_ok();
	bool locked;
	struct dth11_signal sig;
	const struct {
		u8 b0, r80;
		bool expect;
	} cases[] = {
		{ 0x07, 0x00, false }, /* 同期状態が 8 未満 */
		{ 0x08, 0x00, true },  /* 8 以上でエラーフラグなし */
		{ 0x09, 0x00, true },
		{ 0x0f, 0x00, true },
		{ 0xa9, 0x00, true }, /* 上位 4 ビットは見ない */
		{ 0x09, 0x08, false }, /* エラーフラグ 0x08 が立つ間は未ロック */
		{ 0x09, 0x20, false }, /* 0x20 も同様 */
		{ 0x09, 0x28, false },
		{ 0x09, 0xd7, true }, /* 0x28 以外のビットは見ない */
	};
	size_t i;

	mock_init(&m);
	dth11_bridge_init(&br, &ops, &m);
	for (i = 0; i < sizeof(cases) / sizeof(cases[0]); i++) {
		m.regs[0xb0] = cases[i].b0;
		m.regs[0x80] = cases[i].r80;
		CHECK(dth11_read_locked(&br, &info, &locked) == 0 && locked == cases[i].expect);
		CHECK(dth11_read_signal(&br, &info, &sig) == 0 && sig.locked == cases[i].expect);
	}
	/* 同期状態が 8 未満のとき、エラーフラグは読まない (1 回の読み出しで済む) */
	m.n = 0;
	m.regs[0xb0] = 0x03;
	CHECK(dth11_read_locked(&br, &info, &locked) == 0 && !locked && m.n == 1);
	mock_free(&m);
}

static double cnr_reference(u32 raw)
{
	double x = log10(5505024.0 / (double)raw);
	double v = 240.0 * pow(x, 4) - 1600.0 * pow(x, 3) + 3900.0 * pow(x, 2) + 5491.0 * x + 3097.5;

	return v > 35000.0 ? 35000.0 : v;
}

static void test_cnr(void)
{
	static const struct {
		u32 raw;
		int expect;
	} ref[] = { { 10000, 28044 }, { 40000, 22049 }, { 100000, 18237 }, { 5505024, 3097 } };
	size_t i;
	int last;
	u32 raw;

	for (i = 0; i < sizeof(ref) / sizeof(ref[0]); i++) {
		int got = dth11_cnr_mdb_lj101_from_raw(ref[i].raw);

		CHECK(abs(got - ref[i].expect) <= 3);
	}
	CHECK(dth11_cnr_mdb_lj101_from_raw(0) == 0);
	/* 上限は 35 dB。式が 35 dB を超える境界は 2600 と 2601 の間 */
	CHECK(dth11_cnr_mdb_lj101_from_raw(1) == 35000);
	CHECK(dth11_cnr_mdb_lj101_from_raw(1000) == 35000);
	CHECK(dth11_cnr_mdb_lj101_from_raw(2600) == 35000);
	CHECK(abs(dth11_cnr_mdb_lj101_from_raw(2601) - 34998) <= 3);
	/* 24 ビットの最大でも 1.5 dB 前後で、負にならない */
	CHECK(abs(dth11_cnr_mdb_lj101_from_raw(0xffffff) - 1548) <= 5);
	/* 浮動小数点の式との差は 3 mdB 以内で、生値が大きいほど値は下がる */
	last = 35000;
	for (raw = 1; raw <= 0xffffff; raw += 4099) {
		int got = dth11_cnr_mdb_lj101_from_raw(raw);

		CHECK(got <= last && got > 0);
		CHECK(fabs((double)got - cnr_reference(raw)) <= 3.0);
		last = got;
	}
}

static void test_signal_cnr_from_registers(void)
{
	struct mock m;
	struct dth11_bridge br;
	struct dth11_info info = info_ok();
	struct dth11_signal sig;

	mock_init(&m);
	dth11_bridge_init(&br, &ops, &m);
	/* 実機のロック時の値: 0xB0 = 0x09、0x80 = 0x00、C/N の生値 0x0000_E8 付近 */
	m.regs[0xb0] = 0x09;
	m.regs[0x80] = 0x00;
	m.regs[0x8b] = 0x00;
	m.regs[0x8c] = 0x01;
	m.regs[0x8d] = 0x2c;
	CHECK(dth11_read_signal(&br, &info, &sig) == 0);
	CHECK(sig.locked && sig.sync_state == 9 && sig.valid_cnr && sig.cnr_raw == 0x12c);
	CHECK(sig.cnr_tenth_db == (dth11_cnr_mdb_lj101_from_raw(0x12c) + 50) / 100);
	mock_free(&m);
}

static void test_failures_propagate(void)
{
	struct mock m;
	struct dth11_bridge br;
	struct dth11_info info = info_ok();
	int total, i;

	/* 起動の途中で n 番目の転送を失敗させ、成功として扱わないこと */
	mock_init(&m);
	dth11_bridge_init(&br, &ops, &m);
	CHECK(dth11_start(&br, &info) == 0);
	total = m.n;
	mock_free(&m);
	for (i = 0; i < total; i++) {
		mock_init(&m);
		dth11_bridge_init(&br, &ops, &m);
		m.fail_at = i;
		CHECK(dth11_start(&br, &info) == -EIO);
		mock_free(&m);
	}
	/* 選局も同様。チューナーの 0xD8 の読み出し 2 回だけは、純正と同じく失敗を選局の失敗にしない */
	mock_init(&m);
	dth11_bridge_init(&br, &ops, &m);
	CHECK(dth11_start(&br, &info) == 0);
	total = m.n;
	CHECK(dth11_tune(&br, &info, dth11_uhf_freq_hz(27)) == 0);
	total = m.n - total;
	mock_free(&m);
	for (i = 0; i < total; i++) {
		int base, ret;

		mock_init(&m);
		dth11_bridge_init(&br, &ops, &m);
		CHECK(dth11_start(&br, &info) == 0);
		base = m.n;
		/* 1 件だけ失敗させる */
		m.fail_at = base + i;
		m.fail_n = 1;
		ret = dth11_tune(&br, &info, dth11_uhf_freq_hz(27));
		/* 捕捉した選局の 5 件目から 10 件目 (チューナーの 0xD8 の読み出し) だけが成功する */
		CHECK(ret == ((i >= 4 && i <= 9) ? 0 : -EIO));
		mock_free(&m);
	}
}

/* ストリーム制御 (wValue 0xCBDA、wIndex 2) の 16 バイトの内容と、一致の判定 */
static bool is_stream_ctrl(const struct ev *e, u8 byte0, bool enable)
{
	static const u8 on_tail[] = { 0x01, 0x01, 0xbc };
	static const u8 off_tail[] = { 0x00, 0x00, 0xbc };
	u16 k;

	if (e->type != 0x40 || e->req != 0x02 || e->value != 0xcbda || e->index != 2 || e->len != 16)
		return false;
	if (e->data[0] != byte0 || memcmp(e->data + 1, enable ? on_tail : off_tail, 3))
		return false;
	for (k = 4; k < 16; k++)
		if (e->data[k])
			return false;
	return true;
}

static void test_raw_start_sequence(void)
{
	struct mock m;
	struct dth11_bridge br;
	struct dth11_info info = info_ok();

	/* 有効化 (byte0 = 0) → 無効化 → raw の有効化 (byte0 = 1) の 3 件が、この順で出る */
	mock_init(&m);
	dth11_bridge_init(&br, &ops, &m);
	CHECK(dth11_kit_supports_raw(info.kit));
	CHECK(dth11_stream_enable_raw(&br, &info) == 0);
	CHECK(m.n == 3);
	CHECK(is_stream_ctrl(&m.ev[0], 0, true));
	CHECK(is_stream_ctrl(&m.ev[1], 0, false));
	CHECK(is_stream_ctrl(&m.ev[2], 1, true));
	mock_free(&m);

	/* 続けて開始し直しても、毎回同じ 3 件 (現在の状態を読めないため、無条件に挟む) */
	mock_init(&m);
	dth11_bridge_init(&br, &ops, &m);
	CHECK(dth11_stream_enable_raw(&br, &info) == 0);
	CHECK(dth11_stream_enable_raw(&br, &info) == 0);
	CHECK(m.n == 6);
	CHECK(is_stream_ctrl(&m.ev[3], 0, true) && is_stream_ctrl(&m.ev[4], 0, false) && is_stream_ctrl(&m.ev[5], 1, true));
	mock_free(&m);

	/* 既存の device モードの有効化は、byte0 = 0 の 1 件だけ */
	mock_init(&m);
	dth11_bridge_init(&br, &ops, &m);
	CHECK(dth11_stream_enable(&br, &info, DTH11_STREAM_DEVICE) == 0);
	CHECK(m.n == 1 && is_stream_ctrl(&m.ev[0], 0, true));
	mock_free(&m);
}

static void test_raw_start_rejections(void)
{
	struct mock m;
	struct dth11_bridge br;
	struct dth11_info info = info_ok();
	struct dth11_info pn2031 = info_ok();

	/* raw は、無効化を挟む手順を通らない経路では送れない */
	mock_init(&m);
	dth11_bridge_init(&br, &ops, &m);
	CHECK(dth11_stream_enable(&br, &info, DTH11_STREAM_RAW) == -EINVAL);
	CHECK(m.n == 0);
	mock_free(&m);

	/* raw を拒否する DT-H11/U2 (PN2031) では、転送を 1 件も送らずに失敗する */
	pn2031.kit = DTH11_KIT_PN2031;
	CHECK(!dth11_kit_supports_raw(DTH11_KIT_PN2031));
	mock_init(&m);
	dth11_bridge_init(&br, &ops, &m);
	CHECK(dth11_stream_enable_raw(&br, &pn2031) == -ENOTSUP);
	CHECK(m.n == 0);
	mock_free(&m);
}

static void test_raw_start_failures(void)
{
	static const int errnos[] = { EIO, ETIMEDOUT, ENODEV };
	struct mock m;
	struct dth11_bridge br;
	struct dth11_info info = info_ok();
	int i, k;

	/* i 番目の転送が失敗したら、そのエラーを返し、後続の転送を送らない (無応答の機器へ続けない) */
	for (k = 0; k < (int)(sizeof(errnos) / sizeof(errnos[0])); k++)
		for (i = 0; i < 3; i++) {
			mock_init(&m);
			dth11_bridge_init(&br, &ops, &m);
			m.fail_at = i;
			m.fail_n = 1;
			m.fail_errno = errnos[k];
			CHECK(dth11_stream_enable_raw(&br, &info) == -errnos[k]);
			CHECK(m.n == i + 1);
			mock_free(&m);
		}
}

int main(void)
{
	test_parse_info();
	test_read_info_over_bridge();
	test_start_matches_capture();
	test_stop_matches_capture();
	test_tune_matches_capture();
	test_signal_matches_capture();
	test_lock_decision();
	test_cnr();
	test_signal_cnr_from_registers();
	test_failures_propagate();
	test_raw_start_sequence();
	test_raw_start_rejections();
	test_raw_start_failures();
	printf("%d checks, %d failures\n", checks, fails);
	return fails ? 1 : 0;
}
