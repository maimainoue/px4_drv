/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Astrometa T2hybrid のブリッジ共通層 (driver/common/bridge/cx23102.c) の自動試験。
 *
 * 公式 Windows ドライバーの USB 通信の採取から取り出した、選局 1 回分の電源と GPIO の要求列を
 * 模擬機材へ与え、この層が同じ順序、同じ値で転送することを確認する。確認するのは、要求の符号化、
 * 冷えた状態と 2 回目以降の手順、途中で失敗したときに次の転送へ進まないこと、切断後の状態の破棄、
 * 短い転送や不正な引数を成功として扱わないこと、操作全体の期限。
 * 実機の代用ではない。実機で確認した範囲は docs/20261129_t2hybrid_design.md を参照。
 *
 * 期待列は、採取 (usbmon) から次の方針で取り出して、定数として写した。採取ファイルは含めない。
 *   - 含める: GPIO の書き込み、PWR_CTL_EN の書き込み、I2C マスター 0 の全要求、
 *             準備の途中に挟まる復調器 0x1c への書き込み 1 回。
 *   - 含めない: PWR_CTL_EN の読み出し (公式の読み取り・修正・書き込みの読み出しで、書く値は定数)、
 *               REG 0x18 の定期的な操作 (約 0.1 秒周期、役割は未確認)、復調器とチューナーのその他の要求。
 *   - 出どころ: official_warm は 369 MHz の 2 回目の選局、official_cold は 93 MHz のスキャン開始時の選局。
 *
 * build: cc -Wall -Wextra -I driver/common/bridge tests/cx23102_test.c \
 *            driver/common/bridge/cx23102.c -o cx23102_test
 */
#include "cx23102.h"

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

struct xfer {
	u8 request_type, request;
	u16 value, index, len;
	u8 data[16];
};

static const struct xfer official_warm[] = {
	{ 0x40, 0x08, 0x0000, 0x000a, 4, { 0x0a, 0x00, 0x00, 0x00 } },
	{ 0x40, 0x0c, 0x000f, 0x0074, 4, { 0x5f, 0x01, 0x00, 0x00 } },
	{ 0x40, 0x0c, 0x000f, 0x0074, 4, { 0x5f, 0x01, 0x00, 0x00 } },
	{ 0x40, 0x0c, 0x000f, 0x0074, 4, { 0x5f, 0x01, 0x00, 0x00 } },
	{ 0x40, 0x00, 0x6019, 0x0023, 1, { 0x70 } },
	{ 0x40, 0x00, 0x6019, 0x0043, 1, { 0x70 } },
	{ 0x40, 0x00, 0x6019, 0x0063, 1, { 0x70 } },
	{ 0xc0, 0x04, 0x6019, 0x0008, 1, { 0x1f } },
	{ 0x40, 0x00, 0x6019, 0x0008, 1, { 0x1f } },
	{ 0xc0, 0x04, 0x9815, 0x000f, 1, { 0x3e } },
	{ 0x40, 0x00, 0x9815, 0x000f, 1, { 0xfe } },
	{ 0x40, 0x08, 0x0000, 0x000a, 4, { 0x0a, 0x00, 0x00, 0x00 } },
	{ 0x40, 0x0c, 0x000f, 0x0074, 4, { 0x5e, 0x01, 0x00, 0x00 } },
	{ 0x40, 0x01, 0x3811, 0x0000, 2, { 0x05, 0x00 } },
	{ 0x40, 0x0c, 0x000f, 0x0074, 4, { 0x5f, 0x01, 0x00, 0x00 } },
	{ 0x40, 0x08, 0x0000, 0x000a, 4, { 0x0a, 0x00, 0x00, 0x00 } },
};

static const struct xfer official_cold[] = {
	{ 0x40, 0x08, 0x0000, 0x000a, 4, { 0x08, 0x00, 0x00, 0x00 } },
	{ 0x40, 0x0c, 0x000f, 0x0074, 4, { 0x6d, 0x01, 0x00, 0x00 } },
	{ 0x40, 0x0c, 0x000f, 0x0074, 4, { 0x5d, 0x01, 0x00, 0x00 } },
	{ 0x40, 0x0c, 0x000f, 0x0074, 4, { 0x5f, 0x01, 0x00, 0x00 } },
	{ 0x40, 0x0c, 0x000f, 0x0074, 4, { 0x5f, 0x01, 0x00, 0x00 } },
	{ 0x40, 0x00, 0x6019, 0x0023, 1, { 0x70 } },
	{ 0x40, 0x00, 0x6019, 0x0043, 1, { 0x70 } },
	{ 0x40, 0x00, 0x6019, 0x0063, 1, { 0x70 } },
	{ 0xc0, 0x04, 0x6019, 0x0008, 1, { 0x18 } },
	{ 0x40, 0x00, 0x6019, 0x0008, 1, { 0x1f } },
	{ 0xc0, 0x04, 0x9815, 0x000f, 1, { 0x00 } },
	{ 0x40, 0x00, 0x9815, 0x000f, 1, { 0xfe } },
	{ 0x40, 0x08, 0x0000, 0x000a, 4, { 0x0a, 0x00, 0x00, 0x00 } },
	{ 0x40, 0x0c, 0x000f, 0x0074, 4, { 0x5e, 0x01, 0x00, 0x00 } },
	{ 0x40, 0x01, 0x3811, 0x0000, 2, { 0x05, 0x00 } },
	{ 0x40, 0x0c, 0x000f, 0x0074, 4, { 0x5f, 0x01, 0x00, 0x00 } },
	{ 0x40, 0x08, 0x0000, 0x000a, 4, { 0x0a, 0x00, 0x00, 0x00 } },
};

#define WARM_COUNT (sizeof(official_warm) / sizeof(official_warm[0]))
#define COLD_COUNT (sizeof(official_cold) / sizeof(official_cold[0]))
/* 期待列のうち、cx23102_digital_prepare が発行する転送の数。残りは、呼び出し側の復調器への書き込みと、
 * チューナーのポートへの切り替え。 */
#define WARM_PREPARE_COUNT 13
#define COLD_PREPARE_COUNT 14
#define LOG_MAX 64

struct mock {
	const struct xfer *expect;
	unsigned int expect_count;
	/* 受けた要求の記録 */
	struct xfer log[LOG_MAX];
	unsigned int calls;
	unsigned int mismatches;
	/* calls が fail_at (0 起点) に達した転送で、fail_ret を返す。-1 は注入しない。 */
	int fail_at;
	int fail_ret;
	/* true のとき、転送長を 1 バイト短く返す。 */
	bool short_transfer;
	/* IN 転送の応答 (期待列を使わないとき) */
	u8 reply[16];
	u32 last_timeout_ms;
	u64 now;
	/* 転送のたびに now へ加える値 */
	u64 now_step;
	unsigned int now_calls;
};

static int mock_control(void *priv, u8 request_type, u8 request, u16 value, u16 index, void *buf,
			u16 len, u32 timeout_ms)
{
	struct mock *m = priv;
	unsigned int n = m->calls++;
	struct xfer *x = n < LOG_MAX ? &m->log[n] : NULL;

	m->last_timeout_ms = timeout_ms;
	m->now += m->now_step;
	if (x) {
		memset(x, 0, sizeof(*x));
		x->request_type = request_type;
		x->request = request;
		x->value = value;
		x->index = index;
		x->len = len;
		if (!(request_type & 0x80) && len <= sizeof(x->data))
			memcpy(x->data, buf, len);
	}
	if (m->fail_at >= 0 && n == (unsigned int)m->fail_at)
		return m->fail_ret;
	if (m->expect) {
		const struct xfer *e = n < m->expect_count ? &m->expect[n] : NULL;

		if (!e || e->request_type != request_type || e->request != request ||
		    e->value != value || e->index != index || e->len != len ||
		    (!(request_type & 0x80) && memcmp(e->data, buf, len))) {
			m->mismatches++;
			return -EPROTO;
		}
		if (request_type & 0x80)
			memcpy(buf, e->data, len);
	} else if (request_type & 0x80) {
		memcpy(buf, m->reply, len);
	}
	return m->short_transfer ? (int)len - 1 : (int)len;
}

static u64 mock_now_ms(void *priv)
{
	struct mock *m = priv;

	m->now_calls++;
	return m->now;
}

static const struct cx23102_ops ops_with_clock = { mock_control, mock_now_ms, NULL };
static const struct cx23102_ops ops_no_clock = { mock_control, NULL, NULL };

static void setup(struct mock *m, struct cx23102 *dev, const struct cx23102_ops *ops)
{
	memset(m, 0, sizeof(*m));
	m->fail_at = -1;
	cx23102_init(dev, ops, m, 1000);
}

/* 選局の準備と同じ呼び出しの並び。公式の採取では、準備の後に復調器 0x1c へ 1 回書き、チューナーへ切り替える。 */
static int run_tune_prepare(struct cx23102 *dev, bool cold)
{
	u8 buf[2] = { 0x05, 0x00 };
	int ret;

	ret = cx23102_digital_prepare(dev, cold);
	if (ret)
		return ret;
	ret = cx23102_i2c_write(dev, 1, 0x1c, 0, 0, CX23102_I2C_SPEED_OFFICIAL, false, buf, 2);
	if (ret)
		return ret;
	return cx23102_select_tuner_port(dev);
}

static void check_sequence(const struct xfer *expect, unsigned int count, bool cold)
{
	struct mock m;
	struct cx23102 dev;

	setup(&m, &dev, &ops_no_clock);
	m.expect = expect;
	m.expect_count = count;
	CHECK(run_tune_prepare(&dev, cold) == 0);
	CHECK(m.mismatches == 0);
	CHECK(m.calls == count);
	CHECK(dev.digital_ready);
	CHECK(dev.pwr_ctl_valid && dev.pwr_ctl == CX23102_PWR_TUNER_PORT);
	CHECK(dev.gpio_valid && dev.gpio_dir == 0x0a && dev.gpio_val == 0x0a);
}

static void test_official_cold_sequence(void)
{
	check_sequence(official_cold, COLD_COUNT, true);
}

static void test_official_warm_sequence(void)
{
	check_sequence(official_warm, WARM_COUNT, false);
}

/* どの位置で失敗しても、その転送で中断し、次の転送を発行しないこと。準備済みの状態を残さないこと。 */
static void check_failure_at_every_position(const struct xfer *expect, unsigned int count,
					    unsigned int prepare_count, bool cold)
{
	unsigned int k;

	for (k = 0; k < count; k++) {
		struct mock m;
		struct cx23102 dev;
		int ret;

		setup(&m, &dev, &ops_no_clock);
		m.expect = expect;
		m.expect_count = count;
		m.fail_at = (int)k;
		m.fail_ret = -EPIPE;
		ret = run_tune_prepare(&dev, cold);
		CHECK(ret == -EPIPE);
		CHECK(m.calls == k + 1);
		/* 準備の途中の失敗は、準備済みにしない。準備が終わった後の失敗では、準備済みの記録を変えない。 */
		CHECK(dev.digital_ready == (k >= prepare_count));
		/* -EPIPE は機器が回復する可能性があるため、使えない扱いにしない。 */
		CHECK(dev.available);
	}
}

static void test_failure_aborts_sequence(void)
{
	check_failure_at_every_position(official_cold, COLD_COUNT, COLD_PREPARE_COUNT, true);
	check_failure_at_every_position(official_warm, WARM_COUNT, WARM_PREPARE_COUNT, false);
}

/* 準備に失敗したとき、前の準備の成功を、準備済みとして残さない。 */
static void test_prepare_failure_clears_ready_flag(void)
{
	struct mock m;
	struct cx23102 dev;

	setup(&m, &dev, &ops_no_clock);
	CHECK(cx23102_digital_prepare(&dev, false) == 0);
	CHECK(dev.digital_ready);
	m.fail_at = (int)m.calls + 2;
	m.fail_ret = -EIO;
	CHECK(cx23102_digital_prepare(&dev, false) == -EIO);
	CHECK(!dev.digital_ready);
}

/* 切断は、以後の要求を転送せずに断り、保持した状態を捨てる。再び使えると宣言しても、古い状態は戻らない。 */
static void test_disconnect_discards_state(void)
{
	struct mock m;
	struct cx23102 dev;
	u32 v = 0xdeadbeef;
	unsigned int calls;

	setup(&m, &dev, &ops_no_clock);
	CHECK(cx23102_digital_prepare(&dev, true) == 0);
	CHECK(dev.pwr_ctl_valid && dev.gpio_valid && dev.digital_ready);
	m.fail_at = (int)m.calls;
	m.fail_ret = -ENODEV;
	CHECK(cx23102_reg_write(&dev, CX23102_REG_PWR_CTL_EN, 0x15f) == -ENODEV);
	CHECK(!dev.available);
	CHECK(!dev.pwr_ctl_valid && !dev.gpio_valid && !dev.digital_ready);
	calls = m.calls;
	CHECK(cx23102_reg_read(&dev, CX23102_REG_PWR_CTL_EN, &v) == -ENODEV);
	CHECK(cx23102_gpio_write(&dev, 0x0a, 0x0a) == -ENODEV);
	CHECK(cx23102_digital_prepare(&dev, false) == -ENODEV);
	CHECK(m.calls == calls);
	CHECK(v == 0xdeadbeef);
	cx23102_set_available(&dev, true);
	CHECK(dev.available);
	CHECK(!dev.pwr_ctl_valid && !dev.gpio_valid && !dev.digital_ready);
}

static void test_set_available_false_discards_state(void)
{
	struct mock m;
	struct cx23102 dev;

	setup(&m, &dev, &ops_no_clock);
	CHECK(cx23102_digital_prepare(&dev, false) == 0);
	cx23102_set_available(&dev, false);
	CHECK(!dev.available);
	CHECK(!dev.pwr_ctl_valid && !dev.gpio_valid && !dev.digital_ready);
}

/* -EPIPE などの機器側のエラーは、状態を残したまま呼び出し側へ返す。 */
static void test_epipe_keeps_state(void)
{
	struct mock m;
	struct cx23102 dev;

	setup(&m, &dev, &ops_no_clock);
	CHECK(cx23102_reg_write(&dev, CX23102_REG_PWR_CTL_EN, 0x15e) == 0);
	m.fail_at = (int)m.calls;
	m.fail_ret = -EPIPE;
	CHECK(cx23102_reg_write(&dev, CX23102_REG_PWR_CTL_EN, 0x15f) == -EPIPE);
	CHECK(dev.available);
	/* 失敗した書き込みは、機器が適用したか分からない。前の値も、新しい値も、有効な記録として残さない。 */
	CHECK(!dev.pwr_ctl_valid);
	/* 次の書き込みが成功すると、記録は戻る。 */
	CHECK(cx23102_reg_write(&dev, CX23102_REG_PWR_CTL_EN, 0x15e) == 0);
	CHECK(dev.pwr_ctl_valid && dev.pwr_ctl == 0x15e);
}

/* 転送長が短いときは成功にせず、読み出し先を更新しない。 */
static void test_short_transfer_is_error(void)
{
	struct mock m;
	struct cx23102 dev;
	u32 v = 0x12345678;
	u8 b = 0xaa;

	setup(&m, &dev, &ops_no_clock);
	m.short_transfer = true;
	CHECK(cx23102_reg_read(&dev, CX23102_REG_PWR_CTL_EN, &v) == -EIO);
	CHECK(v == 0x12345678);
	CHECK(cx23102_gpio_read(&dev, 0, &v) == -EIO);
	CHECK(v == 0x12345678);
	CHECK(cx23102_i2c_read(&dev, 1, 0x1a, 0, 0, 1, false, &b, 1) == -EIO);
	CHECK(cx23102_reg_write(&dev, CX23102_REG_PWR_CTL_EN, 0x15f) == -EIO);
	CHECK(!dev.pwr_ctl_valid);
	CHECK(cx23102_gpio_write(&dev, 0x0a, 0x0a) == -EIO);
	CHECK(!dev.gpio_valid);
}

static void test_reg_and_gpio_encoding(void)
{
	struct mock m;
	struct cx23102 dev;
	u32 v = 0;

	setup(&m, &dev, &ops_no_clock);
	CHECK(cx23102_reg_write(&dev, 0x74, 0x0123015f) == 0);
	CHECK(m.log[0].request_type == 0x40 && m.log[0].request == 0x0c && m.log[0].value == 0x000f);
	CHECK(m.log[0].index == 0x0074 && m.log[0].len == 4);
	CHECK(m.log[0].data[0] == 0x5f && m.log[0].data[1] == 0x01 && m.log[0].data[2] == 0x23 &&
	      m.log[0].data[3] == 0x01);
	m.reply[0] = 0x6e;
	m.reply[1] = 0x03;
	CHECK(cx23102_reg_read(&dev, 0x74, &v) == 0);
	CHECK(v == 0x36e);
	CHECK(m.log[1].request_type == 0xc0 && m.log[1].request == 0x0d && m.log[1].value == 0x000f);
	CHECK(m.log[1].index == 0x0074 && m.log[1].len == 4);
	CHECK(cx23102_gpio_write(&dev, 0x28, 0x08) == 0);
	CHECK(m.log[2].request_type == 0x40 && m.log[2].request == 0x08 && m.log[2].value == 0);
	CHECK(m.log[2].index == 0x0028 && m.log[2].data[0] == 0x08);
	CHECK(dev.gpio_dir == 0x28 && dev.gpio_val == 0x08);
	CHECK(cx23102_gpio_read(&dev, 0x0a, &v) == 0);
	CHECK(m.log[3].request_type == 0xc0 && m.log[3].request == 0x09 && m.log[3].index == 0x000a);
	/* 方向は wIndex の 16 ビットに収まらなければならない。 */
	CHECK(cx23102_gpio_write(&dev, 0x10000, 0) == -EINVAL);
	CHECK(m.calls == 4);
}

static void test_i2c_encoding(void)
{
	struct mock m;
	struct cx23102 dev;
	u8 w[16];
	u8 r[4];
	unsigned int i;

	setup(&m, &dev, &ops_no_clock);
	/* マスター 1、復調器 0x1a、レジスタ番号を data の先頭に置く 1 バイト書き込み (採取: wValue 0x3411) */
	w[0] = 0x85;
	CHECK(cx23102_i2c_write(&dev, 1, 0x1a, 0, 0, 1, false, w, 1) == 0);
	CHECK(m.log[0].request_type == 0x40 && m.log[0].request == 0x01 && m.log[0].value == 0x3411);
	CHECK(m.log[0].index == 0 && m.log[0].len == 1 && m.log[0].data[0] == 0x85);
	/* マスター 1 の 1 バイト読み出し (採取: 要求 5、wValue 0x3411) */
	CHECK(cx23102_i2c_read(&dev, 1, 0x1a, 0, 0, 1, false, r, 1) == 0);
	CHECK(m.log[1].request_type == 0xc0 && m.log[1].request == 0x05 && m.log[1].value == 0x3411);
	/* チューナー 0x3a の 16 バイト書き込み (採取: 要求 1、wValue 0x7411 相当、長さ 16) */
	for (i = 0; i < 16; i++)
		w[i] = (u8)i;
	CHECK(cx23102_i2c_write(&dev, 1, 0x3a, 0, 0, 1, false, w, 16) == 0);
	CHECK(m.log[2].value == 0x7411 && m.log[2].len == 16 && !memcmp(m.log[2].data, w, 16));
	/* nostop の 4 バイト読み出し (採取: 0x3a、wValue 下位 9 ビットが 0x013) */
	CHECK(cx23102_i2c_read(&dev, 1, 0x3a, 0, 0, 1, true, r, 4) == 0);
	CHECK(m.log[3].value == 0x7413 && m.log[3].len == 4);
	/* 速度 2 は、Linux 標準の cx231xx が使う値 (wValue 下位 9 ビットが 0x021) */
	CHECK(cx23102_i2c_write(&dev, 1, 0x18, 0, 0, 2, false, w, 2) == 0);
	CHECK(m.log[4].value == 0x3021);
	/* マスター 0、2 バイトのサブアドレス (採取: 0x30、wValue 0x6019、wIndex 0x0023) */
	CHECK(cx23102_i2c_write(&dev, 0, 0x30, 2, 0x0023, 1, false, w, 1) == 0);
	CHECK(m.log[5].request == 0x00 && m.log[5].value == 0x6019 && m.log[5].index == 0x0023);
	/* マスター 2 は、書き込み 0x02、読み出し 0x06 */
	CHECK(cx23102_i2c_write(&dev, 2, 0x18, 0, 0, 1, false, w, 1) == 0);
	CHECK(m.log[6].request == 0x02);
	CHECK(cx23102_i2c_read(&dev, 2, 0x18, 0, 0, 1, false, r, 1) == 0);
	CHECK(m.log[7].request == 0x06);
	CHECK(m.calls == 8);
}

/* 不正な引数は、転送を発行せずに -EINVAL で断る。 */
static void test_i2c_rejects_invalid_arguments(void)
{
	struct mock m;
	struct cx23102 dev;
	u8 b[17] = { 0 };

	setup(&m, &dev, &ops_no_clock);
	CHECK(cx23102_i2c_write(&dev, 3, 0x1a, 0, 0, 1, false, b, 1) == -EINVAL);    /* マスター */
	CHECK(cx23102_i2c_write(&dev, 1, 0x80, 0, 0, 1, false, b, 1) == -EINVAL);    /* 7 ビットを超える */
	CHECK(cx23102_i2c_write(&dev, 1, 0x1a, 3, 0, 1, false, b, 1) == -EINVAL);    /* サブアドレス長 */
	CHECK(cx23102_i2c_write(&dev, 1, 0x1a, 0, 0, 0x20, false, b, 1) == -EINVAL); /* 速度が 5 ビットを超える */
	CHECK(cx23102_i2c_write(&dev, 1, 0x1a, 0, 0, 1, false, b, 0) == -EINVAL);    /* 長さ 0 */
	CHECK(cx23102_i2c_write(&dev, 1, 0x1a, 0, 0, 1, false, b, 17) == -EINVAL);   /* 長さが上限を超える */
	CHECK(cx23102_i2c_write(&dev, 1, 0x1a, 0, 0x10, 1, false, b, 1) == -EINVAL); /* サブアドレス長 0 で wIndex が非 0 */
	CHECK(cx23102_i2c_write(&dev, 1, 0x1a, 0, 0, 1, false, NULL, 1) == -EINVAL);
	CHECK(cx23102_i2c_read(&dev, 1, 0x1a, 0, 0, 1, false, NULL, 1) == -EINVAL);
	CHECK(cx23102_i2c_read(&dev, 1, 0x1a, 0, 0, 1, false, b, 17) == -EINVAL);
	CHECK(cx23102_reg_read(&dev, 0x74, NULL) == -EINVAL);
	CHECK(cx23102_gpio_read(&dev, 0, NULL) == -EINVAL);
	CHECK(m.calls == 0);
}

/* 操作全体の期限が過ぎていれば転送せずに -ETIMEDOUT。残りが短ければ、1 回の転送の待ち時間をその分に切る。 */
static void test_deadline(void)
{
	struct mock m;
	struct cx23102 dev;

	setup(&m, &dev, &ops_with_clock);
	m.now = 1000;
	cx23102_set_deadline(&dev, 1000);
	CHECK(cx23102_reg_write(&dev, 0x74, 0x15f) == -ETIMEDOUT);
	CHECK(m.calls == 0);
	cx23102_set_deadline(&dev, 900);
	CHECK(cx23102_reg_write(&dev, 0x74, 0x15f) == -ETIMEDOUT);
	CHECK(m.calls == 0);
	cx23102_set_deadline(&dev, 1300);
	CHECK(cx23102_reg_write(&dev, 0x74, 0x15f) == 0);
	CHECK(m.calls == 1 && m.last_timeout_ms == 300);
	/* 残りが 1 回の待ち時間より長ければ、設定した待ち時間のまま */
	cx23102_set_deadline(&dev, 5000);
	CHECK(cx23102_reg_write(&dev, 0x74, 0x15f) == 0);
	CHECK(m.last_timeout_ms == 1000);
	/* 期限なしでは、時計を読まない */
	cx23102_set_deadline(&dev, ~(u64)0);
	m.now_calls = 0;
	CHECK(cx23102_reg_write(&dev, 0x74, 0x15f) == 0);
	CHECK(m.now_calls == 0);
	/* 期限が切れていれば、準備の最初の転送を発行しない。 */
	cx23102_set_deadline(&dev, 1000);
	m.calls = 0;
	CHECK(cx23102_digital_prepare(&dev, false) == -ETIMEDOUT);
	CHECK(m.calls == 0 && !dev.digital_ready);
}

/* 準備の途中で期限が切れたら、次の転送へ進まない。モックは転送のたびに時計を 1 ミリ秒進める。 */
static void test_deadline_expires_mid_sequence(void)
{
	struct mock m;
	struct cx23102 dev;
	unsigned int k;

	for (k = 1; k < WARM_PREPARE_COUNT; k++) {
		setup(&m, &dev, &ops_with_clock);
		m.now = 0;
		m.now_step = 1;
		/* 時刻 0 から k - 1 までの k 回の転送が許され、k 回目の後で期限になる。 */
		cx23102_set_deadline(&dev, k);
		CHECK(cx23102_digital_prepare(&dev, false) == -ETIMEDOUT);
		CHECK(m.calls == k);
		CHECK(!dev.digital_ready);
	}
}

/* 時計がない実装でも、期限を設定しただけで失敗しない。 */
static void test_deadline_without_clock(void)
{
	struct mock m;
	struct cx23102 dev;

	setup(&m, &dev, &ops_no_clock);
	cx23102_set_deadline(&dev, 0);
	CHECK(cx23102_reg_write(&dev, 0x74, 0x15f) == 0);
	CHECK(m.last_timeout_ms == 1000);
}

static void test_init_defaults(void)
{
	struct mock m;
	struct cx23102 dev;

	memset(&m, 0, sizeof(m));
	m.fail_at = -1;
	cx23102_init(&dev, &ops_no_clock, &m, 0);
	CHECK(dev.timeout_ms == CX23102_DEFAULT_TIMEOUT_MS);
	CHECK(dev.available && !dev.digital_ready && !dev.pwr_ctl_valid && !dev.gpio_valid);
	CHECK(dev.deadline_ms == ~(u64)0);
	CHECK(cx23102_reg_write(&dev, 0x74, 0x15f) == 0);
	CHECK(m.last_timeout_ms == CX23102_DEFAULT_TIMEOUT_MS);
}

/* ops が NULL の機器でも、転送は -EINVAL で失敗し、ログの参照でクラッシュしないこと。 */
static void test_null_ops(void)
{
	struct cx23102 dev;

	cx23102_init(&dev, NULL, NULL, 0);
	CHECK(cx23102_reg_write(&dev, 0x74, 0x15f) == -EINVAL);
	CHECK(cx23102_digital_prepare(&dev, true) == -EINVAL);
}

/* TS の転送の定数は、採取の値 (公式の ISO 転送は 32 パケット、22,784 バイト) と一致する。 */
static void test_ts_constants(void)
{
	CHECK(CX23102_TS_INTERFACE == 2 && CX23102_TS_ENDPOINT == 0x81);
	CHECK(CX23102_TS_ALT_OFFICIAL == 4 && CX23102_TS_ALT_LINUX == 5);
	CHECK(CX23102_TS_ISO_PACKET_SIZE == 712 && CX23102_TS_ISO_PACKETS_PER_URB == 32);
	CHECK(CX23102_TS_ISO_URB_SIZE == 22784);
	CHECK(CX23102_TS_URBS_IN_FLIGHT == 4);
}

/* ストリーム開始の 5 件が、公式の採取と一致する。0x18 の他のビットは保つ。 */
static void test_ts_start(void)
{
	static const struct xfer official[] = {
		{ 0x40, 0x0c, 0x000f, 0x0004, 4, { 0x01, 0x01, 0x00, 0x00 } },
		{ 0x40, 0x0c, 0x000f, 0x0008, 4, { 0x10, 0x00, 0x00, 0x00 } },
		{ 0x40, 0x0c, 0x000f, 0x000c, 4, { 0xbc, 0x00, 0xbc, 0x00 } },
		{ 0xc0, 0x0d, 0x000f, 0x0018, 4, { 0x00, 0x00, 0x00, 0x04 } },
		{ 0x40, 0x0c, 0x000f, 0x0018, 4, { 0x01, 0x00, 0x00, 0x04 } },
	};
	struct mock m;
	struct cx23102 dev;
	unsigned int k;

	setup(&m, &dev, &ops_no_clock);
	m.expect = official;
	m.expect_count = 5;
	CHECK(cx23102_ts_start(&dev) == 0);
	CHECK(m.calls == 5 && m.mismatches == 0);
	/* 0x18 の他のビットを保つ */
	setup(&m, &dev, &ops_no_clock);
	m.reply[0] = 0x80;
	m.reply[3] = 0x04;
	CHECK(cx23102_ts_start(&dev) == 0);
	CHECK(m.calls == 5 && m.log[4].data[0] == 0x81 && m.log[4].data[3] == 0x04);
	/* どの転送で失敗しても、そこで中断する */
	for (k = 0; k < 5; k++) {
		setup(&m, &dev, &ops_no_clock);
		m.fail_at = (int)k;
		m.fail_ret = -EPIPE;
		CHECK(cx23102_ts_start(&dev) == -EPIPE);
		CHECK(m.calls == k + 1);
	}
	/* 切断は、以後を転送せずに断る */
	setup(&m, &dev, &ops_no_clock);
	m.fail_at = 3;
	m.fail_ret = -ENODEV;
	CHECK(cx23102_ts_start(&dev) == -ENODEV && !dev.available);
	CHECK(cx23102_ts_start(&dev) == -ENODEV && m.calls == 4);
	CHECK(cx23102_ts_start(NULL) == -EINVAL);
}

int main(void)
{
	test_ts_constants();
	test_ts_start();
	test_official_cold_sequence();
	test_official_warm_sequence();
	test_failure_aborts_sequence();
	test_prepare_failure_clears_ready_flag();
	test_disconnect_discards_state();
	test_set_available_false_discards_state();
	test_epipe_keeps_state();
	test_short_transfer_is_error();
	test_reg_and_gpio_encoding();
	test_i2c_encoding();
	test_i2c_rejects_invalid_arguments();
	test_deadline();
	test_deadline_expires_mid_sequence();
	test_deadline_without_clock();
	test_init_defaults();
	test_null_ops();
	printf("cx23102_test: %d checks, %d failures\n", checks, fails);
	return fails ? 1 : 0;
}
