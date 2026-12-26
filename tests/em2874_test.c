/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Empia EM2874 (KTV-FSUSB2N / KTV-FSPCIE) のブリッジ共通層 (driver/common/bridge/em2874*.c) の自動試験。
 *
 * 実機の観測 (tests/em2874_observed.inc。tcpdump の usbmon から写した制御転送) の列を模擬機材へ与え、
 * この層が同じ順序、同じ値で転送することを 1 件ずつ確認する (初期化、ATR の受信、I2C、TS の開始、終了)。
 * そのほか、途中の失敗で次の転送へ進まないこと、切断後の状態の破棄、短い転送、NACK、完了しない待ち、
 * 操作全体の期限、カードの異常、応答の長さの不整合、バッファの分割 (64 バイト) を確認する。
 * 実機の代用ではない。実機で確認した範囲は docs/20261206_fsusb2n_receiver_design.md を参照。
 *
 * カードのブロックの往復 (em2874_card_write) の手順は、観測した IFS の列 (recfsusb2n の手順) と一致しない。
 * 観測の IFS は、ATR の直後で、0x70 の確認、0x72 の書き込み、0x71 の読み出しを省いている。
 * この層は、自作の試験ツールで 1,700 回以上往復した手順 (制御転送だけ、TS と同時を含む) に従う。
 * T=1 の状態機械 (再送、WTX、LRC) は host/core/smart_card.cpp の担当で、ここでは扱わない。
 *
 * build: cc -Wall -Wextra -I driver/common/bridge tests/em2874_test.c \
 *            driver/common/bridge/em2874.c driver/common/bridge/em2874_card.c -o em2874_test
 */
#include "em2874.h"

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
	/* カードのバッファの 1 チャンク (64 バイト) まで、全バイトを記録する。 */
	u8 data[64];
};

#include "em2874_observed.inc"

#define COUNT(t) ((unsigned int)(sizeof(t) / sizeof((t)[0])))
#define LOG_MAX 512
#define SLEEP_MAX 64

struct mock {
	/* 期待列 (厳密な突き合わせ)。NULL のときは、下の機器の模型で応答する。 */
	const struct xfer *expect;
	unsigned int expect_count;
	struct xfer log[LOG_MAX];
	unsigned int calls;
	unsigned int mismatches;
	/* calls が fail_at (0 起点) に達した転送で、fail_ret を返す。-1 は注入しない。 */
	int fail_at;
	int fail_ret;
	/* fail_at から連続して失敗させる転送の数 (既定 1) */
	int fail_n;
	/* calls が short_at に達した転送で、長さを 1 バイト短く返す。-1 は注入しない。 */
	int short_at;

	/* 機器の模型 */
	u8 chip_id;
	u8 i2c_status;
	u8 i2c_data[EM2874_I2C_MAX_LEN];
	/* 0x70 の読み出しの列。末尾の値は、以後も繰り返す。 */
	u8 st70[16];
	unsigned int st70_n;
	unsigned int st70_pos;
	u8 card_len;
	u8 card_rx[256];
	u8 regs[256];

	u32 last_timeout_ms;
	u64 now;
	/* 転送のたびに now へ加える値 (ミリ秒) */
	u64 now_step;
	/*
	 * 0 以外のとき、カードの受信バッファの読み出しの後、時刻を 2 回読んだ 2 回目に now をこの値だけ進める。
	 * 1 回目は転送の完了後の期限の確認、2 回目は成功を確定する直前の確認 (その間に中断された状況を模す)。
	 */
	u64 late_jump;
	/* late_jump を、カードの受信バッファの読み出しでなく、I2C の状態の読み出しの後に使う */
	bool late_on_i2c;
	unsigned int late_reads;
	u32 sleeps[SLEEP_MAX];
	/* 各待機を始めた時点の転送件数 (待機が、どの書き込みの間に入るかを調べる) */
	unsigned int sleep_at[SLEEP_MAX];
	unsigned int sleep_n;
};

static int mock_control(void *priv, u8 request_type, u8 request, u16 value, u16 index, void *buf,
			u16 len, u32 timeout_ms)
{
	struct mock *m = priv;
	unsigned int n = m->calls++;
	struct xfer *x = n < LOG_MAX ? &m->log[n] : NULL;
	bool in = (request_type & 0x80) != 0;

	m->last_timeout_ms = timeout_ms;
	m->now += m->now_step;
	if (x) {
		memset(x, 0, sizeof(*x));
		x->request_type = request_type;
		x->request = request;
		x->value = value;
		x->index = index;
		x->len = len;
		if (!in)
			memcpy(x->data, buf, len < sizeof(x->data) ? len : sizeof(x->data));
	}
	if (m->fail_at >= 0 && n >= (unsigned int)m->fail_at && n < (unsigned int)(m->fail_at + m->fail_n))
		return m->fail_ret;

	if (m->expect) {
		const struct xfer *e = n < m->expect_count ? &m->expect[n] : NULL;

		if (!e || e->request_type != request_type || e->request != request ||
		    e->value != value || e->index != index || e->len != len ||
		    (!in && memcmp(e->data, buf, len))) {
			m->mismatches++;
			return -EPROTO;
		}
		if (in)
			memcpy(buf, e->data, len);
	} else if (in) {
		u8 *p = buf;

		if (request == EM2874_REQ_REG) {
			u8 v;

			switch (index) {
			case EM2874_REG_CHIP_ID:
				v = m->chip_id;
				break;
			case EM2874_REG_I2C_STATUS:
				v = m->i2c_status;
				if (m->late_jump && m->late_on_i2c)
					m->late_reads = 2;
				break;
			case EM2874_REG_CARD_STATUS:
				if (!m->st70_n) {
					v = EM2874_CARD_STATUS_READY;
				} else {
					v = m->st70[m->st70_pos < m->st70_n ? m->st70_pos
									     : m->st70_n - 1];
					m->st70_pos++;
				}
				break;
			case EM2874_REG_CARD_LEN:
				v = m->card_len;
				break;
			default:
				v = m->regs[index & 0xff];
				break;
			}
			p[0] = v;
		} else if (request == EM2874_REQ_I2C_STOP) {
			memcpy(p, m->i2c_data, len);
		} else if (request == EM2874_REQ_CARD_BUF) {
			/* 範囲外の読み出しは、模擬の配列を超えて読まず、失敗として扱う (応答は 0 のまま) */
			if ((unsigned int)index + len > sizeof(m->card_rx))
				return -EINVAL;
			memcpy(p, m->card_rx + index, len);
			if (m->late_jump && !m->late_on_i2c)
				m->late_reads = 2;
		}
	} else if (request == EM2874_REQ_REG) {
		m->regs[index & 0xff] = *(u8 *)buf;
	}
	if (m->short_at >= 0 && n == (unsigned int)m->short_at)
		return len - 1;
	return len;
}

static u64 mock_now_ms(void *priv)
{
	struct mock *m = priv;

	if (m->late_reads && !--m->late_reads)
		m->now += m->late_jump;
	return m->now;
}

static void mock_msleep(void *priv, u32 ms)
{
	struct mock *m = priv;

	if (m->sleep_n < SLEEP_MAX) {
		m->sleeps[m->sleep_n] = ms;
		m->sleep_at[m->sleep_n] = m->calls;
	}
	m->sleep_n++;
	m->now += ms;
}

static const struct em2874_ops mock_ops = {
	.control = mock_control,
	.now_ms = mock_now_ms,
	.msleep = mock_msleep,
};

static void mock_reset(struct mock *m)
{
	memset(m, 0, sizeof(*m));
	m->fail_at = -1;
	m->fail_n = 1;
	m->short_at = -1;
	m->chip_id = EM2874_CHIP_ID_EM2874;
	m->now = 1000;
	m->now_step = 1;
}

/* 以後の転送を期待列と突き合わせる。記録を 0 件に戻す (時刻は戻さない)。 */
static void mock_expect(struct mock *m, const struct xfer *e, unsigned int n)
{
	m->expect = e;
	m->expect_count = n;
	m->calls = 0;
	m->mismatches = 0;
	m->sleep_n = 0;
}

static void mock_clear_log(struct mock *m)
{
	m->calls = 0;
	m->mismatches = 0;
	m->sleep_n = 0;
}

static bool same_xfer(const struct xfer *a, const struct xfer *b)
{
	return a->request_type == b->request_type && a->request == b->request &&
	       a->value == b->value && a->index == b->index && a->len == b->len &&
	       !memcmp(a->data, b->data, a->len < sizeof(a->data) ? a->len : sizeof(a->data));
}

/* 記録の先頭 n 件が、期待列と一致するか */
static bool log_matches(const struct mock *m, const struct xfer *e, unsigned int n)
{
	unsigned int i;

	if (m->calls != n)
		return false;
	for (i = 0; i < n; i++)
		if (!same_xfer(&m->log[i], &e[i]))
			return false;
	return true;
}

/* 模型で、初期化とカードのリセットまで済ませた状態にする。 */
static void setup_ready(struct mock *m, struct em2874 *dev)
{
	static const u8 atr[] = { 0x3b, 0xf0, 0x12, 0x00, 0xff, 0x91, 0x81,
				  0xb1, 0x7c, 0x45, 0x1f, 0x03, 0x99 };

	mock_reset(m);
	em2874_init(dev, &mock_ops, m, 0);
	memcpy(m->card_rx, atr, sizeof(atr));
	m->card_len = sizeof(atr);
	em2874_init_bridge(dev);
	em2874_card_reset(dev);
}

/* ---- 観測した列との突き合わせ ---- */

static void test_replay_boot_and_atr(void)
{
	struct mock m;
	struct em2874 dev;
	u8 atr[32];
	u8 len = sizeof(atr);
	bool ready = false;
	static const u8 expect_atr[] = { 0x3b, 0xf0, 0x12, 0x00, 0xff, 0x91, 0x81,
					 0xb1, 0x7c, 0x45, 0x1f, 0x03, 0x99 };

	mock_reset(&m);
	em2874_init(&dev, &mock_ops, &m, 0);
	mock_expect(&m, observed_boot, COUNT(observed_boot));
	CHECK(em2874_init_bridge(&dev) == 0);
	CHECK(dev.bridge_ready);
	CHECK(dev.gpio_valid && dev.gpio == 0x3e);
	CHECK(em2874_card_reset(&dev) == 0);
	CHECK(m.mismatches == 0);
	CHECK(m.calls == COUNT(observed_boot));
	CHECK(dev.card.ready);
	CHECK(dev.gpio_valid && dev.gpio == 0x7e);
	/* 100 ms の待ち、最初の読み出しの前の 8 ms、完了までの 2 ms が 3 回 (0x70 は 03、04、04、05) */
	CHECK(m.sleep_n == 5);
	CHECK(m.sleeps[0] == EM2874_CARD_RESET_WAIT_MS);
	/* 100 ms の待ちは、CTRL1 (0x73) への 01 の書き込みと、GPIO (0x80) への 7e の書き込みの間にある (観測した順序) */
	{
		unsigned int k, ctrl1 = COUNT(observed_boot), gpio = COUNT(observed_boot);

		for (k = 0; k < COUNT(observed_boot); k++) {
			if (observed_boot[k].request_type == 0x40 && observed_boot[k].index == 0x0073 && observed_boot[k].data[0] == 0x01)
				ctrl1 = k;
			if (observed_boot[k].request_type == 0x40 && observed_boot[k].index == 0x0080 && observed_boot[k].data[0] == 0x7e)
				gpio = k;
		}
		CHECK(ctrl1 < gpio && gpio < COUNT(observed_boot));
		CHECK(m.sleep_at[0] >= ctrl1 + 1 && m.sleep_at[0] <= gpio);
		/* 8 ms の待ちは、GPIO 0x7e の書き込みの直後 (最初の 0x70 の読み出しの前) にある */
		CHECK(m.sleep_at[1] == gpio + 1);
	}
	CHECK(m.sleeps[1] == 8 && m.sleeps[2] == EM2874_CARD_POLL_MS &&
	      m.sleeps[3] == EM2874_CARD_POLL_MS && m.sleeps[4] == EM2874_CARD_POLL_MS);

	CHECK(em2874_card_rx_ready(&dev, &ready) == 0 && ready);
	{
		const int r = em2874_card_read(&dev, atr, &len);

		CHECK(r == 0);
		/* 失敗のときは、出力バイトを比較しない */
		CHECK(r == 0 && len == sizeof(expect_atr) && !memcmp(atr, expect_atr, len));
	}
	CHECK(em2874_card_rx_ready(&dev, &ready) == 0 && !ready);
}

static void test_replay_i2c(void)
{
	struct mock m;
	struct em2874 dev;
	static const u8 eeprom_addr[] = { 0x00, 0x6a };
	static const u8 gate_open[] = { 0xfe, 0x00 };
	static const u8 gate_close[] = { 0xfe, 0x01 };
	static const u8 tuner_reg0[] = { 0x00 };
	u8 v[2];
	int r;

	mock_reset(&m);
	em2874_init(&dev, &mock_ops, &m, 0);
	mock_expect(&m, observed_i2c, COUNT(observed_i2c));
	/* レジスター 0x06 の意味は未確認。観測した順序と値のまま、呼び出し側が書く。 */
	CHECK(em2874_reg_write(&dev, 0x06, 0x42) == 0);
	CHECK(em2874_i2c_write(&dev, 0xa0, eeprom_addr, 2, false) == 0);
	/* 読み出しが失敗したときは、出力バイトを比較しない (未初期化の値や前回の値との比較で、別の失敗を隠さない) */
	v[0] = v[1] = 0xee;
	r = em2874_i2c_read(&dev, 0xa0, v, 2);
	CHECK(r == 0);
	if (r == 0)
		CHECK(v[0] == 0x29 && v[1] == 0x00);
	CHECK(em2874_reg_write(&dev, 0x06, 0x44) == 0);
	CHECK(em2874_i2c_write(&dev, 0x20, gate_open, 2, true) == 0);
	CHECK(em2874_i2c_write(&dev, 0xc0, tuner_reg0, 1, false) == 0);
	v[0] = 0xee;
	r = em2874_i2c_read(&dev, 0xc0, v, 1);
	CHECK(r == 0);
	if (r == 0)
		CHECK(v[0] == 0x84);
	CHECK(em2874_i2c_write(&dev, 0x20, gate_close, 2, true) == 0);
	CHECK(m.mismatches == 0);
	CHECK(m.calls == COUNT(observed_i2c));
}

static void test_replay_ts_start_and_stop(void)
{
	struct mock m;
	struct em2874 dev;

	setup_ready(&m, &dev);
	CHECK(dev.bridge_ready);
	mock_clear_log(&m);
	CHECK(em2874_ts_enable(&dev, true) == 0);
	CHECK(log_matches(&m, observed_ts_start, COUNT(observed_ts_start)));

	mock_clear_log(&m);
	CHECK(em2874_shutdown(&dev) == 0);
	CHECK(log_matches(&m, observed_stop, COUNT(observed_stop)));
	CHECK(!dev.bridge_ready && !dev.card.ready);
	CHECK(dev.gpio_valid && dev.gpio == 0xff);
	/* 終了の後は、初期化からやり直す。 */
	CHECK(em2874_ts_enable(&dev, true) == -EINVAL);
	CHECK(em2874_card_reset(&dev) == -EINVAL);
}

/* ---- 初期化と終了 ---- */

static void test_init_chip_id_mismatch(void)
{
	struct mock m;
	struct em2874 dev;

	mock_reset(&m);
	m.chip_id = 0x12;
	em2874_init(&dev, &mock_ops, &m, 0);
	CHECK(em2874_init_bridge(&dev) == -EPROTO);
	/* チップ ID の読み出しだけで、書き込みへ進まない。 */
	CHECK(m.calls == 1);
	CHECK(!dev.bridge_ready);
}

static void test_init_failure_stops_and_leaves_not_ready(void)
{
	struct mock m;
	struct em2874 dev;
	unsigned int i;

	/* 初期化の転送は、読み出し 3 件と書き込み 20 件 */
	for (i = 0; i < 23; i++) {
		mock_reset(&m);
		em2874_init(&dev, &mock_ops, &m, 0);
		m.fail_at = (int)i;
		m.fail_ret = -EPIPE;
		CHECK(em2874_init_bridge(&dev) == -EPIPE);
		/*
		 * 読み出し (先頭 3 件) の失敗は、書き込み前のため、そこで止まる。
		 * 書き込みの失敗は、機器が受理した書き込みを残さないよう、終了の列 (6 件) を試して、元のエラーを返す。
		 */
		CHECK(m.calls == (i < 3 ? i + 1 : i + 1 + 6));
		/* 失敗した転送の次から、観測した終了列と、宛先、値、順序が一致する (件数だけでは、誤ったレジスターへの書き込みを見逃す) */
		if (i >= 3) {
			unsigned int k;

			for (k = 0; k < COUNT(observed_stop); k++)
				CHECK(same_xfer(&m.log[i + 1 + k], &observed_stop[k]));
		}
		CHECK(!dev.bridge_ready);
		CHECK(em2874_card_reset(&dev) == -EINVAL);
	}
	/* 切断 (-ENODEV) のときは、終了の列を送らない。 */
	mock_reset(&m);
	em2874_init(&dev, &mock_ops, &m, 0);
	m.fail_at = 5;
	m.fail_ret = -ENODEV;
	CHECK(em2874_init_bridge(&dev) == -ENODEV);
	CHECK(m.calls == 6);
	CHECK(!dev.bridge_ready);
}

static void test_init_clears_previous_card_state(void)
{
	struct mock m;
	struct em2874 dev;

	setup_ready(&m, &dev);
	CHECK(dev.card.ready && dev.card.rx_len == 13);
	/* 初期化をやり直すと、前の ATR と準備完了を引き継がない。 */
	m.chip_id = 0x00;
	CHECK(em2874_init_bridge(&dev) == -EPROTO);
	CHECK(!dev.card.ready && dev.card.rx_len == 0);
}

static void test_shutdown_continues_after_failure(void)
{
	struct mock m;
	struct em2874 dev;

	setup_ready(&m, &dev);
	mock_clear_log(&m);
	m.fail_at = 1; /* 2 件目 (GPIO を fe にする書き込み) の失敗 */
	m.fail_ret = -EPIPE;
	CHECK(em2874_shutdown(&dev) == -EPIPE);
	/* 残りの書き込みを試み、最初のエラーを返す。停止済みの記録は、失敗でも残る。 */
	CHECK(m.calls == COUNT(observed_stop));
	CHECK(!dev.bridge_ready && !dev.card.ready);
	/* 最後の GPIO の書き込みは成功したため、記録は ff */
	CHECK(dev.gpio_valid && dev.gpio == 0xff);
}

static void test_shutdown_stops_on_disconnect(void)
{
	struct mock m;
	struct em2874 dev;

	setup_ready(&m, &dev);
	mock_clear_log(&m);
	m.fail_at = 2;
	m.fail_ret = -ENODEV;
	CHECK(em2874_shutdown(&dev) == -ENODEV);
	CHECK(m.calls == 3);
	CHECK(!dev.available && !dev.bridge_ready && !dev.gpio_valid);
	/* 切断の後に呼んでも、転送しない。 */
	mock_clear_log(&m);
	CHECK(em2874_shutdown(&dev) == -ENODEV);
	CHECK(m.calls == 0);
}

static void test_ts_enable_requires_init_but_disable_does_not(void)
{
	struct mock m;
	struct em2874 dev;

	mock_reset(&m);
	em2874_init(&dev, &mock_ops, &m, 0);
	CHECK(em2874_ts_enable(&dev, true) == -EINVAL);
	CHECK(m.calls == 0);
	CHECK(em2874_ts_enable(&dev, false) == 0);
	CHECK(m.calls == 1 && m.log[0].index == EM2874_REG_TS_CTRL && m.log[0].data[0] == 0x00);
}

/* ---- レジスターと転送 ---- */

static void test_gpio_cannot_be_written_directly(void)
{
	struct mock m;
	struct em2874 dev;

	mock_reset(&m);
	em2874_init(&dev, &mock_ops, &m, 0);
	/* 0x80 のビットを個別に反転させて、機器が応答しなくなった。任意の値を書く入口を持たない。 */
	CHECK(em2874_reg_write(&dev, EM2874_REG_GPIO, 0x7f) == -EINVAL);
	CHECK(m.calls == 0);
	/* 読み出しは可能 */
	{
		u8 v = 0;

		CHECK(em2874_reg_read(&dev, EM2874_REG_GPIO, &v) == 0);
		CHECK(m.calls == 1);
	}
}

static void test_short_transfer_is_error(void)
{
	struct mock m;
	struct em2874 dev;
	u8 v = 0x55;

	mock_reset(&m);
	em2874_init(&dev, &mock_ops, &m, 0);
	m.short_at = 0;
	CHECK(em2874_reg_read(&dev, 0x10, &v) == -EIO);
	CHECK(v == 0x55);
	m.short_at = 1;
	CHECK(em2874_reg_write(&dev, 0x10, 0x01) == -EIO);
}

static void test_gpio_record_invalidated_on_failed_write(void)
{
	struct mock m;
	struct em2874 dev;

	setup_ready(&m, &dev);
	CHECK(dev.gpio_valid && dev.gpio == 0x7e);
	mock_clear_log(&m);
	m.fail_at = 3; /* 終了の 4 件目 (GPIO を ff にする書き込み) */
	m.fail_ret = -EPIPE;
	CHECK(em2874_shutdown(&dev) == -EPIPE);
	/* 失敗した書き込みは、適用されたか分からないため、直前の値 (fe) を記録に残さない。 */
	CHECK(!dev.gpio_valid);
}

static void test_disconnect_discards_everything(void)
{
	struct mock m;
	struct em2874 dev;
	u8 v = 0;
	bool ready = true;

	setup_ready(&m, &dev);
	CHECK(dev.bridge_ready && dev.card.ready && dev.card.rx_len == 13 && dev.gpio_valid);
	mock_clear_log(&m);
	m.fail_at = 0;
	m.fail_ret = -ENODEV;
	CHECK(em2874_reg_read(&dev, 0x10, &v) == -ENODEV);
	CHECK(!dev.available);
	CHECK(!dev.bridge_ready && !dev.card.ready && dev.card.rx_len == 0 && dev.card.rx_pos == 0);
	CHECK(!dev.gpio_valid && dev.gpio == 0);
	/* 以後は転送しない。 */
	mock_clear_log(&m);
	m.fail_at = -1;
	CHECK(em2874_reg_read(&dev, 0x10, &v) == -ENODEV);
	CHECK(em2874_card_reset(&dev) == -ENODEV);
	CHECK(em2874_card_rx_ready(&dev, &ready) == -ENODEV);
	CHECK(m.calls == 0);
	/* 再び使えるようにしても、状態は戻らない。初期化とカードのリセットからやり直す。 */
	em2874_set_available(&dev, true);
	CHECK(em2874_card_write(&dev, (const u8 *)"\x00\xc1\x01\xfe\x3e", 5) == -EINVAL);
	CHECK(m.calls == 0);
}

static void test_deadline_bounds_transfers(void)
{
	struct mock m;
	struct em2874 dev;
	u8 v;

	mock_reset(&m);
	em2874_init(&dev, &mock_ops, &m, 0);
	/* 期限の 5 ミリ秒前: 1 回の転送の待ちを残り時間で切る。 */
	em2874_set_deadline(&dev, m.now + 5);
	CHECK(em2874_reg_read(&dev, 0x10, &v) == 0);
	CHECK(m.last_timeout_ms == 5);
	/* 期限に達した、または過ぎていたら、転送せずに -ETIMEDOUT (過ぎた場合に、残り時間の引き算が巻き戻らない) */
	em2874_set_deadline(&dev, m.now);
	mock_clear_log(&m);
	CHECK(em2874_reg_read(&dev, 0x10, &v) == -ETIMEDOUT);
	CHECK(m.calls == 0);
	em2874_set_deadline(&dev, m.now - 10);
	CHECK(em2874_reg_read(&dev, 0x10, &v) == -ETIMEDOUT);
	CHECK(em2874_reg_write(&dev, 0x10, 1) == -ETIMEDOUT);
	CHECK(m.calls == 0);
	/* 期限の前に始めた転送が、期限の後に完了した場合は、成功にしない。期限の前に完了すれば成功 */
	m.now_step = 10;
	em2874_set_deadline(&dev, m.now + 5);
	CHECK(em2874_reg_read(&dev, 0x10, &v) == -ETIMEDOUT);
	/* 期限と同じ時刻に完了した転送も、期限切れにする (転送を始める前の判定が >= のため、完了の判定も同じにする) */
	em2874_set_deadline(&dev, m.now + 10);
	CHECK(em2874_reg_read(&dev, 0x10, &v) == -ETIMEDOUT);
	em2874_set_deadline(&dev, m.now + 11);
	CHECK(em2874_reg_read(&dev, 0x10, &v) == 0);
	em2874_set_deadline(&dev, m.now + 50);
	CHECK(em2874_reg_read(&dev, 0x10, &v) == 0);
	m.now_step = 0;
	em2874_set_deadline(&dev, ~(u64)0);
	CHECK(em2874_reg_read(&dev, 0x10, &v) == 0);
	CHECK(m.last_timeout_ms == EM2874_DEFAULT_TIMEOUT_MS);
}

static void test_invalid_arguments(void)
{
	struct mock m;
	struct em2874 dev;
	u8 v = 0;
	u8 buf[EM2874_I2C_MAX_LEN + 1] = { 0 };
	static const struct em2874_ops no_sleep = { .control = mock_control, .now_ms = mock_now_ms };

	mock_reset(&m);
	em2874_init(&dev, &mock_ops, &m, 0);
	CHECK(em2874_reg_read(&dev, 0x10, NULL) == -EINVAL);
	CHECK(em2874_i2c_write(&dev, 0xc0, NULL, 1, true) == -EINVAL);
	CHECK(em2874_i2c_write(&dev, 0xc0, buf, 0, true) == -EINVAL);
	CHECK(em2874_i2c_write(&dev, 0xc0, buf, EM2874_I2C_MAX_LEN + 1, true) == -EINVAL);
	/* 下位ビットが立つアドレスは、観測していない。 */
	CHECK(em2874_i2c_write(&dev, 0xc1, buf, 1, true) == -EINVAL);
	CHECK(em2874_i2c_read(&dev, 0xc1, &v, 1) == -EINVAL);
	CHECK(em2874_i2c_read(&dev, 0xc0, &v, 0) == -EINVAL);
	CHECK(m.calls == 0);
	/* 必須のコールバックがない (msleep) ときは、転送しない。 */
	em2874_init(&dev, &no_sleep, &m, 0);
	CHECK(em2874_reg_read(&dev, 0x10, &v) == -EINVAL);
	CHECK(em2874_init_bridge(&dev) == -EINVAL);
	CHECK(m.calls == 0);
}

/* ---- I2C ---- */

static void test_i2c_nack_is_enxio_and_data_not_returned(void)
{
	struct mock m;
	struct em2874 dev;
	u8 v[2] = { 0xaa, 0xbb };
	static const u8 w[] = { 0x00 };

	mock_reset(&m);
	em2874_init(&dev, &mock_ops, &m, 0);
	m.i2c_status = EM2874_I2C_NACK;
	m.i2c_data[0] = 0x11;
	m.i2c_data[1] = 0x22;
	CHECK(em2874_i2c_read(&dev, 0xc0, v, 2) == -ENXIO);
	/* 応答のない宛先から読んだ値を、呼び出し側へ渡さない。 */
	CHECK(v[0] == 0xaa && v[1] == 0xbb);
	CHECK(em2874_i2c_write(&dev, 0xc0, w, 1, true) == -ENXIO);
}

static void test_i2c_never_done_times_out(void)
{
	struct mock m;
	struct em2874 dev;
	static const u8 w[] = { 0x00 };
	u64 start;

	mock_reset(&m);
	em2874_init(&dev, &mock_ops, &m, 0);
	m.i2c_status = 0x80; /* 完了でも NACK でもない */
	start = m.now;
	CHECK(em2874_i2c_write(&dev, 0xc0, w, 1, true) == -ETIMEDOUT);
	/* 既定の期限 (100 ms) を超えて待たない。 */
	CHECK(m.now - start <= EM2874_I2C_DEFAULT_DEADLINE_MS + 5);
	CHECK(m.calls > 2);
}

static void test_i2c_request_selects_stop(void)
{
	struct mock m;
	struct em2874 dev;
	static const u8 w[] = { 0x01, 0x02, 0x03 };

	mock_reset(&m);
	em2874_init(&dev, &mock_ops, &m, 0);
	CHECK(em2874_i2c_write(&dev, 0xc0, w, 3, true) == 0);
	CHECK(m.log[0].request == EM2874_REQ_I2C_STOP && m.log[0].index == 0xc0 && m.log[0].len == 3);
	mock_clear_log(&m);
	CHECK(em2874_i2c_write(&dev, 0xc0, w, 3, false) == 0);
	CHECK(m.log[0].request == EM2874_REQ_I2C_NOSTOP);
}

static void test_i2c_transfer_failure_skips_status_poll(void)
{
	struct mock m;
	struct em2874 dev;
	static const u8 w[] = { 0x00 };

	mock_reset(&m);
	em2874_init(&dev, &mock_ops, &m, 0);
	m.fail_at = 0;
	m.fail_ret = -EPIPE;
	CHECK(em2874_i2c_write(&dev, 0xc0, w, 1, true) == -EPIPE);
	CHECK(m.calls == 1);
}

/* ---- カード ---- */

static void test_card_reset_requires_init(void)
{
	struct mock m;
	struct em2874 dev;

	mock_reset(&m);
	em2874_init(&dev, &mock_ops, &m, 0);
	CHECK(em2874_card_reset(&dev) == -EINVAL);
	CHECK(m.calls == 0);
}

static void test_card_reset_error_status_is_eio(void)
{
	struct mock m;
	struct em2874 dev;

	mock_reset(&m);
	em2874_init(&dev, &mock_ops, &m, 0);
	CHECK(em2874_init_bridge(&dev) == 0);
	/* リセットの前の確認で 0 (カードの異常) */
	m.st70[0] = 0;
	m.st70_n = 1;
	CHECK(em2874_card_reset(&dev) == -EIO);
	CHECK(!dev.card.ready && dev.card.rx_len == 0);
	/* ATR の待ちの途中で 0 */
	mock_clear_log(&m);
	m.st70[0] = 5;
	m.st70[1] = 3;
	m.st70[2] = 0;
	m.st70_n = 3;
	m.st70_pos = 0;
	CHECK(em2874_card_reset(&dev) == -EIO);
	CHECK(!dev.card.ready && dev.card.rx_len == 0);
}

static void test_i2c_done_rechecks_deadline(void)
{
	struct mock m;
	struct em2874 dev;
	u8 d[1] = { 0xaa };

	/* DONE を読んだ後、成功を確定する前に期限を過ぎたときは、成功にせず、読み出した値も渡さない */
	mock_reset(&m);
	em2874_init(&dev, &mock_ops, &m, 0);
	m.i2c_data[0] = 0x55;
	m.late_jump = 1000;
	m.late_on_i2c = true;
	em2874_set_deadline(&dev, m.now + 500);
	CHECK(em2874_i2c_read(&dev, 0xa0, d, 1) == -ETIMEDOUT);
	CHECK(d[0] == 0xaa);

	mock_reset(&m);
	em2874_init(&dev, &mock_ops, &m, 0);
	m.late_jump = 1000;
	m.late_on_i2c = true;
	em2874_set_deadline(&dev, m.now + 500);
	CHECK(em2874_i2c_write(&dev, 0xa0, d, 1, true) == -ETIMEDOUT);

	/* 期限内の DONE は成功のまま */
	mock_reset(&m);
	em2874_init(&dev, &mock_ops, &m, 0);
	m.i2c_data[0] = 0x55;
	em2874_set_deadline(&dev, m.now + 500);
	CHECK(em2874_i2c_read(&dev, 0xa0, d, 1) == 0 && d[0] == 0x55);
}

static void test_card_status_read_retries_once(void)
{
	struct mock m;
	struct em2874 dev;
	static const u8 ifs_req[] = { 0x00, 0xc1, 0x01, 0xfe, 0x3e };
	static const u8 ifs_resp[] = { 0x00, 0xe1, 0x01, 0xfe, 0x1e };
	unsigned int base;

	/* 状態の読み出しが -EIO で 1 回失敗しても、読み直して往復が成功する */
	setup_ready(&m, &dev);
	memcpy(m.card_rx, ifs_resp, sizeof(ifs_resp));
	m.card_len = sizeof(ifs_resp);
	base = m.calls;
	m.fail_at = (int)base;	/* 往復の最初の転送が、前の完了を確かめる状態の読み出し */
	m.fail_ret = -EIO;
	CHECK(em2874_card_write(&dev, ifs_req, sizeof(ifs_req)) == 0);
	CHECK(m.log[base].request == 0x00 && m.log[base].index == EM2874_REG_CARD_STATUS &&
	      m.log[base + 1].request == 0x00 && m.log[base + 1].index == EM2874_REG_CARD_STATUS);

	/* 続けて 2 回失敗したときは、2 回目を返す (再試行は 1 回だけ) */
	setup_ready(&m, &dev);
	m.fail_at = (int)m.calls;
	m.fail_n = 2;
	m.fail_ret = -EIO;
	CHECK(em2874_card_write(&dev, ifs_req, sizeof(ifs_req)) == -EIO);
	CHECK(m.calls == (unsigned int)m.fail_at + 2);

	/* -EPIPE と -ETIMEDOUT は再試行しない */
	setup_ready(&m, &dev);
	m.fail_at = (int)m.calls;
	m.fail_ret = -EPIPE;
	CHECK(em2874_card_write(&dev, ifs_req, sizeof(ifs_req)) == -EPIPE);
	CHECK(m.calls == (unsigned int)m.fail_at + 1);

	/* 書き込みの失敗は再試行しない (完了の確認の後の、0x72 への書き込みが失敗する) */
	setup_ready(&m, &dev);
	m.fail_at = (int)m.calls + 1;
	m.fail_ret = -EIO;
	CHECK(em2874_card_write(&dev, ifs_req, sizeof(ifs_req)) == -EIO);
	CHECK(m.calls == (unsigned int)m.fail_at + 1);
}

static void test_card_success_rechecks_deadline(void)
{
	struct mock m;
	struct em2874 dev;
	static const u8 ifs_req[] = { 0x00, 0xc1, 0x01, 0xfe, 0x3e };
	static const u8 ifs_resp[] = { 0x00, 0xe1, 0x01, 0xfe, 0x1e };
	static const u8 atr[] = { 0x3b, 0x00 };

	/* 最後の転送の確認の後、成功を確定する前に期限を過ぎたときは、RESET も WRITE も成功にしない */
	setup_ready(&m, &dev);
	memcpy(m.card_rx, ifs_resp, sizeof(ifs_resp));
	m.card_len = sizeof(ifs_resp);
	m.late_jump = 1000;
	em2874_set_deadline(&dev, m.now + 500);
	CHECK(em2874_card_write(&dev, ifs_req, sizeof(ifs_req)) == -ETIMEDOUT);
	CHECK(dev.card.rx_len == 0 && dev.card.rx_pos == 0);

	setup_ready(&m, &dev);
	dev.card.ready = false;
	memcpy(m.card_rx, atr, sizeof(atr));
	m.card_len = sizeof(atr);
	m.late_jump = 1000;
	em2874_set_deadline(&dev, m.now + 500);
	CHECK(em2874_card_reset(&dev) == -ETIMEDOUT);
	CHECK(!dev.card.ready && dev.card.rx_len == 0);

	/* 期限内に完了する通常の応答は成功のまま */
	setup_ready(&m, &dev);
	memcpy(m.card_rx, ifs_resp, sizeof(ifs_resp));
	m.card_len = sizeof(ifs_resp);
	em2874_set_deadline(&dev, m.now + 500);
	CHECK(em2874_card_write(&dev, ifs_req, sizeof(ifs_req)) == 0);
}

static void test_card_reset_atr_timeout(void)
{
	struct mock m;
	struct em2874 dev;
	u64 start;

	mock_reset(&m);
	em2874_init(&dev, &mock_ops, &m, 0);
	CHECK(em2874_init_bridge(&dev) == 0);
	/* 0x70 が 4 のまま完了しない。 */
	m.st70[0] = 5;
	m.st70[1] = 4;
	m.st70_n = 2;
	start = m.now;
	CHECK(em2874_card_reset(&dev) == -ETIMEDOUT);
	CHECK(m.now - start <= EM2874_CARD_DEFAULT_DEADLINE_MS + EM2874_CARD_POLL_MS + 5);
	CHECK(!dev.card.ready && dev.card.rx_len == 0);
}

static void test_card_reset_length_errors(void)
{
	struct mock m;
	struct em2874 dev;

	mock_reset(&m);
	em2874_init(&dev, &mock_ops, &m, 0);
	CHECK(em2874_init_bridge(&dev) == 0);
	m.card_len = 0;
	CHECK(em2874_card_reset(&dev) == -EPROTO);
	CHECK(!dev.card.ready);
	m.card_len = EM2874_CARD_BLOCK_MAX + 1;
	CHECK(em2874_card_reset(&dev) == -EMSGSIZE);
	CHECK(!dev.card.ready && dev.card.rx_len == 0);
}

static void test_card_reset_discards_old_response(void)
{
	struct mock m;
	struct em2874 dev;
	bool ready = true;

	setup_ready(&m, &dev);
	CHECK(dev.card.rx_len == 13);
	/* 読み残しがあるまま、リセットが失敗すると、古い ATR を残さない。 */
	m.card_len = 0;
	CHECK(em2874_card_reset(&dev) == -EPROTO);
	CHECK(em2874_card_rx_ready(&dev, &ready) == 0 && !ready);
}

static void test_card_exchange_flow(void)
{
	struct mock m;
	struct em2874 dev;
	/* 自作の試験ツールで往復した手順。IFS の要求と応答 (LRC 込み)。 */
	static const u8 ifs_req[] = { 0x00, 0xc1, 0x01, 0xfe, 0x3e };
	static const u8 ifs_resp[] = { 0x00, 0xe1, 0x01, 0xfe, 0x1e };
	static const struct xfer flow[] = {
		{ 0xc0, 0x00, 0x0000, 0x0070, 1, { 0x05 } },
		{ 0x40, 0x00, 0x0000, 0x0072, 1, { 0x01 } },
		{ 0x40, 0x14, 0x0000, 0x0200, 5, { 0x00, 0xc1, 0x01, 0xfe, 0x3e } },
		{ 0x40, 0x00, 0x0000, 0x0075, 1, { 0x00 } },
		{ 0x40, 0x00, 0x0000, 0x0070, 1, { 0x80 } },
		{ 0x40, 0x00, 0x0000, 0x0071, 1, { 0x05 } },
		{ 0xc0, 0x00, 0x0000, 0x0070, 1, { 0x04 } },
		{ 0xc0, 0x00, 0x0000, 0x0070, 1, { 0x05 } },
		{ 0xc0, 0x00, 0x0000, 0x0071, 1, { 0x05 } },
		{ 0xc0, 0x14, 0x0000, 0x0000, 5, { 0x00, 0xe1, 0x01, 0xfe, 0x1e } },
	};
	u8 out[16];
	u8 len = sizeof(out);

	setup_ready(&m, &dev);
	mock_expect(&m, flow, COUNT(flow));
	CHECK(em2874_card_write(&dev, ifs_req, sizeof(ifs_req)) == 0);
	CHECK(m.mismatches == 0 && m.calls == COUNT(flow));
	/* 開始の待ち 30 ms、最初の読み出しの前の 8 ms、完了までの 2 ms */
	CHECK(m.sleep_n == 3);
	CHECK(m.sleeps[0] == EM2874_CARD_START_WAIT_MS && m.sleeps[1] == 8 &&
	      m.sleeps[2] == EM2874_CARD_POLL_MS);
	/* 8 ms の待ちは、LEN (0x71) の書き込み (流れの 6 件目) の直後、最初の 0x70 の読み出しの前にある。30 ms の待ちは、BUSY (0x70 の 0x80) の書き込みの直後 */
	CHECK(m.sleep_at[0] == 5 && m.sleep_at[1] == 6);
	{
		const int r = em2874_card_read(&dev, out, &len);

		CHECK(r == 0);
		/* 失敗のときは、出力バイトを比較しない */
		CHECK(r == 0 && len == sizeof(ifs_resp) && !memcmp(out, ifs_resp, len));
	}
}

static void test_card_exchange_requires_reset_and_valid_length(void)
{
	struct mock m;
	struct em2874 dev;
	u8 blk[EM2874_CARD_BLOCK_MAX + 1] = { 0 };

	mock_reset(&m);
	em2874_init(&dev, &mock_ops, &m, 0);
	CHECK(em2874_init_bridge(&dev) == 0);
	mock_clear_log(&m);
	/* ATR を受け取る前は、送らない。 */
	CHECK(em2874_card_write(&dev, blk, 5) == -EINVAL);
	CHECK(m.calls == 0);

	setup_ready(&m, &dev);
	mock_clear_log(&m);
	CHECK(em2874_card_write(&dev, blk, EM2874_CARD_BLOCK_MIN - 1) == -EINVAL);
	CHECK(em2874_card_write(&dev, blk, EM2874_CARD_BLOCK_MAX + 1) == -EINVAL);
	CHECK(em2874_card_write(&dev, NULL, 5) == -EINVAL);
	CHECK(m.calls == 0);
}

static void test_card_exchange_splits_buffer_by_64(void)
{
	struct mock m;
	struct em2874 dev;
	u8 req[70];
	u8 out[EM2874_CARD_BLOCK_MAX];
	u8 len = sizeof(out);
	unsigned int i, writes = 0, reads = 0;

	setup_ready(&m, &dev);
	mock_clear_log(&m);
	for (i = 0; i < sizeof(req); i++)
		req[i] = (u8)i;
	/* 観測した最大の応答 (65 バイト) は 64 バイトと 1 バイトで読む。 */
	for (i = 0; i < 65; i++)
		m.card_rx[i] = (u8)(0x80 + i);
	m.card_rx[2] = 61; /* LEN。NAD、PCB、LEN と LRC の 4 バイトを足して 65 バイト */
	m.card_len = 65;
	CHECK(em2874_card_write(&dev, req, sizeof(req)) == 0);
	/* ログは LOG_MAX 件までしか記録しない。超えたときは、記録外を読まずに戻る (転送が増える回帰も、ここで失敗にする) */
	CHECK(m.calls <= LOG_MAX);
	if (m.calls > LOG_MAX)
		return;
	for (i = 0; i < m.calls; i++) {
		if (m.log[i].request != EM2874_REQ_CARD_BUF)
			continue;
		if (m.log[i].request_type == EM2874_REQ_OUT) {
			CHECK(m.log[i].index == (writes ? 0x0240 : 0x0200));
			CHECK(m.log[i].len == (writes ? 6 : 64));
			/* 各チャンクの中身も、要求の該当位置と、全バイト一致する */
			CHECK(!memcmp(m.log[i].data, req + (writes ? 64 : 0), writes ? 6 : 64));
			writes++;
		} else {
			CHECK(m.log[i].index == (reads ? 64 : 0));
			CHECK(m.log[i].len == (reads ? 1 : 64));
			reads++;
		}
	}
	CHECK(writes == 2 && reads == 2);
	{
		const int r = em2874_card_read(&dev, out, &len);

		CHECK(r == 0);
		CHECK(len == 65);
		/* 読み出しの失敗や長さの誤りのときは、出力バイトを比較しない */
		if (r == 0 && len == 65)
			for (i = 0; i < 65; i++)
				CHECK(out[i] == (i == 2 ? 61 : (u8)(0x80 + i))); /* i == 2 は LEN */
	}
}

static void test_card_exchange_failures_clear_response(void)
{
	struct mock m;
	struct em2874 dev;
	static const u8 req[] = { 0x00, 0xc1, 0x01, 0xfe, 0x3e };
	bool ready = true;

	/* 応答の長さが 0 */
	setup_ready(&m, &dev);
	m.card_len = 0;
	CHECK(em2874_card_write(&dev, req, sizeof(req)) == -EPROTO);
	CHECK(em2874_card_rx_ready(&dev, &ready) == 0 && !ready);
	/* 準備完了は残る (T=1 の再送で続けられる)。 */
	CHECK(dev.card.ready);

	/* 応答の長さが容量を超える */
	setup_ready(&m, &dev);
	m.card_len = EM2874_CARD_BLOCK_MAX + 1;
	CHECK(em2874_card_write(&dev, req, sizeof(req)) == -EMSGSIZE);
	CHECK(em2874_card_rx_ready(&dev, &ready) == 0 && !ready);
	CHECK(dev.card.ready);

	/* 完了しない */
	setup_ready(&m, &dev);
	m.st70_n = 0;
	m.st70[0] = 5;
	m.st70[1] = 4;
	m.st70_n = 2;
	m.st70_pos = 0;
	CHECK(em2874_card_write(&dev, req, sizeof(req)) == -ETIMEDOUT);
	CHECK(em2874_card_rx_ready(&dev, &ready) == 0 && !ready);
	CHECK(dev.card.ready);

	/* カードの異常 (0x70 が 0)。準備完了を落とし、次はリセットからやり直す。 */
	setup_ready(&m, &dev);
	m.st70[0] = 5;
	m.st70[1] = 0;
	m.st70_n = 2;
	m.st70_pos = 0;
	CHECK(em2874_card_write(&dev, req, sizeof(req)) == -EIO);
	CHECK(!dev.card.ready);
	CHECK(em2874_card_write(&dev, req, sizeof(req)) == -EINVAL);
}

static void test_card_exchange_transfer_failure_at_each_step(void)
{
	struct mock m;
	struct em2874 dev;
	static const u8 req[] = { 0x00, 0xc1, 0x01, 0xfe, 0x3e };
	unsigned int i;
	bool ready = true;

	for (i = 0; i < 10; i++) {
		setup_ready(&m, &dev);
		mock_clear_log(&m);
		m.st70[0] = 5;
		m.st70[1] = 4;
		m.st70[2] = 5;
		m.st70_n = 3;
		m.st70_pos = 0;
		m.card_len = 5;
		m.fail_at = (int)i;
		m.fail_ret = -EPIPE;
		CHECK(em2874_card_write(&dev, req, sizeof(req)) == -EPIPE);
		/* 失敗した転送の次へ進まず、応答を残さない。 */
		CHECK(m.calls == i + 1);
		CHECK(em2874_card_rx_ready(&dev, &ready) == 0 && !ready);
	}
}

static void test_card_old_response_is_not_mixed(void)
{
	struct mock m;
	struct em2874 dev;
	static const u8 req[] = { 0x00, 0xc1, 0x01, 0xfe, 0x3e };
	u8 part[4];
	u8 len = 4;

	setup_ready(&m, &dev);
	/* ATR を読み残したまま次のブロックを送ると、ATR の残りを応答へ混ぜない。 */
	CHECK(dev.card.rx_len == 13 && dev.card.rx_pos == 0);
	m.card_len = 5;
	memcpy(m.card_rx, "\x00\xe1\x01\xfe\x1e", 5);
	CHECK(em2874_card_write(&dev, req, sizeof(req)) == 0);
	CHECK(dev.card.rx_len == 5 && dev.card.rx_pos == 0);
	/* 読み出しは、容量に収めて分けられる。 */
	CHECK(em2874_card_read(&dev, part, &len) == 0 && len == 4 && part[0] == 0x00 && part[3] == 0xfe);
	len = 4;
	CHECK(em2874_card_read(&dev, part, &len) == 0 && len == 1 && part[0] == 0x1e);
	len = 4;
	CHECK(em2874_card_read(&dev, part, &len) == 0 && len == 0);
}

static void test_card_write_respects_caller_deadline(void)
{
	struct mock m;
	struct em2874 dev;
	static const u8 req[] = { 0x00, 0xc1, 0x01, 0xfe, 0x3e };

	setup_ready(&m, &dev);
	mock_clear_log(&m);
	/* 呼び出し側の期限が過ぎていれば、転送せずに -ETIMEDOUT */
	em2874_set_deadline(&dev, m.now);
	CHECK(em2874_card_write(&dev, req, sizeof(req)) == -ETIMEDOUT);
	CHECK(m.calls == 0);
}

static void test_card_write_invalid_length_clears_unread_response(void)
{
	struct mock m;
	struct em2874 dev;
	static const u8 req[] = { 0x00, 0xc1, 0x01, 0xfe, 0x3e };
	u8 out[4];
	u8 len = sizeof(out);

	setup_ready(&m, &dev);
	memcpy(m.card_rx, "\x00\xe1\x01\xfe\x1e", 5); /* LEN が 1 の完全なブロック */
	m.card_len = 5;
	CHECK(em2874_card_write(&dev, req, sizeof(req)) == 0);
	CHECK(dev.card.rx_len == 5);
	/* 長さ不正で断るときも、前の応答の読み残しを消す。残すと、次の READ が前の応答を返す。 */
	CHECK(em2874_card_write(&dev, req, EM2874_CARD_BLOCK_MIN - 1) == -EINVAL);
	CHECK(dev.card.rx_len == 0 && dev.card.rx_pos == 0);
	CHECK(em2874_card_read(&dev, out, &len) == 0 && len == 0);
}

static void test_card_write_short_deadline_leaves_no_busy(void)
{
	struct mock m;
	struct em2874 dev;
	static const u8 req[] = { 0x00, 0xc1, 0x01, 0xfe, 0x3e };
	unsigned int i;

	setup_ready(&m, &dev);
	mock_clear_log(&m);
	/* 開始の待ち (30 ms) が収まらない期限では、BUSY (0x80) を書く前に断る。書くと 0x80 が残り、次の操作が止まる。 */
	em2874_set_deadline(&dev, m.now + EM2874_CARD_START_WAIT_MS - 10);
	CHECK(em2874_card_write(&dev, req, sizeof(req)) == -ETIMEDOUT);
	CHECK(m.calls <= LOG_MAX);
	for (i = 0; i < m.calls && i < LOG_MAX; i++)
		CHECK(!(m.log[i].request_type == EM2874_REQ_OUT && m.log[i].request == EM2874_REQ_REG &&
			m.log[i].index == EM2874_REG_CARD_STATUS));
}

/* 1 バイトの ATR は、TS と T0 がそろわないため、リセットの成功にしない。 */
static void test_card_reset_short_atr_fails(void)
{
	struct mock m;
	struct em2874 dev;

	mock_reset(&m);
	em2874_init(&dev, &mock_ops, &m, 0);
	m.card_rx[0] = 0x3b;
	m.card_len = 1;
	CHECK(em2874_init_bridge(&dev) == 0);
	CHECK(em2874_card_reset(&dev) == -EPROTO);
	CHECK(!dev.card.ready && dev.card.rx_len == 0);
}

/* 開始の待ち (30 ms) は、BUSY の書き込みの後で、LEN の書き込みの前に入る。順序が入れ替わると、応答が入る前に完了と見える。 */
static void test_card_write_start_wait_is_between_busy_and_len(void)
{
	struct mock m;
	struct em2874 dev;
	static const u8 req[] = { 0x00, 0xc1, 0x01, 0xfe, 0x3e };
	unsigned int i, busy = LOG_MAX, len = LOG_MAX, waits = 0;

	setup_ready(&m, &dev);
	mock_clear_log(&m);
	memcpy(m.card_rx, "\x00\xe1\x01\xfe\x1e", 5); /* LEN が 1 の完全なブロック */
	m.card_len = 5;
	CHECK(em2874_card_write(&dev, req, sizeof(req)) == 0);
	CHECK(m.calls <= LOG_MAX);
	for (i = 0; i < m.calls && i < LOG_MAX; i++) {
		if (m.log[i].request_type == EM2874_REQ_OUT && m.log[i].request == EM2874_REQ_REG &&
		    m.log[i].index == EM2874_REG_CARD_STATUS && m.log[i].data[0] == EM2874_CARD_STATUS_BUSY)
			busy = i;
		if (m.log[i].request_type == EM2874_REQ_OUT && m.log[i].request == EM2874_REQ_REG &&
		    m.log[i].index == EM2874_REG_CARD_LEN)
			len = i;
	}
	CHECK(busy < LOG_MAX && len < LOG_MAX && busy < len);
	for (i = 0; i < m.sleep_n && i < SLEEP_MAX; i++)
		if (m.sleeps[i] == EM2874_CARD_START_WAIT_MS) {
			waits++;
			/* 待機を始めた時点で、BUSY は書き込み済みで、LEN はまだ */
			CHECK(m.sleep_at[i] == busy + 1 && m.sleep_at[i] <= len);
		}
	CHECK(waits == 1);

	/* 4 バイト (NAD、PCB、LEN、LRC) に満たない応答は成功にせず、受信バッファを空にする */
	m.card_len = EM2874_CARD_BLOCK_MIN - 1;
	CHECK(em2874_card_write(&dev, req, sizeof(req)) == -EPROTO);
	CHECK(dev.card.rx_len == 0 && dev.card.rx_pos == 0);
	/* LEN が情報 1 バイトを示すのに 4 バイトで切れた応答 (5 バイト必要) は、成功にしない */
	memcpy(m.card_rx, "\x00\xe1\x01\xfe", 4);
	m.card_len = 4;
	CHECK(em2874_card_write(&dev, req, sizeof(req)) == -EPROTO);
	CHECK(dev.card.rx_len == 0 && dev.card.rx_pos == 0);
	/* 同じ応答が 5 バイトそろえば成功 */
	memcpy(m.card_rx, "\x00\xe1\x01\xfe\x1e", 5);
	m.card_len = 5;
	CHECK(em2874_card_write(&dev, req, sizeof(req)) == 0);
}

int main(void)
{
	test_replay_boot_and_atr();
	test_replay_i2c();
	test_replay_ts_start_and_stop();
	test_init_chip_id_mismatch();
	test_init_failure_stops_and_leaves_not_ready();
	test_init_clears_previous_card_state();
	test_shutdown_continues_after_failure();
	test_shutdown_stops_on_disconnect();
	test_ts_enable_requires_init_but_disable_does_not();
	test_gpio_cannot_be_written_directly();
	test_short_transfer_is_error();
	test_gpio_record_invalidated_on_failed_write();
	test_disconnect_discards_everything();
	test_deadline_bounds_transfers();
	test_invalid_arguments();
	test_i2c_nack_is_enxio_and_data_not_returned();
	test_i2c_never_done_times_out();
	test_i2c_request_selects_stop();
	test_i2c_transfer_failure_skips_status_poll();
	test_card_reset_requires_init();
	test_card_reset_error_status_is_eio();
	test_card_reset_atr_timeout();
	test_card_success_rechecks_deadline();
	test_card_status_read_retries_once();
	test_i2c_done_rechecks_deadline();
	test_card_reset_length_errors();
	test_card_reset_discards_old_response();
	test_card_exchange_flow();
	test_card_exchange_requires_reset_and_valid_length();
	test_card_exchange_splits_buffer_by_64();
	test_card_exchange_failures_clear_response();
	test_card_exchange_transfer_failure_at_each_step();
	test_card_old_response_is_not_mixed();
	test_card_write_respects_caller_deadline();
	test_card_write_invalid_length_clears_unread_response();
	test_card_write_short_deadline_leaves_no_busy();
	test_card_reset_short_atr_fails();
	test_card_write_start_wait_is_between_busy_and_len();
	printf("em2874_test: %d checks, %d failures\n", checks, fails);
	return fails ? 1 : 0;
}
