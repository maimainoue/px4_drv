/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * 慶安 KTV-FSUSB2N / KTV-FSPCIE の受信の手順 (driver/common/fsusb2n/fsusb2n_rx.c) の自動試験。
 *
 * 観測した I2C の列 (UHF 27ch を 5 秒録画した usbmon) と、模擬機材の上で突き合わせる。
 *   - 識別の列は、tests/em2874_observed.inc の観測と 1 件ずつ一致する (14 件)。
 *   - 選局の列は、観測した区間の制御転送の数 (430 回の I2C 書き込み × 3 = 1,290)、
 *     書き込みごとのレジスター 0x06、ゲートの対、待ちの合計 (245 ms) を確認する。
 *     表自体が観測から生成した値のため、値の突き合わせは、先頭と末尾と件数に限る。
 *   - 他のチャンネルは、recfsusb2n が書いた UHF 13、20、27、28、35、40、45、52、62ch の 9 つの観測と、
 *     Linux の表を読む独立の計算 (UHF 13〜62ch の 50 件) の両方と、チャンネルごとに変わる 5 か所の書き込みを比べる。
 * 実機の代用ではない。実機で確認した範囲は docs/20261206_fsusb2n_receiver_design.md を参照。
 *
 * build: cc -Wall -Wextra -I driver/common/bridge -I driver/common/fsusb2n tests/fsusb2n_rx_test.c \
 *            driver/common/fsusb2n/fsusb2n_rx.c driver/common/fsusb2n/fsusb2n_tuner.c driver/common/bridge/em2874.c \
 *            driver/common/bridge/em2874_card.c -o fsusb2n_rx_test
 */
#include "fsusb2n_rx.h"
#include "fsusb2n_tuner.h"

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
	/* 観測した書き込みの最長は 39 バイト (チューナーの初期レジスター)。全バイトを記録する。 */
	u8 data[40];
};

#include "em2874_observed.inc"
#include "fsusb2n_tune_observed.inc"

#define COUNT(t) ((unsigned int)(sizeof(t) / sizeof((t)[0])))
#define LOG_MAX 2048
#define SLEEP_MAX 256

struct mock {
	struct xfer log[LOG_MAX];
	unsigned int calls;
	int fail_at;
	int fail_ret;
	/* calls がこの値に達した転送の途中で、時刻を jump_ms 進める (転送が期限をまたいで完了する場合)。-1 は進めない。 */
	int jump_at;
	u32 jump_ms;
	/* 識別 */
	u8 eeprom[2];
	u8 tuner_id;
	/* 復調器の状態 (0x0a) の列。末尾の値は繰り返す。 */
	u8 states[16];
	unsigned int state_n;
	unsigned int state_pos;
	u8 last_i2c_write_addr;
	u8 last_i2c_write_first;
	u64 now;
	u32 sleeps[SLEEP_MAX];
	/* 各待ちの時点で、それまでに行った転送の数 */
	unsigned int sleep_at[SLEEP_MAX];
	unsigned int sleep_n;
	u32 sleep_sum;
};

static int mock_control(void *priv, u8 rt, u8 rq, u16 value, u16 index, void *buf, u16 len,
			u32 timeout_ms)
{
	struct mock *m = priv;
	unsigned int n = m->calls++;
	bool in = (rt & 0x80) != 0;
	u8 *p = buf;

	(void)timeout_ms;
	m->now += 1;
	if (m->jump_at >= 0 && n == (unsigned int)m->jump_at)
		m->now += m->jump_ms;
	if (n < LOG_MAX) {
		struct xfer *x = &m->log[n];

		memset(x, 0, sizeof(*x));
		x->request_type = rt;
		x->request = rq;
		x->value = value;
		x->index = index;
		x->len = len;
		if (!in)
			memcpy(x->data, buf, len < sizeof(x->data) ? len : sizeof(x->data));
	}
	if (m->fail_at >= 0 && n == (unsigned int)m->fail_at)
		return m->fail_ret;
	if (in) {
		memset(p, 0, len);
		if (rq == EM2874_REQ_REG) {
			/* チップ ID は 0x41。I2C の完了 (0x05) などは 0 */
			p[0] = index == EM2874_REG_CHIP_ID ? EM2874_CHIP_ID_EM2874 : 0;
		} else if (rq == EM2874_REQ_I2C_STOP) {
			if (index == FSUSB2N_I2C_EEPROM) {
				memcpy(p, m->eeprom, len);
			} else if (index == FSUSB2N_I2C_TUNER) {
				p[0] = m->tuner_id;
			} else if (index == FSUSB2N_I2C_DEMOD) {
				p[0] = m->states[m->state_pos < m->state_n ? m->state_pos : m->state_n - 1];
				m->state_pos++;
			}
		}
	}
	return len;
}

static u64 mock_now_ms(void *priv)
{
	return ((struct mock *)priv)->now;
}

static void mock_msleep(void *priv, u32 ms)
{
	struct mock *m = priv;

	if (m->sleep_n < SLEEP_MAX) {
		m->sleeps[m->sleep_n] = ms;
		m->sleep_at[m->sleep_n] = m->calls;
	}
	m->sleep_n++;
	m->sleep_sum += ms;
	m->now += ms;
}

static const struct em2874_ops mock_ops = {
	.control = mock_control,
	.now_ms = mock_now_ms,
	.msleep = mock_msleep,
};

static void setup(struct mock *m, struct em2874 *dev)
{
	memset(m, 0, sizeof(*m));
	m->fail_at = -1;
	m->jump_at = -1;
	m->now = 1000;
	m->eeprom[0] = 0x29;
	m->eeprom[1] = 0x00;
	m->tuner_id = 0x84;
	m->states[0] = 9;
	m->state_n = 1;
	em2874_init(dev, &mock_ops, m, 0);
	/* 初期化の済んだブリッジにする (その転送は記録しない)。 */
	em2874_init_bridge(dev);
	m->calls = 0;
	m->sleep_n = 0;
	m->sleep_sum = 0;
}

static bool same(const struct xfer *a, const struct xfer *b)
{
	/* IN 転送の応答は、模擬機材が決めるため、記録しない (向きと長さだけを比べる)。 */
	if (a->request_type != b->request_type || a->request != b->request || a->value != b->value ||
	    a->index != b->index || a->len != b->len)
		return false;
	return (a->request_type & 0x80) ||
	       !memcmp(a->data, b->data, a->len < sizeof(a->data) ? a->len : sizeof(a->data));
}

static bool is_w06(const struct xfer *x, u8 v)
{
	return x->request_type == EM2874_REQ_OUT && x->request == EM2874_REQ_REG &&
	       x->index == FSUSB2N_REG_I2C_CLOCK && x->data[0] == v;
}

static void test_identify_matches_observed(void)
{
	struct mock m;
	struct em2874 dev;
	unsigned int i;

	setup(&m, &dev);
	CHECK(fsusb2n_rx_identify(&dev) == 0);
	CHECK(m.calls == COUNT(observed_i2c));
	for (i = 0; i < COUNT(observed_i2c) && i < m.calls; i++) {
		/* index (I2C の宛先) とデータ、要求の種類を比べる。wValue は模擬機材が記録しない。 */
		CHECK(same(&m.log[i], &observed_i2c[i]));
	}
}

static void test_identify_rejects_other_units(void)
{
	struct mock m;
	struct em2874 dev;

	/* EEPROM の識別が違う個体 (KTV2 など): チューナーへ進まない */
	setup(&m, &dev);
	m.eeprom[0] = 0x3b;
	CHECK(fsusb2n_rx_identify(&dev) == -EOPNOTSUPP);
	CHECK(m.calls == 5);

	/* チューナーが違う個体: ゲートを閉じてから断る */
	setup(&m, &dev);
	m.tuner_id = 0x85;
	CHECK(fsusb2n_rx_identify(&dev) == -EOPNOTSUPP);
	CHECK(m.calls == COUNT(observed_i2c));
	CHECK(m.calls >= 2 && m.log[m.calls - 2].index == FSUSB2N_I2C_DEMOD && m.log[m.calls - 2].data[1] == 0x01);

	/* 読み出しの失敗は、そのまま返す。EEPROM の識別と見なさない。 */
	setup(&m, &dev);
	m.fail_at = 3;
	m.fail_ret = -EPIPE;
	CHECK(fsusb2n_rx_identify(&dev) == -EPIPE);
	CHECK(m.calls == 4);
}

static void test_identify_closes_gate_when_tuner_read_fails(void)
{
	struct mock m;
	struct em2874 dev;
	static const int fail_points[] = { 10, 11 };
	unsigned int k;

	/* 10 はチューナーのデータの読み出し、11 はその状態の読み出し (R02 c0)。どちらで失敗しても、ゲートを閉じる */
	for (k = 0; k < sizeof(fail_points) / sizeof(fail_points[0]); k++) {
		setup(&m, &dev);
		m.fail_at = fail_points[k];
		m.fail_ret = -EPIPE;
		CHECK(fsusb2n_rx_identify(&dev) == -EPIPE);
		/* ゲートを閉じる書き込みを試み、元のエラーを返す。 */
		CHECK(m.calls >= 2 && m.log[m.calls - 2].index == FSUSB2N_I2C_DEMOD && m.log[m.calls - 2].data[1] == 0x01);
	}
}

static void test_tune_sequence_shape(void)
{
	struct mock m;
	struct em2874 dev;
	unsigned int i, w06 = 0, gates_open = 0, gates_close = 0, tuner_writes = 0, demod_writes = 0;

	setup(&m, &dev);
	CHECK(fsusb2n_rx_tune(&dev, FSUSB2N_CHANNEL_UHF27) == 0);
	/* 観測した区間: 430 回の I2C の書き込みと、各 3 回の転送 (0x06、書き込み、完了の確認) */
	CHECK(m.calls == 1290);
	/* 転送の数が違うと、以後が記録の範囲外を読むため、ここで終える */
	if (m.calls != 1290)
		return;
	for (i = 0; i + 2 < m.calls; i += 3) {
		const struct xfer *a = &m.log[i], *b = &m.log[i + 1], *c = &m.log[i + 2];

		CHECK(is_w06(a, FSUSB2N_I2C_CLOCK_DEFAULT));
		CHECK(b->request_type == EM2874_REQ_OUT && b->request == EM2874_REQ_I2C_STOP);
		CHECK(c->request_type == EM2874_REQ_IN && c->index == EM2874_REG_I2C_STATUS);
		w06++;
		if (b->index == FSUSB2N_I2C_TUNER) {
			tuner_writes++;
			continue;
		}
		/* 復調器の初期化の途中で、1 件だけ別の宛先 (EEPROM など) へ変わった書き込みを、復調器の書き込みに数えない */
		CHECK(b->index == FSUSB2N_I2C_DEMOD);
		if (b->len == 2 && b->data[0] == FSUSB2N_DEMOD_REG_GATE && b->data[1] == 0x00)
			gates_open++;
		else if (b->len == 2 && b->data[0] == FSUSB2N_DEMOD_REG_GATE && b->data[1] == 0x01)
			gates_close++;
		else
			demod_writes++;
	}
	CHECK(w06 == 430);
	CHECK(tuner_writes == 53 && gates_open == 53 && gates_close == 53);
	CHECK(demod_writes == 271);
	/* ゲートの対: チューナーの書き込みの直前が fe 00、直後が fe 01 */
	for (i = 0; i + 8 < m.calls; i += 3) {
		if (m.log[i + 4].index == FSUSB2N_I2C_TUNER) {
			CHECK(m.log[i + 1].index == FSUSB2N_I2C_DEMOD && m.log[i + 1].len == 2 &&
			      m.log[i + 1].data[0] == FSUSB2N_DEMOD_REG_GATE && m.log[i + 1].data[1] == 0x00);
			CHECK(m.log[i + 7].index == FSUSB2N_I2C_DEMOD && m.log[i + 7].len == 2 &&
			      m.log[i + 7].data[0] == FSUSB2N_DEMOD_REG_GATE && m.log[i + 7].data[1] == 0x01);
		}
	}
	/* 先頭は、チューナーの 39 バイトの初期レジスターの書き込み (観測) */
	CHECK(m.log[4].index == FSUSB2N_I2C_TUNER && m.log[4].len == 39 && m.log[4].data[0] == 0x01 &&
	      m.log[4].data[1] == 0x08);
	/* 末尾は、復調器のレジスター 0x08 へ 0x00 (観測した初期化の最後) */
	CHECK(m.log[1288].index == FSUSB2N_I2C_DEMOD && m.log[1288].data[0] == 0x08 &&
	      m.log[1288].data[1] == 0x00);
	/* 待ちの合計: チューナーの校正と選局の待ち 240 ms と、復調器の初期化の前の 5 ms */
	CHECK(m.sleep_sum == 245);
	CHECK(m.sleep_n == 18);
	/* 待ちは、観測した転送の位置で入る (待ちを隣の書き込みへ移すと、合計と回数は同じでも、機器の動作が変わる) */
	{
		static const struct { u32 ms; unsigned int at; } expect[] = {
			{ 5, 108 }, { 5, 117 }, { 5, 126 }, { 30, 135 }, { 5, 144 }, { 5, 153 }, { 5, 162 }, { 30, 171 },
			{ 5, 180 }, { 5, 189 }, { 5, 198 }, { 30, 207 }, { 10, 252 }, { 5, 351 }, { 10, 405 }, { 60, 414 },
			{ 20, 468 }, { 5, 477 },
		};

		CHECK(m.sleep_n == COUNT(expect));
		for (i = 0; i < COUNT(expect) && i < m.sleep_n; i++)
			CHECK(m.sleeps[i] == expect[i].ms && m.sleep_at[i] == expect[i].at);
	}
}

/* 選局で、チューナー (0xc0) へ書いた列を取り出す。戻り値は件数。 */
static unsigned int tuner_writes(const struct mock *m, const struct xfer **out, unsigned int max)
{
	unsigned int i, n = 0;

	for (i = 0; i < m->calls && i < LOG_MAX; i++) {
		const struct xfer *x = &m->log[i];

		if (x->request_type == EM2874_REQ_OUT && x->request == EM2874_REQ_I2C_STOP &&
		    x->index == FSUSB2N_I2C_TUNER && n < max)
			out[n++] = x;
	}
	return n;
}

/* チャンネルごとに変わる 5 か所の位置 (fsusb2n_rx.c の STEP_*) */
#define V_EB13 33
#define V_CAL 38
#define V_EP2A 39
#define V_EP2B 41
#define V_CHAN 49

static bool is_variant_step(unsigned int i)
{
	return i == V_EB13 || i == V_CAL || i == V_EP2A || i == V_EP2B || i == V_CHAN;
}

static bool same_bytes(const struct xfer *x, const u8 *d, unsigned int len)
{
	return x->len == len && memcmp(x->data, d, len) == 0;
}

static void check_variants(const struct tune_variant *v, const struct xfer **ref, unsigned int ref_n)
{
	static struct mock m;
	struct em2874 dev;
	const struct xfer *w[64];
	unsigned int n, i;

	setup(&m, &dev);
	CHECK(fsusb2n_rx_tune(&dev, v->ch) == 0);
	n = tuner_writes(&m, w, 64);
	CHECK(n == 53 && n == ref_n);
	if (n != 53 || n != ref_n)
		return;
	CHECK(same_bytes(w[V_EB13], v->eb13, 2));
	CHECK(same_bytes(w[V_CAL], v->cal, 12));
	CHECK(same_bytes(w[V_EP2A], v->ep2a, 2));
	CHECK(same_bytes(w[V_EP2B], v->ep2b, 2));
	CHECK(same_bytes(w[V_CHAN], v->chan, 16));
	/* それ以外の書き込みは、27ch と同一 (観測した 9 つのチャンネルすべてで同一だった) */
	for (i = 0; i < n; i++) {
		if (!is_variant_step(i))
			CHECK(w[i]->len == ref[i]->len && memcmp(w[i]->data, ref[i]->data, sizeof(w[i]->data)) == 0);
	}
}

static void test_tune_variants_match_observed_channels(void)
{
	static struct mock ref_m;
	struct em2874 dev;
	const struct xfer *ref[64];
	unsigned int ref_n, i;

	/* 位置と形が観測の表と一致すること (雛形の 27ch が、パッチの位置の前提) */
	setup(&ref_m, &dev);
	CHECK(fsusb2n_rx_tune(&dev, FSUSB2N_CHANNEL_UHF27) == 0);
	ref_n = tuner_writes(&ref_m, ref, 64);
	CHECK(ref_n == 53);
	if (ref_n != 53)
		return;
	CHECK(ref[V_EB13]->len == 2 && ref[V_EB13]->data[0] == 0x1c);
	CHECK(ref[V_CAL]->len == 12 && ref[V_CAL]->data[0] == 0x05 && ref[V_CAL]->data[1] == 0x19 &&
	      ref[V_CAL]->data[2] == 0x67 && ref[V_CAL]->data[3] == 0x87);
	CHECK(ref[V_EP2A]->len == 2 && ref[V_EP2A]->data[0] == 0x04);
	CHECK(ref[V_EP2B]->len == 2 && ref[V_EP2B]->data[0] == 0x04);
	CHECK(ref[V_CHAN]->len == 16 && ref[V_CHAN]->data[0] == 0x01 && ref[V_CHAN]->data[1] == 0x08 &&
	      ref[V_CHAN]->data[2] == 0x80 && ref[V_CHAN]->data[3] == 0xc6);

	/* 観測した 9 つのチャンネル */
	for (i = 0; i < COUNT(observed_tune); i++)
		check_variants(&observed_tune[i], ref, ref_n);
	/* UHF 13〜62ch の全部 (Linux の表を読む独立の計算) */
	CHECK(COUNT(model_tune) == FSUSB2N_CHANNEL_UHF_MAX - FSUSB2N_CHANNEL_UHF_MIN + 1);
	for (i = 0; i < COUNT(model_tune); i++) {
		CHECK(model_tune[i].ch == FSUSB2N_CHANNEL_UHF_MIN + i);
		check_variants(&model_tune[i], ref, ref_n);
	}
}

static void test_tuner_calc_range_and_observed(void)
{
	struct fsusb2n_tuner_params p;
	unsigned int i, ch;

	CHECK(fsusb2n_tuner_calc(27, NULL) == -EINVAL);
	CHECK(fsusb2n_tuner_calc(12, &p) == -EOPNOTSUPP);
	CHECK(fsusb2n_tuner_calc(63, &p) == -EOPNOTSUPP);
	CHECK(fsusb2n_tuner_calc(0, &p) == -EOPNOTSUPP);
	CHECK(fsusb2n_tuner_calc(0xffffffffU, &p) == -EOPNOTSUPP);
	for (ch = FSUSB2N_CHANNEL_UHF_MIN; ch <= FSUSB2N_CHANNEL_UHF_MAX; ch++)
		CHECK(fsusb2n_tuner_calc(ch, &p) == 0);
	/* 観測した値と、構造体の各欄の対応 */
	for (i = 0; i < COUNT(observed_tune); i++) {
		const struct tune_variant *v = &observed_tune[i];

		CHECK(fsusb2n_tuner_calc(v->ch, &p) == 0);
		CHECK(p.ep2 == v->ep2a[1]);
		CHECK((v->chan[7] & 7) == p.ep5_ir);
		CHECK((v->eb13[1] & 0x7c) == p.km);
		CHECK(p.cal_pd == v->cal[4] && p.cal_div[0] == v->cal[5] && p.cal_div[1] == v->cal[6] &&
		      p.cal_div[2] == v->cal[7]);
		CHECK(p.main_pd == v->cal[8] && p.main_div[0] == v->cal[9] && p.main_div[1] == v->cal[10] &&
		      p.main_div[2] == v->cal[11]);
	}
	/* 失敗したときは、出力を書き換えない */
	memset(&p, 0xa5, sizeof(p));
	CHECK(fsusb2n_tuner_calc(12, &p) == -EOPNOTSUPP);
	CHECK(p.ep2 == 0xa5 && p.main_div[2] == 0xa5);
}

static void test_read_state_single_read(void)
{
	struct mock m;
	struct em2874 dev;
	u8 v = 0;

	setup(&m, &dev);
	m.states[0] = 7;
	m.state_n = 1;
	CHECK(fsusb2n_rx_read_state(&dev, &v) == 0);
	CHECK(v == 7);
	/* 待たず、0x06、番号の書き込みと完了の確認、読み出しと完了の確認の 5 転送 */
	CHECK(m.sleep_n == 0 && m.calls == 5);
	CHECK(fsusb2n_rx_read_state(&dev, NULL) == -EINVAL);
	CHECK(fsusb2n_rx_read_state(NULL, &v) == -EINVAL);
	setup(&m, &dev);
	m.fail_at = 1;
	m.fail_ret = -EPIPE;
	CHECK(fsusb2n_rx_read_state(&dev, &v) == -EPIPE);
}

static void test_channel_from_khz(void)
{
	unsigned int ch = 0, c;

	for (c = FSUSB2N_CHANNEL_UHF_MIN; c <= FSUSB2N_CHANNEL_UHF_MAX; c++) {
		u32 center = 473143U + 6000U * (c - FSUSB2N_CHANNEL_UHF_MIN);

		ch = 0;
		CHECK(fsusb2n_tuner_channel_from_khz(center, &ch) == 0 && ch == c);
		ch = 0;
		CHECK(fsusb2n_tuner_channel_from_khz(center + FSUSB2N_FREQ_TOLERANCE_KHZ, &ch) == 0 && ch == c);
		ch = 0;
		CHECK(fsusb2n_tuner_channel_from_khz(center - FSUSB2N_FREQ_TOLERANCE_KHZ, &ch) == 0 && ch == c);
		CHECK(fsusb2n_tuner_channel_from_khz(center + FSUSB2N_FREQ_TOLERANCE_KHZ + 1, &ch) == -EINVAL);
		CHECK(fsusb2n_tuner_channel_from_khz(center - FSUSB2N_FREQ_TOLERANCE_KHZ - 1, &ch) == -EINVAL);
	}
	CHECK(fsusb2n_tuner_channel_from_khz(557000, &ch) == 0 && ch == 27);
	CHECK(fsusb2n_tuner_channel_from_khz(0, &ch) == -EINVAL);
	CHECK(fsusb2n_tuner_channel_from_khz(0xffffffffU, &ch) == -EINVAL);
	CHECK(fsusb2n_tuner_channel_from_khz(111000, &ch) == -EINVAL);
	CHECK(fsusb2n_tuner_channel_from_khz(557143, NULL) == -EINVAL);
}

static void test_tune_refuses_without_work(void)
{
	struct mock m;
	struct em2874 dev;

	setup(&m, &dev);
	/* UHF の範囲外 (VHF、CATV を含む) は、何も転送しない。 */
	CHECK(fsusb2n_rx_tune(&dev, FSUSB2N_CHANNEL_UHF_MIN - 1) == -EOPNOTSUPP);
	CHECK(fsusb2n_rx_tune(&dev, FSUSB2N_CHANNEL_UHF_MAX + 1) == -EOPNOTSUPP);
	CHECK(fsusb2n_rx_tune(&dev, 0) == -EOPNOTSUPP);
	CHECK(fsusb2n_rx_tune(&dev, 0xffffffffU) == -EOPNOTSUPP);
	CHECK(m.calls == 0);
	/* 初期化の済んでいないブリッジへは送らない。 */
	em2874_set_available(&dev, false);
	em2874_set_available(&dev, true);
	CHECK(fsusb2n_rx_tune(&dev, FSUSB2N_CHANNEL_UHF27) == -EINVAL);
	CHECK(m.calls == 0);
}

static void test_tune_stops_at_failure(void)
{
	struct mock m;
	struct em2874 dev;
	unsigned int at;

	/* 失敗した転送の次へ進まない。復調器の初期化の途中と、チューナーの途中を含めて、間隔を空けて試す。 */
	for (at = 0; at < 1290; at += 41) {
		setup(&m, &dev);
		m.fail_at = (int)at;
		m.fail_ret = -EPIPE;
		CHECK(fsusb2n_rx_tune(&dev, FSUSB2N_CHANNEL_UHF27) == -EPIPE);
		/* チューナーの書き込み本体の失敗では、ゲートを閉じる試み (3 転送) が続く。 */
		CHECK(m.calls == at + 1 || m.calls == at + 1 + 3 || m.calls == at + 1 + 2);
		/*
		 * 失敗の後に転送が続くときは、ゲートを閉じる書き込み (復調器の fe 01) でなければならない。件数だけでは、
		 * 失敗の後に次の復調器のレジスターへ書く実装も通る。
		 */
		if (m.calls > at + 1)
			CHECK(m.log[m.calls - 2].index == FSUSB2N_I2C_DEMOD && m.log[m.calls - 2].data[0] == 0xfe &&
			      m.log[m.calls - 2].data[1] == 0x01);
	}
	/*
	 * チューナーの書き込み本体の完了の確認 (3 転送の 3 つ目) が失敗した場合は、直後に、ゲートを閉じる書き込み
	 * (0x06、fe 01、完了の確認) が続く。閉じる試みを削ると、この確認が失敗する。
	 */
	setup(&m, &dev);
	CHECK(fsusb2n_rx_tune(&dev, FSUSB2N_CHANNEL_UHF27) == 0);
	{
		struct xfer ref[1290];
		unsigned int g;

		if (m.calls != 1290)
			return;
		memcpy(ref, m.log, sizeof(ref));
		for (g = 0; g + 2 < 1290; g += 3) {
			if (ref[g + 1].index == FSUSB2N_I2C_TUNER)
				break;
		}
		CHECK(g + 2 < 1290);
		setup(&m, &dev);
		m.fail_at = (int)(g + 2);
		m.fail_ret = -EPIPE;
		CHECK(fsusb2n_rx_tune(&dev, FSUSB2N_CHANNEL_UHF27) == -EPIPE);
		CHECK(m.calls == g + 2 + 1 + 3);
		CHECK(m.log[g + 4].index == FSUSB2N_I2C_DEMOD && m.log[g + 4].data[0] == FSUSB2N_DEMOD_REG_GATE &&
		      m.log[g + 4].data[1] == 0x01);
		/* ゲートを開く書き込みの完了の確認だけが失敗した場合も、閉じる試みが続く */
		setup(&m, &dev);
		m.fail_at = 2;
		m.fail_ret = -EPIPE;
		CHECK(ref[1].index == FSUSB2N_I2C_DEMOD && ref[1].data[0] == FSUSB2N_DEMOD_REG_GATE && ref[1].data[1] == 0x00);
		CHECK(fsusb2n_rx_tune(&dev, FSUSB2N_CHANNEL_UHF27) == -EPIPE);
		CHECK(m.calls == 3 + 3);
		CHECK(m.log[4].index == FSUSB2N_I2C_DEMOD && m.log[4].data[0] == FSUSB2N_DEMOD_REG_GATE &&
		      m.log[4].data[1] == 0x01);
	}
	/* 切断では、以後を転送しない。 */
	setup(&m, &dev);
	m.fail_at = 100;
	m.fail_ret = -ENODEV;
	CHECK(fsusb2n_rx_tune(&dev, FSUSB2N_CHANNEL_UHF27) == -ENODEV);
	CHECK(m.calls == 101 && !dev.available);
}

static void test_wait_lock_follows_observed_progression(void)
{
	struct mock m;
	struct em2874 dev;
	u8 st = 0;
	static const u8 observed[] = { 2, 5, 6, 7, 8, 9 };
	unsigned int i;

	setup(&m, &dev);
	memcpy(m.states, observed, sizeof(observed));
	m.state_n = sizeof(observed);
	CHECK(fsusb2n_rx_wait_lock(&dev, 5000, &st) == 0);
	CHECK(st == 9);
	/* 毎回、約 100 ms 待ってから確認する (観測の間隔) */
	CHECK(m.sleep_n == sizeof(observed));
	for (i = 0; i < m.sleep_n; i++)
		CHECK(m.sleeps[i] == FSUSB2N_LOCK_POLL_MS);
	/* 1 回の確認は、0x06、状態のレジスター番号の書き込み (stop なし)、その完了の確認、読み出し、その完了の確認 */
	CHECK(m.calls == sizeof(observed) * 5);
	CHECK(is_w06(&m.log[0], FSUSB2N_I2C_CLOCK_DEFAULT));
	CHECK(m.log[1].request == EM2874_REQ_I2C_NOSTOP && m.log[1].index == FSUSB2N_I2C_DEMOD &&
	      m.log[1].data[0] == FSUSB2N_DEMOD_REG_STATE);
	CHECK(m.log[3].request == EM2874_REQ_I2C_STOP && m.log[3].request_type == EM2874_REQ_IN);
}

static void test_wait_lock_timeout_and_errors(void)
{
	struct mock m;
	struct em2874 dev;
	u8 st = 0;
	u64 start;

	/* 8 のまま 9 にならない: 期限で -ETIMEDOUT。最後の値を返す。 */
	setup(&m, &dev);
	m.states[0] = 8;
	m.state_n = 1;
	start = m.now;
	CHECK(fsusb2n_rx_wait_lock(&dev, 1000, &st) == -ETIMEDOUT);
	CHECK(st == 8);
	CHECK(m.now - start >= 1000 && m.now - start <= 1000 + FSUSB2N_LOCK_POLL_MS + 20);

	/* 転送の失敗は、そのまま返す。 */
	setup(&m, &dev);
	m.fail_at = 2;
	m.fail_ret = -EPIPE;
	CHECK(fsusb2n_rx_wait_lock(&dev, 1000, &st) == -EPIPE);
	CHECK(m.calls == 3);
	CHECK(fsusb2n_rx_wait_lock(NULL, 1000, &st) == -EINVAL);

	/* 期限の後に得たロックは、期限内のロックとして返さない。読み出した状態は返す。 */
	setup(&m, &dev);
	m.states[0] = 8;
	m.states[1] = 9;
	m.state_n = 2;
	/* 期限をまたぐ読み出しは、転送の層が期限後の完了として -ETIMEDOUT にする (状態は返らなくてよい) */
	CHECK(fsusb2n_rx_wait_lock(&dev, 150, &st) == -ETIMEDOUT);
	CHECK(st != 9);
	/*
	 * 期限の前に始めた状態の読み出し (1 回目の確認の 4 番目の転送) が、期限の後に完了したとき、
	 * その転送は実行され、-ETIMEDOUT を返す。ロックの状態 (9) は、期限内のロックとして返さない。
	 */
	setup(&m, &dev);
	m.states[0] = 9;
	m.state_n = 1;
	m.jump_at = 3;
	m.jump_ms = 200;
	st = 0;
	CHECK(fsusb2n_rx_wait_lock(&dev, 150, &st) == -ETIMEDOUT);
	CHECK(m.calls >= 4);
	CHECK(st != 9);
	/* 呼び出し側の期限が先に来るときは、待ちも、その期限で切る (100 ms 待ってから期限を見ない) */
	setup(&m, &dev);
	m.states[0] = 8;
	m.state_n = 1;
	start = m.now;
	em2874_set_deadline(&dev, m.now + 10);
	CHECK(fsusb2n_rx_wait_lock(&dev, 5000, &st) == -ETIMEDOUT);
	CHECK(m.sleep_n >= 1 && m.sleeps[0] <= 10);
	CHECK(m.now - start <= 10 + 5);
	CHECK(dev.deadline_ms == start + 10);
	/* 待ちは残り時間で切る。残りが 45 ms のときに、100 ms 待たない */
	setup(&m, &dev);
	m.states[0] = 8;
	m.state_n = 1;
	start = m.now;
	CHECK(fsusb2n_rx_wait_lock(&dev, 145, &st) == -ETIMEDOUT);
	CHECK(m.now - start <= 145 + 10);
	/* 期限の前のロックは成功する */
	setup(&m, &dev);
	m.states[0] = 9;
	m.state_n = 1;
	CHECK(fsusb2n_rx_wait_lock(&dev, 150, &st) == 0 && st == 9);
}

static void test_standby_matches_observed(void)
{
	struct mock m;
	struct em2874 dev;

	setup(&m, &dev);
	CHECK(fsusb2n_rx_standby(&dev) == 0);
	CHECK(m.calls == 9);
	/* ゲートを開き、チューナーのレジスター 5 へ 0xdd、ゲートを閉じる (観測した録画の終了) */
	CHECK(m.log[1].index == FSUSB2N_I2C_DEMOD && m.log[1].data[0] == 0xfe && m.log[1].data[1] == 0x00);
	CHECK(m.log[4].index == FSUSB2N_I2C_TUNER && m.log[4].len == 2 && m.log[4].data[0] == 0x05 &&
	      m.log[4].data[1] == 0xdd);
	CHECK(m.log[7].index == FSUSB2N_I2C_DEMOD && m.log[7].data[1] == 0x01);
}

int main(void)
{
	test_identify_matches_observed();
	test_identify_rejects_other_units();
	test_identify_closes_gate_when_tuner_read_fails();
	test_tune_sequence_shape();
	test_tune_variants_match_observed_channels();
	test_tuner_calc_range_and_observed();
	test_read_state_single_read();
	test_channel_from_khz();
	test_tune_refuses_without_work();
	test_tune_stops_at_failure();
	test_wait_lock_follows_observed_progression();
	test_wait_lock_timeout_and_errors();
	test_standby_matches_observed();
	printf("fsusb2n_rx_test: %d checks, %d failures\n", checks, fails);
	return fails ? 1 : 0;
}
