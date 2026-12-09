// SPDX-License-Identifier: GPL-2.0-only
/*
 * r828d.c - Rafael Micro R828D (Astrometa T2hybrid、DVB-C / ISDB-C 受信) の共通層
 *
 * 手順の根拠と確認できた範囲は r828d.h を参照。周波数帯の表と PLL の計算は、
 * Linux カーネルの drivers/media/tuners/r820t.c (GPL-2.0) の freq_ranges と r820t_set_pll から取った。
 */
#include "r828d.h"

#define R828D_LOG(dev, level, ...)                                                     \
	do {                                                                           \
		if ((dev)->ops->log)                                                   \
			(dev)->ops->log((dev)->priv, (level), __VA_ARGS__);            \
	} while (0)

/* 周波数帯の表。値は Linux の r820t.c (v6.12) の freq_ranges による。 */
struct r828d_freq_range {
	u16 start_mhz; /* この帯の開始周波数 (LO の MHz) */
	u8 open_d; /* レジスタ 0x17 のビット 3 */
	u8 rf_mux_ploy; /* レジスタ 0x1a のビット 7:6 と 1:0 */
	u8 tf_c; /* レジスタ 0x1b */
	u8 xtal_cap20p; /* レジスタ 0x10 のビット 1:0 (20 pF 設定時) */
};

/*
 * 採取で、公式の書き込みと一致を確認できた帯は、添字 8 (90 MHz〜)、11 (120 MHz〜)、
 * 17 (310 MHz〜)、18 (450 MHz〜)、19 (588 MHz〜)、20 (650 MHz〜)。他の帯は、Linux の表の値のまま。
 */
static const struct r828d_freq_range freq_ranges[] = {
	{ 0, 0x08, 0x02, 0xdf, 0x02 },   { 50, 0x08, 0x02, 0xbe, 0x02 },
	{ 55, 0x08, 0x02, 0x8b, 0x02 },  { 60, 0x08, 0x02, 0x7b, 0x02 },
	{ 65, 0x08, 0x02, 0x69, 0x02 },  { 70, 0x08, 0x02, 0x58, 0x02 },
	{ 75, 0x00, 0x02, 0x44, 0x02 },  { 80, 0x00, 0x02, 0x44, 0x02 },
	{ 90, 0x00, 0x02, 0x34, 0x01 },  { 100, 0x00, 0x02, 0x34, 0x01 },
	{ 110, 0x00, 0x02, 0x24, 0x01 }, { 120, 0x00, 0x02, 0x24, 0x01 },
	{ 140, 0x00, 0x02, 0x14, 0x01 }, { 180, 0x00, 0x02, 0x13, 0x00 },
	{ 220, 0x00, 0x02, 0x13, 0x00 }, { 250, 0x00, 0x02, 0x11, 0x00 },
	{ 280, 0x00, 0x02, 0x00, 0x00 }, { 310, 0x00, 0x41, 0x00, 0x00 },
	{ 450, 0x00, 0x41, 0x00, 0x00 }, { 588, 0x00, 0x40, 0x00, 0x00 },
	{ 650, 0x00, 0x40, 0x00, 0x00 },
};

#define R828D_NUM_RANGES (sizeof(freq_ranges) / sizeof(freq_ranges[0]))

/* PLL の VCO の範囲 (kHz)。Linux の r820t_set_pll と同じ。 */
#define R828D_VCO_MIN_KHZ 1770000U
#define R828D_VCO_MAX_KHZ (R828D_VCO_MIN_KHZ * 2)

/* 公式の待ち時間 (採取の間隔から) */
#define R828D_PLL_SETTLE_MS 10U
/* ロック確認は、続けて 3 回読む。採取の間隔は約 0.4 ミリ秒で、転送の時間だけ。待機は入れない。 */
#define R828D_PLL_CONFIRM_READS 3
#define R828D_PLL_LOCK_TRIES 2
#define R828D_AGC_SETTLE_MS 250U

void r828d_init_struct(struct r828d *dev, const struct r828d_ops *ops, void *priv)
{
	memset(dev, 0, sizeof(*dev));
	dev->ops = ops;
	dev->priv = priv;
	dev->deadline_ms = ~(u64)0;
	dev->available = true;
}

void r828d_set_available(struct r828d *dev, bool available)
{
	dev->available = available;
	if (!available) {
		/* 再接続後の機器へ、前の機器のレジスタ値を適用しない。 */
		dev->state_valid = false;
		dev->has_lock = false;
		memset(dev->shadow, 0, sizeof(dev->shadow));
		dev->imr_gain = 0;
		dev->imr_phase = 0;
	}
}

void r828d_set_deadline(struct r828d *dev, u64 deadline_ms)
{
	dev->deadline_ms = deadline_ms;
}

int r828d_import_state(struct r828d *dev, const u8 shadow[R828D_NUM_REGS], u8 imr_gain,
		       u8 imr_phase)
{
	if (!dev || !shadow || (imr_gain & 0xc0) || (imr_phase & 0xc0))
		return -EINVAL;
	if (!dev->available)
		return -ENODEV;
	memcpy(&dev->shadow[R828D_SHADOW_START], shadow, R828D_NUM_REGS);
	dev->imr_gain = imr_gain;
	dev->imr_phase = imr_phase;
	dev->state_valid = true;
	dev->has_lock = false;
	return 0;
}

static u8 r828d_bitrev8(u8 v)
{
	v = (u8)(((v & 0xf0) >> 4) | ((v & 0x0f) << 4));
	v = (u8)(((v & 0xcc) >> 2) | ((v & 0x33) << 2));
	v = (u8)(((v & 0xaa) >> 1) | ((v & 0x55) << 1));
	return v;
}

int r828d_plan(u32 freq_khz, struct r828d_plan *plan)
{
	u32 lo;
	u32 pll_ref = R828D_XTAL_KHZ;
	u32 mix_div = 2;
	u32 vco, nint, fra;
	u32 div_num = 0;
	u16 sdm = 0;
	u32 n_sdm = 2;
	unsigned int i;
	bool found = false;

	if (!plan || !freq_khz)
		return -EINVAL;
	memset(plan, 0, sizeof(*plan));
	/*
	 * 分周比 2 でも、LO が VCO の上限の半分以上なら範囲外。32 ビットの加算と乗算の折り返しで、
	 * 範囲外の周波数が VCO の範囲に入って受理されないよう、先に 64 ビットで判定する。
	 */
	if ((u64)freq_khz + R828D_IF_KHZ >= R828D_VCO_MAX_KHZ / 2)
		return -ERANGE;
	lo = freq_khz + R828D_IF_KHZ;
	plan->lo_khz = lo;

	for (i = 0; i + 1 < R828D_NUM_RANGES; i++) {
		if (lo / 1000 < freq_ranges[i + 1].start_mhz)
			break;
	}
	plan->range_index = i;
	plan->open_d = freq_ranges[i].open_d;
	plan->rf_mux_ploy = freq_ranges[i].rf_mux_ploy;
	plan->tf_c = freq_ranges[i].tf_c;
	plan->xtal_cap = freq_ranges[i].xtal_cap20p;

	while (mix_div <= 64) {
		if (lo * mix_div >= R828D_VCO_MIN_KHZ && lo * mix_div < R828D_VCO_MAX_KHZ) {
			u32 div_buf = mix_div;

			while (div_buf > 2) {
				div_buf >>= 1;
				div_num++;
			}
			found = true;
			break;
		}
		mix_div <<= 1;
	}
	if (!found)
		return -ERANGE;

	vco = lo * mix_div;
	nint = vco / (2 * pll_ref);
	fra = vco - 2 * pll_ref * nint;

	/* 境界スパーの回避 (Linux の r820t_set_pll と同じ) */
	if (fra < pll_ref / 64) {
		fra = 0;
	} else if (fra > pll_ref * 127 / 64) {
		fra = 0;
		nint++;
	} else if (fra > pll_ref * 127 / 128 && fra < pll_ref) {
		fra = pll_ref * 127 / 128;
	} else if (fra > pll_ref && fra < pll_ref * 129 / 128) {
		fra = pll_ref * 129 / 128;
	}

	{
		u32 ni = (nint - 13) / 4;
		u32 si = nint - 4 * ni - 13;

		if (nint < 13 || ni > 0x3f)
			return -ERANGE;
		plan->reg14 = (u8)(ni + (si << 6));
	}
	plan->sdm_off = !fra;

	while (fra > 1) {
		if (fra > 2 * pll_ref / n_sdm) {
			sdm = (u16)(sdm + 32768 / (n_sdm / 2));
			fra -= 2 * pll_ref / n_sdm;
			if (n_sdm >= 0x8000)
				break;
		}
		n_sdm <<= 1;
	}
	plan->sdm = sdm;
	plan->div_num = (u8)div_num;
	plan->low_band = freq_khz < R828D_LOW_BAND_BELOW_KHZ;
	plan->cable1 = freq_khz < R828D_CABLE1_BELOW_KHZ;
	return 0;
}

/* 操作全体の期限を過ぎていないか。 */
static int r828d_check_deadline(struct r828d *dev, unsigned int ahead_ms)
{
	if (dev->deadline_ms != ~(u64)0 && dev->ops->now_ms) {
		u64 now = dev->ops->now_ms(dev->priv);

		if (now >= dev->deadline_ms || dev->deadline_ms - now < ahead_ms)
			return -ETIMEDOUT;
	}
	return 0;
}

static int r828d_sleep(struct r828d *dev, unsigned int ms)
{
	int ret = r828d_check_deadline(dev, ms);

	if (ret)
		return ret;
	if (dev->ops->msleep)
		dev->ops->msleep(dev->priv, ms);
	return 0;
}

static int r828d_write(struct r828d *dev, u8 reg, const u8 *data, u16 len)
{
	unsigned int i;
	int ret;

	ret = r828d_check_deadline(dev, 0);
	if (ret)
		return ret;
	ret = dev->ops->write(dev->priv, reg, data, len);
	if (ret) {
		if (ret == -ENODEV) {
			r828d_set_available(dev, false);
		} else {
			/*
			 * タイムアウトや短い転送のように、機器が書き込みを適用したか分からない失敗では、シャドウと
			 * チップの値が食い違う可能性がある。シャドウは、次の選局で未変更のビットとレジスタ 0x10 の
			 * 書き戻しに使うため、状態を無効にして、初期化からやり直させる (期限切れは、機器へ書く前の
			 * 中断で、シャドウはチップと一致しているため、ここへは来ない)。
			 */
			dev->state_valid = false;
			dev->has_lock = false;
		}
		return ret;
	}
	for (i = 0; i < len; i++) {
		unsigned int r = (unsigned int)reg + i;

		if (r >= R828D_SHADOW_START && r < R828D_SHADOW_START + R828D_NUM_REGS)
			dev->shadow[r] = data[i];
	}
	return 0;
}

static int r828d_write_reg(struct r828d *dev, u8 reg, u8 val)
{
	return r828d_write(dev, reg, &val, 1);
}

/* シャドウの値のうち mask のビットだけを val へ置き換えて書く。 */
static int r828d_write_mask(struct r828d *dev, u8 reg, u8 val, u8 mask)
{
	return r828d_write_reg(dev, reg, (u8)((dev->shadow[reg] & ~mask) | (val & mask)));
}

static int r828d_read(struct r828d *dev, enum r828d_read_kind kind, u8 *data, u16 len)
{
	unsigned int i;
	int ret;

	ret = r828d_check_deadline(dev, 0);
	if (ret)
		return ret;
	ret = dev->ops->read(dev->priv, kind, data, len);
	if (ret) {
		if (ret == -ENODEV)
			r828d_set_available(dev, false);
		return ret;
	}
	/* チップはビットの並びを逆にして返す。 */
	for (i = 0; i < len; i++)
		data[i] = r828d_bitrev8(data[i]);
	return 0;
}

/* PLL のロックを、続けて R828D_PLL_CONFIRM_READS 回の読み出しで確かめる。 */
static int r828d_wait_pll_lock(struct r828d *dev, bool *locked)
{
	int attempt;

	*locked = false;
	for (attempt = 0; attempt < R828D_PLL_LOCK_TRIES; attempt++) {
		bool all = true;
		int i;
		int ret = r828d_sleep(dev, R828D_PLL_SETTLE_MS);

		if (ret)
			return ret;
		for (i = 0; i < R828D_PLL_CONFIRM_READS; i++) {
			u8 data[3];

			ret = r828d_read(dev, R828D_READ_LOCK, data, sizeof(data));
			if (ret)
				return ret;
			if (!(data[2] & 0x40)) {
				all = false;
				break;
			}
		}
		if (all) {
			*locked = true;
			return 0;
		}
	}
	return 0;
}

#define STEP(expr)                                                                     \
	do {                                                                           \
		ret = (expr);                                                          \
		if (ret)                                                               \
			goto out;                                                      \
	} while (0)

enum init_type {
	INIT_WRITE, /* a = レジスタ、b = 長さ、data = 値 */
	INIT_IMR_GAIN, /* レジスタ 0x08 の下位 6 ビットを、初期化用の IMR の値へ */
	INIT_IMR_PHASE, /* レジスタ 0x09 の下位 6 ビットを、初期化用の IMR の値へ */
	INIT_SLEEP, /* a = ミリ秒 */
	INIT_READ, /* a = 長さ、b = 回数 (読み出しの種類は長さで決まる) */
};

struct init_step {
	u8 type;
	u8 a;
	u8 b;
	u8 data[15];
};

/* 初期化と校正の列。公式の採取 5 本で、書き込みと読み出しの並びが同じで、違いは IMR の 2 レジスタだけだった。 */
static const struct init_step init_steps[] = {
	{ INIT_WRITE, 0x05, 15, { 0x83, 0x32, 0x75, 0xc0, 0x40, 0xe6, 0x6c, 0xf5, 0x53, 0x75, 0x78, 0x6c, 0x40, 0x80, 0x00 } },
	{ INIT_WRITE, 0x14, 12, { 0x0f, 0x00, 0xc0, 0xb0, 0x48, 0xcc, 0x60, 0x00, 0x54, 0xa6, 0x4a, 0xc0 } },
	{ INIT_WRITE, 0x05, 1, { 0xa3 } },
	{ INIT_WRITE, 0x07, 1, { 0x65 } },
	{ INIT_WRITE, 0x0a, 1, { 0xef } },
	{ INIT_WRITE, 0x0b, 1, { 0x60 } },
	{ INIT_WRITE, 0x0c, 1, { 0x6b } },
	{ INIT_WRITE, 0x0f, 1, { 0x70 } },
	{ INIT_WRITE, 0x18, 1, { 0x58 } },
	{ INIT_WRITE, 0x1c, 1, { 0x56 } },
	{ INIT_WRITE, 0x1e, 1, { 0xca } },
	{ INIT_WRITE, 0x06, 1, { 0x12 } },
	{ INIT_WRITE, 0x07, 1, { 0x60 } },
	{ INIT_WRITE, 0x18, 1, { 0x79 } },
	{ INIT_WRITE, 0x19, 1, { 0xcc } },
	{ INIT_WRITE, 0x1f, 1, { 0xc3 } },
	{ INIT_WRITE, 0x17, 1, { 0xb0 } },
	{ INIT_WRITE, 0x1a, 1, { 0x61 } },
	{ INIT_WRITE, 0x1b, 1, { 0x00 } },
	{ INIT_WRITE, 0x10, 1, { 0x6c } },
	{ INIT_IMR_GAIN, 0, 0, { 0 } },
	{ INIT_IMR_PHASE, 0, 0, { 0 } },
	{ INIT_WRITE, 0x10, 1, { 0x6c } },
	{ INIT_WRITE, 0x1a, 1, { 0x61 } },
	{ INIT_WRITE, 0x12, 1, { 0x60 } },
	{ INIT_READ, 4, 1, { 0 } }, /* R828D_READ_VCO_PROBE_4 */
	{ INIT_READ, 1, 1, { 0 } }, /* R828D_READ_VCO_PROBE_1 */
	{ INIT_WRITE, 0x10, 1, { 0x2c } },
	{ INIT_WRITE, 0x14, 1, { 0x8d } },
	{ INIT_WRITE, 0x12, 1, { 0x60 } },
	{ INIT_WRITE, 0x16, 1, { 0xbf } },
	{ INIT_WRITE, 0x15, 1, { 0xc8 } },
	{ INIT_SLEEP, 10, 0, { 0 } },
	{ INIT_READ, 3, 3, { 0 } }, /* R828D_READ_LOCK */
	{ INIT_WRITE, 0x1a, 1, { 0x69 } },
	{ INIT_WRITE, 0x0b, 1, { 0x0f } },
	{ INIT_WRITE, 0x0c, 1, { 0x60 } },
	{ INIT_WRITE, 0x0a, 1, { 0xff } },
	{ INIT_WRITE, 0x1e, 1, { 0x8a } },
	{ INIT_WRITE, 0x0a, 1, { 0xf0 } },
	{ INIT_WRITE, 0x0c, 1, { 0x60 } },
	{ INIT_SLEEP, 16, 0, { 0 } },
	{ INIT_READ, 2, 6, { 0 } }, /* R828D_READ_CAL */
	{ INIT_WRITE, 0x0b, 1, { 0x00 } },
	{ INIT_WRITE, 0x0a, 1, { 0xf0 } },
	{ INIT_SLEEP, 16, 0, { 0 } },
	{ INIT_READ, 2, 6, { 0 } }, /* R828D_READ_CAL */
	{ INIT_WRITE, 0x0a, 1, { 0xfd } },
	{ INIT_SLEEP, 16, 0, { 0 } },
	{ INIT_READ, 2, 6, { 0 } }, /* R828D_READ_CAL */
	{ INIT_WRITE, 0x0a, 1, { 0xf0 } },
	{ INIT_SLEEP, 16, 0, { 0 } },
	{ INIT_READ, 2, 6, { 0 } }, /* R828D_READ_CAL */
	{ INIT_WRITE, 0x0a, 1, { 0xf1 } },
	{ INIT_SLEEP, 16, 0, { 0 } },
	{ INIT_READ, 2, 6, { 0 } }, /* R828D_READ_CAL */
	{ INIT_WRITE, 0x0a, 1, { 0xf2 } },
	{ INIT_SLEEP, 16, 0, { 0 } },
	{ INIT_READ, 2, 6, { 0 } }, /* R828D_READ_CAL */
	{ INIT_WRITE, 0x0a, 1, { 0xf3 } },
	{ INIT_SLEEP, 16, 0, { 0 } },
	{ INIT_READ, 2, 6, { 0 } }, /* R828D_READ_CAL */
	{ INIT_WRITE, 0x0a, 1, { 0xf4 } },
	{ INIT_SLEEP, 16, 0, { 0 } },
	{ INIT_READ, 2, 6, { 0 } }, /* R828D_READ_CAL */
	{ INIT_WRITE, 0x0a, 1, { 0xf5 } },
	{ INIT_SLEEP, 16, 0, { 0 } },
	{ INIT_READ, 2, 6, { 0 } }, /* R828D_READ_CAL */
	{ INIT_WRITE, 0x0a, 1, { 0xf6 } },
	{ INIT_SLEEP, 16, 0, { 0 } },
	{ INIT_READ, 2, 6, { 0 } }, /* R828D_READ_CAL */
	{ INIT_WRITE, 0x0a, 1, { 0xf7 } },
	{ INIT_SLEEP, 16, 0, { 0 } },
	{ INIT_READ, 2, 6, { 0 } }, /* R828D_READ_CAL */
	{ INIT_WRITE, 0x0a, 1, { 0xf8 } },
	{ INIT_SLEEP, 16, 0, { 0 } },
	{ INIT_READ, 2, 6, { 0 } }, /* R828D_READ_CAL */
	{ INIT_WRITE, 0x0a, 1, { 0xf9 } },
	{ INIT_SLEEP, 16, 0, { 0 } },
	{ INIT_READ, 2, 6, { 0 } }, /* R828D_READ_CAL */
	{ INIT_WRITE, 0x0a, 1, { 0xfa } },
	{ INIT_SLEEP, 16, 0, { 0 } },
	{ INIT_READ, 2, 6, { 0 } }, /* R828D_READ_CAL */
	{ INIT_WRITE, 0x05, 15, { 0x83, 0x32, 0x75, 0xc0, 0x40, 0xe6, 0x6c, 0xf5, 0x53, 0x75, 0x78, 0x6c, 0x40, 0x80, 0x00 } },
	{ INIT_WRITE, 0x14, 12, { 0x0f, 0x00, 0xc0, 0xb0, 0x48, 0xcc, 0x60, 0x00, 0x54, 0xa6, 0x4a, 0xc0 } },
};

static int r828d_init_read(struct r828d *dev, u8 len, bool *all_locked)
{
	enum r828d_read_kind kind;
	u8 data[4];
	int ret;

	switch (len) {
	case 4:
		kind = R828D_READ_VCO_PROBE_4;
		break;
	case 1:
		kind = R828D_READ_VCO_PROBE_1;
		break;
	case 3:
		kind = R828D_READ_LOCK;
		break;
	default:
		kind = R828D_READ_CAL;
		break;
	}
	ret = r828d_read(dev, kind, data, len);
	if (ret)
		return ret;
	/* PLL のロックだけは、確認する。ほかの読み出しの値は使わない (読み出しは公式の列の再現)。 */
	if (kind == R828D_READ_LOCK && !(data[2] & 0x40))
		*all_locked = false;
	return 0;
}

int r828d_set_imr(struct r828d *dev, u8 imr_gain, u8 imr_phase)
{
	if (!dev || (imr_gain & 0xc0) || (imr_phase & 0xc0))
		return -EINVAL;
	dev->imr_gain = imr_gain;
	dev->imr_phase = imr_phase;
	return 0;
}

int r828d_init(struct r828d *dev, u8 init_imr_gain, u8 init_imr_phase)
{
	unsigned int i;
	int ret = 0;

	if (!dev || !dev->ops || !dev->ops->write || !dev->ops->read || (init_imr_gain & 0xc0) ||
	    (init_imr_phase & 0xc0))
		return -EINVAL;
	if (!dev->available)
		return -ENODEV;

	dev->state_valid = false;
	dev->has_lock = false;
	memset(dev->shadow, 0, sizeof(dev->shadow));

	for (i = 0; i < sizeof(init_steps) / sizeof(init_steps[0]); i++) {
		const struct init_step *st = &init_steps[i];
		bool all_locked = true;
		unsigned int n;

		switch (st->type) {
		case INIT_WRITE:
			STEP(r828d_write(dev, st->a, st->data, st->b));
			break;
		case INIT_IMR_GAIN:
			STEP(r828d_write_mask(dev, 0x08, init_imr_gain, 0x3f));
			break;
		case INIT_IMR_PHASE:
			STEP(r828d_write_mask(dev, 0x09, init_imr_phase, 0x3f));
			break;
		case INIT_SLEEP:
			STEP(r828d_sleep(dev, st->a));
			break;
		default:
			for (n = 0; n < st->b; n++)
				STEP(r828d_init_read(dev, st->a, &all_locked));
			if (!all_locked) {
				R828D_LOG(dev, R828D_LOG_ERR, "r828d: PLL did not lock during init\n");
				ret = -ENOLCK;
				goto out;
			}
			break;
		}
	}
out:
	/* 途中で止まったチップの状態は、選局に使えない。state_valid は、冒頭で false にしてあり、成功したときだけ true にする。 */
	if (ret)
		return ret;
	dev->state_valid = true;
	return 0;
}

int r828d_tune(struct r828d *dev, u32 freq_khz)
{
	struct r828d_plan p;
	static const u8 reg0_tail[4] = { 0x30, 0xa8, 0x00, 0x00 };
	u8 reg0_block[5];
	u8 probe[4];
	bool locked;
	int ret;

	if (!dev || !dev->ops || !dev->ops->write || !dev->ops->read)
		return -EINVAL;
	if (!dev->available)
		return -ENODEV;
	if (!dev->state_valid)
		return -ENXIO;
	/* 選局の要求を受けた時点で、前回のロックは無効。範囲外でプランを作れずに戻る場合も含む。 */
	dev->has_lock = false;
	ret = r828d_plan(freq_khz, &p);
	if (ret)
		return ret;

	/*
	 * 前半: 公式は、選局のたびに、レジスタを書き直す。初期化の直後 (チップが初期値の状態) と、選局を
	 * 繰り返した後の状態の両方で、公式の書き込みと一致するよう、マスク書き込み (値の一部のビットだけ置き換える)
	 * と、シャドウ値の書き戻しを使っている。値を省略して書き込みを飛ばすと、公式と異なる更新順序になるため、
	 * そのまま再現する。
	 */
	STEP(r828d_write_mask(dev, 0x0b, 0x00, 0x60));
	STEP(r828d_write_mask(dev, 0x0a, 0x09, 0x0f));
	STEP(r828d_write_reg(dev, 0x0b, 0x06));
	STEP(r828d_write_reg(dev, 0x07, 0x75));
	STEP(r828d_write_reg(dev, 0x06, dev->shadow[0x06]));
	STEP(r828d_write_mask(dev, 0x1e, 0x00, 0x40));
	STEP(r828d_write_reg(dev, 0x05, dev->shadow[0x05]));
	STEP(r828d_write_reg(dev, 0x1f, 0xc0));
	STEP(r828d_write_reg(dev, 0x0f, 0x78));
	STEP(r828d_write_mask(dev, 0x19, 0x20, 0x20));
	STEP(r828d_write_reg(dev, 0x0c, 0xf1));
	STEP(r828d_write_reg(dev, 0x13, 0x0e));

	/* 周波数帯の設定 (Linux の r820t_set_mux に相当) */
	STEP(r828d_write_reg(dev, 0x17, (u8)((0xb0 & ~0x08) | p.open_d)));
	STEP(r828d_write_mask(dev, 0x1a, p.rf_mux_ploy, 0xc3));
	STEP(r828d_write_reg(dev, 0x1b, p.tf_c));
	STEP(r828d_write_mask(dev, 0x10, (u8)(p.xtal_cap | 0x08), 0x0b));
	STEP(r828d_write_mask(dev, 0x08, dev->imr_gain, 0x3f));
	STEP(r828d_write_mask(dev, 0x09, dev->imr_phase, 0x3f));

	/*
	 * レジスタ 0x10 のビット 3 とビット 0。公式は、ここで 93 MHz だけビット 3 を残し、ビット 0 を落とす
	 * (129 MHz 以上は両方を落とす)。理由は未確認で、低い帯の判定は暫定の境界による。
	 */
	STEP(r828d_write_mask(dev, 0x10, p.low_band ? 0x08 : 0x00, 0x09));
	STEP(r828d_write_reg(dev, 0x10, dev->shadow[0x10]));

	/* PLL (Linux の r820t_set_pll に相当) */
	STEP(r828d_write_mask(dev, 0x1a, 0x00, 0x0c));
	STEP(r828d_write_reg(dev, 0x12, 0x60));
	/* 公式は PLL の設定の前に、4 バイトと 1 バイトを読む。Linux の VCO の微調整 (R828D では使わない) に当たる。 */
	STEP(r828d_read(dev, R828D_READ_VCO_PROBE_4, probe, 4));
	STEP(r828d_read(dev, R828D_READ_VCO_PROBE_1, probe, 1));
	STEP(r828d_write_mask(dev, 0x10, (u8)(p.div_num << 5), 0xe0));
	STEP(r828d_write_reg(dev, 0x14, p.reg14));
	STEP(r828d_write_reg(dev, 0x12, (u8)(0x60 | (p.sdm_off ? 0x08 : 0x00))));
	STEP(r828d_write_reg(dev, 0x16, (u8)(p.sdm >> 8)));
	STEP(r828d_write_reg(dev, 0x15, (u8)(p.sdm & 0xff)));
	STEP(r828d_wait_pll_lock(dev, &locked));
	if (!locked) {
		R828D_LOG(dev, R828D_LOG_ERR, "r828d: PLL did not lock at %u kHz\n", freq_khz);
		ret = -ENOLCK;
		goto out;
	}
	STEP(r828d_write_mask(dev, 0x1a, 0x08, 0x08));

	/* reg 0 から 5 バイト。通常は読み出し専用の領域で、意味は未確認 (先頭バイトのビット 7 は低い帯で立つ)。 */
	reg0_block[0] = p.low_band ? 0x80 : 0x00;
	memcpy(&reg0_block[1], reg0_tail, sizeof(reg0_tail));
	STEP(r828d_write(dev, 0x00, reg0_block, sizeof(reg0_block)));

	/* 入力とゲイン (Linux の r820t_sysfreq_sel に相当)。Air と Cable1 の切り替えは周波数による。 */
	STEP(r828d_write_mask(dev, 0x1d, 0xe5, 0xc7));
	STEP(r828d_write_reg(dev, 0x1c, 0x44));
	STEP(r828d_write_reg(dev, 0x0d, 0x62));
	STEP(r828d_write_reg(dev, 0x0e, 0x75));
	STEP(r828d_write_reg(dev, 0x05, p.cable1 ? 0xe3 : 0x83));
	STEP(r828d_write_reg(dev, 0x06, dev->shadow[0x06]));
	STEP(r828d_write_reg(dev, 0x11, 0x78));
	STEP(r828d_write_reg(dev, 0x17, 0xb0));
	STEP(r828d_write_reg(dev, 0x0a, R828D_TUNE_REG0A));
	STEP(r828d_write_reg(dev, 0x19, dev->shadow[0x19]));
	STEP(r828d_write_reg(dev, 0x1d, 0xcd));
	STEP(r828d_write_reg(dev, 0x1c, 0x40));
	STEP(r828d_write_reg(dev, 0x06, 0x72));
	STEP(r828d_write_mask(dev, 0x1a, 0x00, 0x20));
	STEP(r828d_write_mask(dev, 0x10, 0x00, 0x04));

	/* AGC クロックを遅くして、約 0.25 秒待ち、戻す (採取の間隔)。 */
	STEP(r828d_sleep(dev, R828D_AGC_SETTLE_MS));
	STEP(r828d_write_reg(dev, 0x1c, 0x44));
	STEP(r828d_write_reg(dev, 0x1e, 0x0e));
	STEP(r828d_write_mask(dev, 0x1a, 0x20, 0x20));
	STEP(r828d_write_mask(dev, 0x10, 0x04, 0x04));
	ret = 0;
out:
	/* PLL がロックしても、その後の書き込みや待機に失敗した選局は、完了していないため、ロック済みとして扱わない。 */
	dev->has_lock = !ret;
	return ret;
}
