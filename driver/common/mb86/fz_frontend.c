// SPDX-License-Identifier: GPL-2.0-only
/*
 * GV-MVP/FZ 系のフロントエンド制御。書き込みのたびに 2 ms 待つ (recmb86 の FZI2CWrite の作法)。
 */
#include "fz_frontend.h"

#define DEMOD_ADDR 0x18u

struct fe_row {
	u8 data[36];
	u8 len;
};

static int fe_write(struct mb86_bridge *b, const u8 *data, unsigned int len)
{
	int ret = mb86_i2c_transfer(b, DEMOD_ADDR, data, len, NULL, 0);

	if (!ret)
		b->ops->msleep(b->priv, 2);
	return ret;
}

static int fe_read(struct mb86_bridge *b, u8 reg, u8 *buf, unsigned int len)
{
	return mb86_i2c_transfer(b, DEMOD_ADDR, &reg, 1, buf, len);
}

static int write_table(struct mb86_bridge *b, const struct fe_row *rows, unsigned int count)
{
	unsigned int i;

	for (i = 0; i < count; ++i) {
		int ret = fe_write(b, rows[i].data, rows[i].len);

		if (ret)
			return ret;
	}
	return 0;
}

#define ROW(...) { { __VA_ARGS__ }, (u8)sizeof((u8[]){ __VA_ARGS__ }) }

static const struct fe_row tbl_sw_reset[] = {
	ROW(0xfe, 0xc0, 0xff),
};

static const struct fe_row tbl_demod_init[] = {
	ROW(0x03, 0x80), ROW(0x09, 0x10), ROW(0x11, 0x26), ROW(0x12, 0x0c),
	ROW(0x13, 0x2b), ROW(0x14, 0x40), ROW(0x16, 0x00), ROW(0x1c, 0x2a),
	ROW(0x1d, 0xa0), ROW(0x1e, 0xa8), ROW(0x1f, 0xa8), ROW(0x30, 0x00),
	ROW(0x31, 0x0d), ROW(0x32, 0x79), ROW(0x34, 0x0f), ROW(0x38, 0x00),
	ROW(0x39, 0x94), ROW(0x3a, 0x20), ROW(0x3b, 0x21), ROW(0x3c, 0x3f),
	ROW(0x71, 0x00), ROW(0x75, 0x28), ROW(0x76, 0x0c), ROW(0x77, 0x01),
	ROW(0x7d, 0x80), ROW(0xef, 0x01),
};

static const struct fe_row tbl_tuner_init[] = {
	ROW(0xfe, 0xc0, 0x00, 0x3f, 0x02, 0x00, 0x03, 0x48, 0x04, 0x00,
	    0x05, 0x04, 0x06, 0x10, 0x2e, 0x15, 0x30, 0x10, 0x45, 0x58,
	    0x48, 0x19, 0x52, 0x03, 0x53, 0x44, 0x6a, 0x4b, 0x76, 0x00,
	    0x78, 0x18, 0x7a, 0x17, 0x85, 0x06),
	ROW(0xfe, 0xc0, 0x01, 0x01),
};

static const struct fe_row tbl_demod_wakeup[] = { ROW(0x03, 0x80), ROW(0x1c, 0x2a) };
static const struct fe_row tbl_tuner_wakeup[] = { ROW(0xfe, 0xc0, 0x01, 0x01) };
static const struct fe_row tbl_agc_stop[] = { ROW(0x25, 0x00), ROW(0x23, 0x4d) };
static const struct fe_row tbl_seq_stop[] = { ROW(0xfe, 0xc0, 0x0f, 0x00) };
static const struct fe_row tbl_bandwidth[] = { ROW(0xfe, 0xc0, 0x0c, 0x15) };
static const struct fe_row tbl_default1[] = { ROW(0xfe, 0xc0, 0x1f, 0x87, 0x20, 0x1f, 0x21, 0x87, 0x22, 0x1f) };
static const struct fe_row tbl_seq_start[] = { ROW(0xfe, 0xc0, 0x0f, 0x01) };
static const struct fe_row tbl_sync_seq[] = { ROW(0x01, 0x40) };
static const struct fe_row tbl_agc_start[] = { ROW(0x23, 0x4c) };
static const struct fe_row tbl_ts_enable[] = { ROW(0x1e, 0x80), ROW(0x1f, 0x08) };

#define TABLE(b, t) write_table(b, t, sizeof(t) / sizeof(t[0]))

int mb86_fz_fe_init(struct mb86_bridge *b, u8 *reg03)
{
	u8 v = 0;
	int ret = TABLE(b, tbl_sw_reset);

	if (ret)
		return ret;
	b->ops->msleep(b->priv, 50);
	ret = TABLE(b, tbl_demod_init);
	if (!ret)
		ret = fe_read(b, 0x03, &v, 1);
	if (!ret)
		ret = TABLE(b, tbl_tuner_init);
	if (!ret && reg03)
		*reg03 = v;
	return ret;
}

void mb86_fz_pll_divider(unsigned int channel, u32 *freq_khz, u32 *divider)
{
	u32 freq = (u32)channel * 6000u + 395143u;

	*freq_khz = freq;
	*divider = (freq * 64u + 500u) / 1000u;
}

/* ロック判定 (0 = ロック、1 = 未ロック、2 = 判定中) */
static int check_lock(struct mb86_bridge *b, int *lock)
{
	u8 r80 = 0, rb0 = 0, r96 = 0;
	int ret = fe_read(b, 0x80, &r80, 1);

	if (!ret)
		ret = fe_read(b, 0xb0, &rb0, 1);
	if (!ret)
		ret = fe_read(b, 0x96, &r96, 1);
	if (ret)
		return ret;
	if (r80 & 0x28) {
		*lock = (r80 & 0x80) ? 0 : 1;
		return 0;
	}
	if ((rb0 & 0x0f) > 7) {
		*lock = (r96 & 0xe0) ? 0 : 1;
		return 0;
	}
	*lock = 2;
	return 0;
}

static int signal_raw(struct mb86_bridge *b, u32 *raw)
{
	static const u8 regs[3] = { 0x8b, 0x8c, 0x8d };
	unsigned int i;

	*raw = 0;
	for (i = 0; i < 3; ++i) {
		u8 v = 0;
		int ret = fe_read(b, regs[i], &v, 1);

		if (ret)
			return ret;
		*raw = (*raw << 8) | v;
	}
	return 0;
}

int mb86_fz_fe_locked(struct mb86_bridge *b, bool *locked)
{
	int lock = 2, ret = check_lock(b, &lock);

	if (ret)
		return ret;
	*locked = lock == 0;
	return 0;
}

int mb86_fz_fe_signal_raw(struct mb86_bridge *b, u32 *raw)
{
	return signal_raw(b, raw);
}

int mb86_fz_fe_tune_freq(struct mb86_bridge *b, u32 freq_khz, bool *locked, u32 *raw)
{
	u32 center, divider, channel;

	if (freq_khz < 395143u + 13u * 6000u - 3000u)
		return -EINVAL;
	channel = (freq_khz - 395143u + 3000u) / 6000u;
	if (channel < 13 || channel > 52)
		return -EINVAL;
	mb86_fz_pll_divider((unsigned int)channel, &center, &divider);
	if (freq_khz > center + 3000u || center > freq_khz + 3000u)
		return -EINVAL;
	return mb86_fz_fe_tune(b, (unsigned int)channel, locked, raw);
}

int mb86_fz_fe_tune(struct mb86_bridge *b, unsigned int channel, bool *locked, u32 *raw)
{
	u32 freq, divider;
	u8 pll[6], thr[4];
	int ret, i;

	if (channel < 13 || channel > 52)
		return -EINVAL;
	mb86_fz_pll_divider(channel, &freq, &divider);
	*locked = false;
	ret = TABLE(b, tbl_demod_wakeup);
	if (!ret)
		ret = TABLE(b, tbl_tuner_wakeup);
	if (!ret)
		ret = TABLE(b, tbl_agc_stop);
	if (!ret)
		ret = TABLE(b, tbl_seq_stop);
	if (!ret)
		ret = TABLE(b, tbl_bandwidth);
	if (ret)
		return ret;
	pll[0] = 0xfe;
	pll[1] = 0xc0;
	pll[2] = 0x0d;
	pll[3] = (u8)divider;
	pll[4] = 0x0e;
	pll[5] = (u8)(divider >> 8);
	ret = fe_write(b, pll, sizeof(pll));
	if (!ret)
		ret = TABLE(b, tbl_default1);
	if (ret)
		return ret;
	thr[0] = 0xfe;
	thr[1] = 0xc0;
	thr[2] = 0x80;
	thr[3] = freq >= 333000u ? 0x41 : 0x01;
	ret = fe_write(b, thr, sizeof(thr));
	if (!ret)
		ret = TABLE(b, tbl_seq_start);
	if (!ret)
		ret = TABLE(b, tbl_sync_seq);
	if (!ret)
		ret = TABLE(b, tbl_agc_start);
	if (ret)
		return ret;
	for (i = 0; i < 20; ++i) {
		int lock = 2;

		b->ops->msleep(b->priv, 100);
		ret = check_lock(b, &lock);
		if (ret)
			return ret;
		if (lock == 0) {
			*locked = true;
			break;
		}
	}
	ret = signal_raw(b, raw);
	if (ret)
		return ret;
	return TABLE(b, tbl_ts_enable);
}
