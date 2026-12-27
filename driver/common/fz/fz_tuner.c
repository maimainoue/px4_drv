/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * fz_tuner.c - Sony MJ111 チューナーモジュールの制御 (fz_core.h)
 *
 * I2C はベンダリクエスト 0xBD のプロキシで届ける。wIndex は 0x1800
 * 固定で、各転送のあと wValue 0x000f の読みでステータスを確認する
 * (失敗は無視する)。初期化と選局の表は fz_tables.h。
 */
#include "fz_core.h"
#include "fz_internal.h"
#include "fz_tables.h"

#define FZ_REG_GPIO_CNT 0x90014
#define FZ_REG_GPIO_OUT 0x90018
#define FZ_I2C_INDEX 0x1800

static void i2c_status(struct fz_dev *dev)
{
	u8 buf[2];

	dev->ops->control_in(dev->priv, 0xc0, FZ_REQ_I2C, 0x000f, FZ_I2C_INDEX,
			     buf, sizeof(buf), FZ_CTRL_TIMEOUT_MS);
}

int fz_i2c_write(struct fz_dev *dev, const u8 *data, size_t len)
{
	int ret;

	if (!dev->ops || !dev->ops->control_out)
		return -ENOSYS;
	ret = dev->ops->control_out(dev->priv, 0x40, FZ_REQ_I2C, 0x0000, FZ_I2C_INDEX,
				    data, len, FZ_CTRL_TIMEOUT_MS);
	i2c_status(dev);
	return ret < 0 ? ret : 0;
}

int fz_i2c_read(struct fz_dev *dev, u8 reg, u8 *data, size_t len)
{
	int ret;

	if (!dev->ops || !dev->ops->control_out || !dev->ops->control_in)
		return -ENOSYS;
	ret = dev->ops->control_out(dev->priv, 0x40, FZ_REQ_I2C, 0x0000, FZ_I2C_INDEX,
				    &reg, 1, FZ_CTRL_TIMEOUT_MS);
	if (ret < 0)
		return ret;
	i2c_status(dev);
	ret = dev->ops->control_in(dev->priv, 0xc0, FZ_REQ_I2C, 0x0000, FZ_I2C_INDEX,
				   data, len, FZ_CTRL_TIMEOUT_MS);
	i2c_status(dev);
	return ret < 0 ? ret : 0;
}

static int write_table(struct fz_dev *dev, const struct fz_i2c_row *rows, size_t count)
{
	size_t i;
	int ret;

	for (i = 0; i < count; i++) {
		ret = fz_i2c_write(dev, rows[i].data, rows[i].len);
		if (ret)
			return ret;
	}
	return 0;
}

#define WRITE_TABLE(dev, tbl) write_table((dev), (tbl), sizeof(tbl) / sizeof((tbl)[0]))

int fz_set_gpio(struct fz_dev *dev)
{
	static const u8 cnt[2] = { 0x02, 0xf4 };
	static const u8 out[2] = { 0x03, 0xff };
	int ret = fz_reg_write(dev, FZ_REG_GPIO_CNT, cnt, sizeof(cnt));

	if (ret)
		return ret;
	return fz_reg_write(dev, FZ_REG_GPIO_OUT, out, sizeof(out));
}

int fz_tuner_init(struct fz_dev *dev, u8 *reg03)
{
	u8 v = 0;
	int ret = WRITE_TABLE(dev, fz_tbl_sw_reset);

	if (ret)
		return ret;
	if (dev->ops && dev->ops->msleep)
		dev->ops->msleep(dev->priv, 50);
	ret = WRITE_TABLE(dev, fz_tbl_demod_init);
	if (ret)
		return ret;
	ret = fz_i2c_read(dev, 0x03, &v, 1);
	if (ret)
		return ret;
	if (reg03)
		*reg03 = v;
	return WRITE_TABLE(dev, fz_tbl_tuner_init);
}

/* ロック判定 (0 = ロック、1 = 未ロック、2 = 判定中) */
static int check_lock(struct fz_dev *dev)
{
	u8 r80, rb0, r96;

	if (fz_i2c_read(dev, 0x80, &r80, 1))
		return 2;
	if (fz_i2c_read(dev, 0xb0, &rb0, 1))
		return 2;
	if (fz_i2c_read(dev, 0x96, &r96, 1))
		return 2;
	if (r80 & 0x28)
		return (r80 & 0x80) ? 0 : 1;
	if ((rb0 & 0x0f) > 7)
		return (r96 & 0xe0) ? 0 : 1;
	return 2;
}

int fz_signal_strength(struct fz_dev *dev, int *strength)
{
	static const u8 regs[3] = { 0x8b, 0x8c, 0x8d };
	u32 raw = 0;
	size_t i;
	int ret;

	for (i = 0; i < 3; i++) {
		u8 b;

		ret = fz_i2c_read(dev, regs[i], &b, 1);
		if (ret)
			return ret;
		raw = (raw << 8) | b;
	}
	if (raw == 0) {
		*strength = 0;
		return 0;
	}
	for (i = 0; i < FZ_SIGNAL_TABLE_COUNT; i++) {
		if (raw < fz_signal_table[i]) {
			*strength = 100 - (int)i;
			return 0;
		}
	}
	*strength = 0;
	return 0;
}

void fz_pll_divider(int channel, u32 *freq_khz, u32 *divider)
{
	u32 freq = (u32)channel * 6000 + 395143;

	if (freq_khz)
		*freq_khz = freq;
	if (divider)
		*divider = (freq * 64 + 500) / 1000;
}

int fz_tune(struct fz_dev *dev, int channel, bool *locked, int *strength)
{
	u8 msg[64];
	u32 freq_khz, divider;
	bool is_locked = false;
	int value = 0;
	int ret, i;

	fz_pll_divider(channel, &freq_khz, &divider);
	ret = WRITE_TABLE(dev, fz_tbl_demod_wakeup);
	if (ret)
		return ret;
	ret = WRITE_TABLE(dev, fz_tbl_tuner_wakeup);
	if (ret)
		return ret;
	/* 選局前にストリーム停止を送る (公式の選局列) */
	fz_api_cmd(dev, 0x05, 0x00, 0x00, 0x00);
	fz_get_ack(dev, 500, msg, sizeof(msg));
	ret = WRITE_TABLE(dev, fz_tbl_agc_stop);
	if (ret)
		return ret;
	ret = WRITE_TABLE(dev, fz_tbl_seq_stop);
	if (ret)
		return ret;
	ret = WRITE_TABLE(dev, fz_tbl_bandwidth);
	if (ret)
		return ret;
	{
		u8 pll[6] = { 0xfe, 0xc0, 0x0d, (u8)divider, 0x0e, (u8)(divider >> 8) };

		ret = fz_i2c_write(dev, pll, sizeof(pll));
		if (ret)
			return ret;
	}
	ret = WRITE_TABLE(dev, fz_tbl_default1);
	if (ret)
		return ret;
	{
		/* 閾値は 333 MHz 未満で 0x01、以上で 0x41 */
		u8 thr[4] = { 0xfe, 0xc0, 0x80, (u8)(freq_khz >= 333000 ? 0x41 : 0x01) };

		ret = fz_i2c_write(dev, thr, sizeof(thr));
		if (ret)
			return ret;
	}
	ret = WRITE_TABLE(dev, fz_tbl_seq_start);
	if (ret)
		return ret;
	ret = WRITE_TABLE(dev, fz_tbl_sync_seq_start);
	if (ret)
		return ret;
	ret = WRITE_TABLE(dev, fz_tbl_agc_start);
	if (ret)
		return ret;
	for (i = 0; i < 20; i++) {
		int st;

		if (dev->ops && dev->ops->msleep)
			dev->ops->msleep(dev->priv, 100);
		st = check_lock(dev);
		if (st == 0) {
			is_locked = true;
			break;
		}
	}
	ret = fz_signal_strength(dev, &value);
	if (ret)
		return ret;
	ret = WRITE_TABLE(dev, fz_tbl_ts_enable);
	if (ret)
		return ret;
	if (locked)
		*locked = is_locked;
	if (strength)
		*strength = value;
	return 0;
}
