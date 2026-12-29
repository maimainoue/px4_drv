// SPDX-License-Identifier: GPL-2.0-only
#include "xz_frontend.h"
#include "xz_fe_tables_gen.h"

#define MB86_XZ_DEMOD_TERRESTRIAL 0x18u
#define MB86_XZ_DEMOD_SATELLITE 0x19u

static int fe_send(struct mb86_bridge *b, const struct mb86_xz_fe_write *e, const u8 *data)
{
	int ret = mb86_i2c_transfer(b, e->address, data, e->length, NULL, 0);

	if (!ret)
		b->ops->msleep(b->priv, 2);
	return ret;
}

int mb86_xz_fe_init(struct mb86_bridge *b)
{
	unsigned int i;

	for (i = 0; i < MB86_XZ_FE_INIT_COUNT; ++i) {
		const struct mb86_xz_fe_write *e = &mb86_xz_fe_writes[i];
		int ret = fe_send(b, e, e->data);

		if (ret)
			return ret;
	}
	return 0;
}

int mb86_xz_fe_tune(struct mb86_bridge *b, unsigned int ch)
{
	if (ch < 13 || ch > 62)
		return -EINVAL;
	return mb86_xz_fe_tune_freq(b, 473143u + (ch - 13) * 6000u);
}

int mb86_xz_fe_tune_freq(struct mb86_bridge *b, u32 freq_khz)
{
	u32 value;
	unsigned int i;

	if (freq_khz < 470000u || freq_khz > 770000u)
		return -EINVAL;
	value = freq_khz * 64 / 1000;
	for (i = 0; i < MB86_XZ_FE_TUNE_COUNT; ++i) {
		const struct mb86_xz_fe_write *e = &mb86_xz_fe_writes[MB86_XZ_FE_INIT_COUNT + i];
		u8 data[40];
		int ret;

		memcpy(data, e->data, e->length);
		if (i == MB86_XZ_FE_FREQ_INDEX) {
			if (e->length != 10 || data[0] != 0xfe || data[6] != 0x14 || data[8] != 0x15)
				return -EINVAL;
			data[7] = (u8)value;
			data[9] = (u8)(value >> 8);
		}
		ret = fe_send(b, e, data);
		if (ret)
			return ret;
	}
	return 0;
}

static int demod_read(struct mb86_bridge *b, u8 reg, u8 *buf, unsigned int len)
{
	return mb86_i2c_transfer(b, MB86_XZ_DEMOD_TERRESTRIAL, &reg, 1, buf, len);
}

int mb86_xz_fe_locked(struct mb86_bridge *b, bool *locked)
{
	u8 status = 0, quality = 0;
	int ret = demod_read(b, 0x80, &status, 1);

	if (!ret)
		ret = demod_read(b, 0xb0, &quality, 1);
	if (ret)
		return ret;
	*locked = (status & 0x28) == 0 && (quality & 0x0f) >= 8;
	return 0;
}

int mb86_xz_fe_signal_raw(struct mb86_bridge *b, u32 *raw)
{
	u8 data[3];
	int ret = demod_read(b, 0x8b, data, sizeof(data));

	if (ret)
		return ret;
	*raw = (u32)data[0] << 16 | (u32)data[1] << 8 | data[2];
	return 0;
}

int mb86_xz_fe_sleep(struct mb86_bridge *b)
{
	static const u8 terrestrial[] = { 0x03, 0x90 };
	static const u8 satellite[] = { 0x17, 0x01 };
	int ret = mb86_i2c_transfer(b, MB86_XZ_DEMOD_TERRESTRIAL, terrestrial, sizeof(terrestrial), NULL, 0);

	if (!ret)
		ret = mb86_i2c_transfer(b, MB86_XZ_DEMOD_SATELLITE, satellite, sizeof(satellite), NULL, 0);
	return ret;
}
