// SPDX-License-Identifier: GPL-2.0-only
#include "dt295_frontend.h"

#define CHIP_CLOCK_GATES 0xf10118u
#define CHIP_PIN_A 0xf10014u
#define CHIP_PIN_B 0xf10018u
#define CHIP_UNK114 0xf10114u

#define DEMOD_ADDR 0x10u

static int demod_write(struct mb86_bridge *b, u8 reg, u8 value)
{
	u8 wbuf[2] = { reg, value };

	return mb86_i2c_transfer(b, DEMOD_ADDR, wbuf, sizeof(wbuf), NULL, 0);
}

static int demod_read(struct mb86_bridge *b, u8 reg, u8 *buf, unsigned int len)
{
	return mb86_i2c_transfer(b, DEMOD_ADDR, &reg, 1, buf, len);
}

/* チューナーは復調器の中継 (0xFE, アドレス 0xC0) の先 */
static int tuner_write(struct mb86_bridge *b, u8 reg, u8 value)
{
	u8 wbuf[4] = { 0xfe, 0xc0, reg, value };

	return mb86_i2c_transfer(b, DEMOD_ADDR, wbuf, sizeof(wbuf), NULL, 0);
}

int mb86_dt295_board_open(struct mb86_bridge *b)
{
	static const u8 unk114[4] = { 0x80, 0x20, 0x00, 0x00 };
	static const struct {
		u32 address, value, mask;
	} i2c_prep[] = {
		{ 0xfd8010, 0x10, 0x10 },
		{ 0xfd8014, 0, 0x10 },
		{ 0xfd80b0, 1, 1 },
		{ 0xfd80c0, 0, 0xffffffff },
		{ 0xfd8ff8, 6, 0xffffffff },
		{ 0xfd8ff4, 0x10, 0xffffffff },
		{ 0xfd8fe8, 0x3c, 0xffffffff },
		{ 0xfd8fe4, 0x42, 0xffffffff },
	};
	unsigned int i;
	int ret = mb86_write_masked32(b, CHIP_CLOCK_GATES, 0xffff0000u, 0xffff0000u);

	if (!ret)
		ret = mb86_write_masked32(b, CHIP_PIN_A, 0xd0820000u, 0xffff0000u);
	if (!ret)
		ret = mb86_write_masked32(b, CHIP_PIN_B, 0x00020000u, 0xffff0000u);
	if (!ret)
		ret = mb86_write(b, CHIP_UNK114, unk114, sizeof(unk114));
	for (i = 0; !ret && i < sizeof(i2c_prep) / sizeof(i2c_prep[0]); ++i)
		ret = mb86_write_masked32(b, i2c_prep[i].address, i2c_prep[i].value, i2c_prep[i].mask);
	return ret;
}

int mb86_dt295_fe_init(struct mb86_bridge *b)
{
	int ret = demod_write(b, 0x0e, 0x71);

	if (!ret)
		ret = demod_write(b, 0x1d, 0x02);
	if (!ret)
		ret = tuner_write(b, 0x03, 0x01);
	if (!ret)
		ret = tuner_write(b, 0x05, 0x1b);
	if (!ret)
		ret = tuner_write(b, 0x08, 0x05);
	if (!ret)
		ret = demod_write(b, 0x1c, 0x20);
	return ret;
}

int mb86_dt295_fe_tune_freq(struct mb86_bridge *b, u32 freq_khz)
{
	u32 value;
	u8 band_a = 0x81, band_b = 0x1f;
	int ret;

	if (freq_khz < 90000 || freq_khz > 770000)
		return -EINVAL;
	value = (u32)(((u64)freq_khz * 64 + 500) / 1000);
	ret = demod_write(b, 0x01, 0x40);
	if (!ret)
		ret = tuner_write(b, 0x12, 0x00);
	if (!ret)
		ret = tuner_write(b, 0x0b, 0x01);
	if (!ret)
		ret = tuner_write(b, 0x10, (u8)value);
	if (!ret)
		ret = tuner_write(b, 0x11, (u8)(value >> 8));
	if (freq_khz >= 700000) {
		band_a = 0x91;
		band_b = 0x9f;
	}
	if (!ret)
		ret = tuner_write(b, 0x31, band_a);
	if (!ret)
		ret = tuner_write(b, 0x7c, band_b);
	if (!ret)
		ret = tuner_write(b, 0x12, 0x01);
	return ret;
}

int mb86_dt295_fe_tune(struct mb86_bridge *b, unsigned int channel)
{
	if (channel < 13 || channel > 52)
		return -EINVAL;
	return mb86_dt295_fe_tune_freq(b, 473143u + (channel - 13) * 6000u);
}

int mb86_dt295_fe_locked(struct mb86_bridge *b, bool *locked)
{
	u8 status = 0, agc = 0;
	int ret = demod_read(b, 0x80, &status, 1);

	if (ret)
		return ret;
	if (status & 0x28) {
		*locked = false;
		return 0;
	}
	ret = demod_read(b, 0xb0, &agc, 1);
	if (ret)
		return ret;
	*locked = (agc & 0x0f) >= 8;
	return 0;
}

int mb86_dt295_fe_signal_raw(struct mb86_bridge *b, u32 *raw)
{
	u8 data[3];
	int ret = demod_read(b, 0x8b, data, sizeof(data));

	if (ret)
		return ret;
	*raw = (u32)data[0] << 16 | (u32)data[1] << 8 | data[2];
	return 0;
}
