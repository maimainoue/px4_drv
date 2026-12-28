// SPDX-License-Identifier: GPL-2.0-only
/*
 * MB86 系: SoC の I2C コントローラ (0xFD8FE0 台) の直接駆動。
 * 作法は xz_board.c の xz_i2c_transfer と同じ (FZ では純正 I2C プロキシ 0xBD が boot0 状態で
 * EPIPE になるため、フロントエンドへ届くにはこの直接駆動が要る。recmb86 の FZI2CBusTransfer で実証)。
 * レジスタの値は語の最下位バイト。
 */
#include "mb86_core.h"

#define I2C_STATUS 0xfd8fe0u
#define I2C_CONTROL 0xfd8fe4u
#define I2C_DATA 0xfd8ff0u
#define I2C_TIMEOUT_MS 200u

static int reg8(struct mb86_bridge *b, u32 address, u32 *value)
{
	int ret;

	*value = 0;
	ret = mb86_read32(b, address, value);
	if (!ret)
		*value &= 0xff;
	return ret;
}

static int i2c_wait_done(struct mb86_bridge *b, u64 deadline)
{
	u32 control = 0;

	for (;;) {
		int ret = reg8(b, I2C_CONTROL, &control);

		if (ret)
			return ret;
		if (control & 1)
			return 0;
		if (b->ops->now_ms(b->priv) > deadline)
			return -ETIMEDOUT;
	}
}

static int i2c_wait_idle(struct mb86_bridge *b, u64 deadline)
{
	u32 status = 0;

	for (;;) {
		int ret = reg8(b, I2C_STATUS, &status);

		if (ret)
			return ret;
		if (!(status & 0x80))
			return 0;
		if (b->ops->now_ms(b->priv) > deadline)
			return -ETIMEDOUT;
	}
}

/* 1 バイトを送って、完了と ACK を確かめる。ACK なしは -ENXIO。 */
static int i2c_send_byte(struct mb86_bridge *b, u32 byte, u32 control, u64 deadline)
{
	u32 status = 0;
	int ret = mb86_write32(b, I2C_DATA, byte);

	if (!ret)
		ret = mb86_write32(b, I2C_CONTROL, control);
	if (!ret)
		ret = i2c_wait_done(b, deadline);
	if (!ret)
		ret = reg8(b, I2C_STATUS, &status);
	if (ret)
		return ret;
	return (status & 0x10) ? -ENXIO : 0;
}

int mb86_i2c_transfer(struct mb86_bridge *b, u8 address, const u8 *wbuf, unsigned int wlen, u8 *rbuf, unsigned int rlen)
{
	u64 deadline;
	unsigned int i;
	int ret, stop;

	if (!b || (wlen && !wbuf) || (rlen && !rbuf) || !(wlen || rlen) || wlen + rlen > 40)
		return -EINVAL;
	deadline = b->ops->now_ms(b->priv) + I2C_TIMEOUT_MS;
	ret = i2c_wait_idle(b, deadline);
	if (ret)
		return ret;
	/* 書き込み: アドレス (書き) + データ。 */
	if (wlen) {
		ret = i2c_send_byte(b, (u32)address << 1, 0x52, deadline);
		for (i = 0; !ret && i < wlen; ++i)
			ret = i2c_send_byte(b, wbuf[i], 0x52, deadline);
	}
	/* 読み出し: アドレス (読み)。書きがあったときは繰り返しの開始条件 (0x72)。最後の 1 バイトだけ NACK で終える。 */
	if (!ret && rlen) {
		ret = i2c_send_byte(b, ((u32)address << 1) | 1, wlen ? 0x72 : 0x52, deadline);
		for (i = 0; !ret && i < rlen; ++i) {
			u32 value = 0;

			ret = mb86_write32(b, I2C_CONTROL, i + 1 < rlen ? 0x5a : 0x52);
			if (!ret)
				ret = i2c_wait_done(b, deadline);
			if (!ret)
				ret = reg8(b, I2C_DATA, &value);
			if (!ret)
				rbuf[i] = (u8)value;
		}
	}
	/* 停止条件。途中の失敗の後も出す (バスを掴んだままにしない)。失敗の原因は最初のものを返す。 */
	stop = mb86_write32(b, I2C_CONTROL, 0x42);
	if (!stop)
		stop = i2c_wait_idle(b, b->ops->now_ms(b->priv) + I2C_TIMEOUT_MS);
	return ret ? ret : stop;
}
