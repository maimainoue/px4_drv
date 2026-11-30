// SPDX-License-Identifier: GPL-2.0-only
/*
 * cx23102.c - Conexant CX23102 (Astrometa T2hybrid) のブリッジ共通層
 *
 * 要求の形と手順の根拠は cx23102.h を参照。
 */
#include "cx23102.h"

#define CX23102_LOG(dev, level, ...)                                                   \
	do {                                                                           \
		if ((dev)->ops->log)                                                   \
			(dev)->ops->log((dev)->priv, (level), __VA_ARGS__);            \
	} while (0)

/* 保持している状態をすべて捨てる。再接続後の機器へ、前の機器の状態を適用しないため。 */
static void cx23102_discard_state(struct cx23102 *dev)
{
	dev->pwr_ctl_valid = false;
	dev->pwr_ctl = 0;
	dev->gpio_valid = false;
	dev->gpio_dir = 0;
	dev->gpio_val = 0;
	dev->digital_ready = false;
}

void cx23102_init(struct cx23102 *dev, const struct cx23102_ops *ops, void *priv,
		  u32 timeout_ms)
{
	memset(dev, 0, sizeof(*dev));
	dev->ops = ops;
	dev->priv = priv;
	dev->timeout_ms = timeout_ms ? timeout_ms : CX23102_DEFAULT_TIMEOUT_MS;
	dev->deadline_ms = ~(u64)0;
	dev->available = true;
}

void cx23102_set_available(struct cx23102 *dev, bool available)
{
	dev->available = available;
	if (!available)
		cx23102_discard_state(dev);
}

void cx23102_set_deadline(struct cx23102 *dev, u64 deadline_ms)
{
	dev->deadline_ms = deadline_ms;
}

/* 1 回の転送に使う待ち時間。操作全体の期限が近いときは、残りの時間で切る。 */
static int cx23102_transfer_timeout(struct cx23102 *dev, u32 *timeout_ms)
{
	u32 timeout = dev->timeout_ms;

	if (dev->deadline_ms != ~(u64)0 && dev->ops->now_ms) {
		u64 now = dev->ops->now_ms(dev->priv);
		u64 remaining;

		if (now >= dev->deadline_ms)
			return -ETIMEDOUT;
		remaining = dev->deadline_ms - now;
		if (remaining < timeout)
			timeout = (u32)remaining;
	}
	if (!timeout)
		return -ETIMEDOUT;
	*timeout_ms = timeout;
	return 0;
}

static int cx23102_transfer(struct cx23102 *dev, u8 request_type, u8 request, u16 value,
			    u16 index, void *buf, u16 len)
{
	u32 timeout_ms;
	int ret;

	if (!dev || !dev->ops || !dev->ops->control || !buf || !len)
		return -EINVAL;
	if (!dev->available)
		return -ENODEV;
	ret = cx23102_transfer_timeout(dev, &timeout_ms);
	if (ret)
		return ret;
	ret = dev->ops->control(dev->priv, request_type, request, value, index, buf, len,
				timeout_ms);
	if (ret < 0) {
		/*
		 * 切断は、以後の要求を転送せずに断り、保持した状態を捨てる。
		 * 他のエラー (-EPIPE を含む) は、機器が回復するかを呼び出し側が判断するため、状態を残す。
		 */
		if (ret == -ENODEV)
			cx23102_set_available(dev, false);
		return ret;
	}
	/* 短い転送を成功として扱うと、読み出した値の一部が古いまま残る。 */
	if (ret != len)
		return -EIO;
	return 0;
}

static void cx23102_put_le32(u8 *p, u32 v)
{
	p[0] = (u8)v;
	p[1] = (u8)(v >> 8);
	p[2] = (u8)(v >> 16);
	p[3] = (u8)(v >> 24);
}

static u32 cx23102_get_le32(const u8 *p)
{
	return (u32)p[0] | ((u32)p[1] << 8) | ((u32)p[2] << 16) | ((u32)p[3] << 24);
}

int cx23102_reg_read(struct cx23102 *dev, u16 reg, u32 *value)
{
	u8 buf[4];
	int ret;

	if (!value)
		return -EINVAL;
	ret = cx23102_transfer(dev, CX23102_REQ_IN, CX23102_REQ_REG_READ, CX23102_REG_VALUE, reg,
			       buf, sizeof(buf));
	if (ret)
		return ret;
	*value = cx23102_get_le32(buf);
	return 0;
}

int cx23102_reg_write(struct cx23102 *dev, u16 reg, u32 value)
{
	u8 buf[4];
	int ret;

	cx23102_put_le32(buf, value);
	ret = cx23102_transfer(dev, CX23102_REQ_OUT, CX23102_REQ_REG_WRITE, CX23102_REG_VALUE, reg,
			       buf, sizeof(buf));
	if (ret) {
		/*
		 * タイムアウトや短い転送では、機器が書き込みを適用したか分からない。記録を残すと、実際に切り替わった
		 * ポートと食い違い、定期処理などが誤ったポートへ転送する。次の書き込みの成功まで、記録を無効にする。
		 */
		if (reg == CX23102_REG_PWR_CTL_EN)
			dev->pwr_ctl_valid = false;
		return ret;
	}
	if (reg == CX23102_REG_PWR_CTL_EN) {
		dev->pwr_ctl = value;
		dev->pwr_ctl_valid = true;
	}
	return 0;
}

int cx23102_gpio_write(struct cx23102 *dev, u32 dir, u32 value)
{
	u8 buf[4];
	int ret;

	/* 方向は wIndex の下位 16 ビットで渡す。 */
	if (dir > 0xffff)
		return -EINVAL;
	cx23102_put_le32(buf, value);
	ret = cx23102_transfer(dev, CX23102_REQ_OUT, CX23102_REQ_GPIO_WRITE, 0, (u16)dir, buf,
			       sizeof(buf));
	if (ret)
		return ret;
	dev->gpio_dir = dir;
	dev->gpio_val = value;
	dev->gpio_valid = true;
	return 0;
}

int cx23102_gpio_read(struct cx23102 *dev, u16 index, u32 *value)
{
	u8 buf[4];
	int ret;

	if (!value)
		return -EINVAL;
	ret = cx23102_transfer(dev, CX23102_REQ_IN, CX23102_REQ_GPIO_READ, 0, index, buf,
			       sizeof(buf));
	if (ret)
		return ret;
	*value = cx23102_get_le32(buf);
	return 0;
}

static int cx23102_i2c_check(u8 master, u8 addr, u8 sub_len, u8 speed, const void *data, u16 len)
{
	if (master > CX23102_I2C_MASTER_MAX || addr > 0x7f || sub_len > CX23102_I2C_SUBADDR_MAX_LEN ||
	    speed > CX23102_I2C_SPEED_MAX || !data || !len || len > CX23102_I2C_MAX_LEN)
		return -EINVAL;
	return 0;
}

/*
 * wValue = (addr << 9) | (speed << 4) | (sub_len << 2) | (nostop << 1) | 1
 * 採取の全 I2C 要求で、bit 0 は常に 1 だった (意味は未確認)。
 */
static u16 cx23102_i2c_value(u8 addr, u8 speed, u8 sub_len, bool nostop)
{
	return (u16)(((u16)addr << 9) | ((u16)speed << 4) | ((u16)sub_len << 2) |
		     ((u16)(nostop ? 1 : 0) << 1) | 1);
}

int cx23102_i2c_write(struct cx23102 *dev, u8 master, u8 addr, u8 sub_len, u16 sub, u8 speed,
		      bool nostop, const u8 *data, u16 len)
{
	u8 buf[CX23102_I2C_MAX_LEN];
	int ret;

	ret = cx23102_i2c_check(master, addr, sub_len, speed, data, len);
	if (ret)
		return ret;
	/* サブアドレスを使わないとき、wIndex は 0 でなければならない (採取の全要求が 0)。 */
	if (!sub_len && sub)
		return -EINVAL;
	memcpy(buf, data, len);
	return cx23102_transfer(dev, CX23102_REQ_OUT, (u8)(CX23102_REQ_I2C_WRITE_BASE + master),
				cx23102_i2c_value(addr, speed, sub_len, nostop), sub, buf, len);
}

int cx23102_i2c_read(struct cx23102 *dev, u8 master, u8 addr, u8 sub_len, u16 sub, u8 speed,
		     bool nostop, u8 *data, u16 len)
{
	int ret;

	ret = cx23102_i2c_check(master, addr, sub_len, speed, data, len);
	if (ret)
		return ret;
	if (!sub_len && sub)
		return -EINVAL;
	return cx23102_transfer(dev, CX23102_REQ_IN, (u8)(CX23102_REQ_I2C_READ_BASE + master),
				cx23102_i2c_value(addr, speed, sub_len, nostop), sub, data, len);
}

int cx23102_select_demod_port(struct cx23102 *dev)
{
	return cx23102_reg_write(dev, CX23102_REG_PWR_CTL_EN, CX23102_PWR_DEMOD_PORT);
}

int cx23102_select_tuner_port(struct cx23102 *dev)
{
	int ret;

	ret = cx23102_reg_write(dev, CX23102_REG_PWR_CTL_EN, CX23102_PWR_TUNER_PORT);
	if (ret)
		return ret;
	return cx23102_gpio_write(dev, CX23102_GPIO_DIR_DIGITAL, CX23102_GPIO_VAL_DIGITAL);
}

/* 公式が I2C マスター 0 上の補助機器へ書く値。役割は未確認 (公式の採取の再現)。 */
static int cx23102_aux_setup(struct cx23102 *dev)
{
	static const u16 subaddr_70[] = { 0x0023, 0x0043, 0x0063 };
	const u8 val_70 = 0x70;
	const u8 val_1f = 0x1f;
	const u8 val_fe = 0xfe;
	u8 dummy;
	unsigned int i;
	int ret;

	for (i = 0; i < sizeof(subaddr_70) / sizeof(subaddr_70[0]); i++) {
		ret = cx23102_i2c_write(dev, 0, CX23102_AUX_ADDR_30, 2, subaddr_70[i],
					CX23102_I2C_SPEED_OFFICIAL, false, &val_70, 1);
		if (ret)
			return ret;
	}
	/*
	 * 公式は、0x30 のレジスタ 0x0008 と 0x4c のレジスタ 0x0f を、書く前に読む。読んだ値は、
	 * 観察した 4 通り (0x18、0x1f、0x00、0x3e) のいずれでも書く値 (0x1f、0xfe) を変えなかった。
	 * 読み出しが機器の状態へ影響するかは未確認のため、公式と同じ順序で読んでから、定数を書く。
	 */
	ret = cx23102_i2c_read(dev, 0, CX23102_AUX_ADDR_30, 2, 0x0008, CX23102_I2C_SPEED_OFFICIAL,
			       false, &dummy, 1);
	if (ret)
		return ret;
	ret = cx23102_i2c_write(dev, 0, CX23102_AUX_ADDR_30, 2, 0x0008, CX23102_I2C_SPEED_OFFICIAL,
				false, &val_1f, 1);
	if (ret)
		return ret;
	ret = cx23102_i2c_read(dev, 0, CX23102_AUX_ADDR_4C, 1, 0x000f, CX23102_I2C_SPEED_OFFICIAL,
			       false, &dummy, 1);
	if (ret)
		return ret;
	return cx23102_i2c_write(dev, 0, CX23102_AUX_ADDR_4C, 1, 0x000f, CX23102_I2C_SPEED_OFFICIAL,
				 false, &val_fe, 1);
}

static int cx23102_digital_prepare_steps(struct cx23102 *dev, bool cold)
{
	int ret;

	if (cold) {
		static const u32 pwr_cold[] = {
			CX23102_PWR_COLD_STEP1, CX23102_PWR_COLD_STEP2,
			CX23102_PWR_TUNER_PORT, CX23102_PWR_TUNER_PORT,
		};
		unsigned int i;

		ret = cx23102_gpio_write(dev, CX23102_GPIO_DIR_DIGITAL, CX23102_GPIO_VAL_COLD);
		if (ret)
			return ret;
		for (i = 0; i < sizeof(pwr_cold) / sizeof(pwr_cold[0]); i++) {
			ret = cx23102_reg_write(dev, CX23102_REG_PWR_CTL_EN, pwr_cold[i]);
			if (ret)
				return ret;
		}
	} else {
		unsigned int i;

		ret = cx23102_gpio_write(dev, CX23102_GPIO_DIR_DIGITAL, CX23102_GPIO_VAL_DIGITAL);
		if (ret)
			return ret;
		/* 公式は、同じ値を 3 回書く。回数を減らさずに、順序をそのまま再現する。 */
		for (i = 0; i < 3; i++) {
			ret = cx23102_reg_write(dev, CX23102_REG_PWR_CTL_EN, CX23102_PWR_TUNER_PORT);
			if (ret)
				return ret;
		}
	}
	ret = cx23102_aux_setup(dev);
	if (ret)
		return ret;
	ret = cx23102_gpio_write(dev, CX23102_GPIO_DIR_DIGITAL, CX23102_GPIO_VAL_DIGITAL);
	if (ret)
		return ret;
	return cx23102_select_demod_port(dev);
}

int cx23102_ts_start(struct cx23102 *dev)
{
	u32 v;
	int ret;

	if (!dev)
		return -EINVAL;
	ret = cx23102_reg_write(dev, CX23102_REG_TS_CTRL0, 0x00000101);
	if (ret)
		return ret;
	ret = cx23102_reg_write(dev, CX23102_REG_TS_CTRL1, 0x00000010);
	if (ret)
		return ret;
	ret = cx23102_reg_write(dev, CX23102_REG_TS_CTRL2, 0x00bc00bc);
	if (ret)
		return ret;
	/* 公式は 0x18 を読み、他のビットを保ったまま、ビット 0 だけ立てて書く。 */
	ret = cx23102_reg_read(dev, CX23102_REG_TS_ENABLE, &v);
	if (ret)
		return ret;
	return cx23102_reg_write(dev, CX23102_REG_TS_ENABLE, v | CX23102_TS_ENABLE_BIT);
}

int cx23102_digital_prepare(struct cx23102 *dev, bool cold)
{
	int ret;

	if (!dev)
		return -EINVAL;
	/* 途中の失敗で、準備が済んだ状態が残らないように、先に落としておく。 */
	dev->digital_ready = false;
	ret = cx23102_digital_prepare_steps(dev, cold);
	if (ret) {
		CX23102_LOG(dev, CX23102_LOG_ERR, "cx23102: digital prepare failed (%d)\n", ret);
		return ret;
	}
	dev->digital_ready = true;
	return 0;
}
