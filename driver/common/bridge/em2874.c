// SPDX-License-Identifier: GPL-2.0-only
/*
 * em2874.c - Empia EM2874 (慶安 KTV-FSUSB2N / KTV-FSPCIE) のブリッジ共通層
 *
 * 要求の形と手順の根拠は em2874.h を参照。内蔵カードは em2874_card.c。
 */
#include "em2874.h"
#include "em2874_internal.h"

/* 保持している状態をすべて捨てる。再接続後の機器へ、前の機器の状態を適用しないため。 */
void em2874_discard_state(struct em2874 *dev)
{
	dev->bridge_ready = false;
	dev->gpio_valid = false;
	dev->gpio = 0;
	memset(&dev->card, 0, sizeof(dev->card));
}

void em2874_init(struct em2874 *dev, const struct em2874_ops *ops, void *priv, u32 timeout_ms)
{
	memset(dev, 0, sizeof(*dev));
	dev->ops = ops;
	dev->priv = priv;
	dev->timeout_ms = timeout_ms ? timeout_ms : EM2874_DEFAULT_TIMEOUT_MS;
	dev->deadline_ms = ~(u64)0;
	dev->available = true;
}

void em2874_set_available(struct em2874 *dev, bool available)
{
	dev->available = available;
	if (!available)
		em2874_discard_state(dev);
}

void em2874_set_deadline(struct em2874 *dev, u64 deadline_ms)
{
	dev->deadline_ms = deadline_ms;
}

bool em2874_ops_valid(const struct em2874 *dev)
{
	return dev && dev->ops && dev->ops->control && dev->ops->now_ms && dev->ops->msleep;
}

int em2874_op_deadline(struct em2874 *dev, u32 default_ms, u64 *deadline)
{
	if (dev->deadline_ms != ~(u64)0) {
		*deadline = dev->deadline_ms;
		return 0;
	}
	*deadline = dev->ops->now_ms(dev->priv) + default_ms;
	return 0;
}

/* 1 回の転送に使う待ち時間。操作全体の期限が近いときは、残りの時間で切る。 */
static int em2874_transfer_timeout(struct em2874 *dev, u64 deadline, u32 *timeout_ms)
{
	u32 timeout = dev->timeout_ms;

	if (deadline != ~(u64)0) {
		u64 now = dev->ops->now_ms(dev->priv);
		u64 remaining;

		if (now >= deadline)
			return -ETIMEDOUT;
		remaining = deadline - now;
		if (remaining < timeout)
			timeout = (u32)remaining;
	}
	if (!timeout)
		return -ETIMEDOUT;
	*timeout_ms = timeout;
	return 0;
}

int em2874_transfer(struct em2874 *dev, u64 deadline, u8 request_type, u8 request, u16 value,
		    u16 index, void *buf, u16 len)
{
	u32 timeout_ms;
	int ret;

	if (!em2874_ops_valid(dev) || !buf || !len)
		return -EINVAL;
	if (!dev->available)
		return -ENODEV;
	ret = em2874_transfer_timeout(dev, deadline, &timeout_ms);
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
			em2874_set_available(dev, false);
		return ret;
	}
	/* 短い転送を成功として扱うと、読み出した値の一部が古いまま残る。 */
	if (ret != len)
		return -EIO;
	/*
	 * 転送を始めたときは期限内でも、完了が期限の後に返ることがある。期限後の完了を成功にすると、
	 * 呼び出し側 (カードの応答の読み出し) が、期限を過ぎた結果を確定する。
	 */
	if (deadline != ~(u64)0 && dev->ops->now_ms(dev->priv) >= deadline)
		return -ETIMEDOUT;
	return 0;
}

int em2874_reg_read_dl(struct em2874 *dev, u64 deadline, u16 reg, u8 *value)
{
	u8 buf = 0;
	int ret;

	if (!value)
		return -EINVAL;
	ret = em2874_transfer(dev, deadline, EM2874_REQ_IN, EM2874_REQ_REG, 0, reg, &buf, 1);
	if (ret)
		return ret;
	*value = buf;
	return 0;
}

int em2874_reg_write_dl(struct em2874 *dev, u64 deadline, u16 reg, u8 value)
{
	int ret;

	ret = em2874_transfer(dev, deadline, EM2874_REQ_OUT, EM2874_REQ_REG, 0, reg, &value, 1);
	if (reg == EM2874_REG_GPIO) {
		/*
		 * タイムアウトや短い転送では、機器が書き込みを適用したか分からない。記録を残すと、実際の値と
		 * 食い違うため、次の書き込みの成功まで、記録を無効にする。
		 */
		dev->gpio_valid = !ret;
		if (!ret)
			dev->gpio = value;
	}
	return ret;
}

int em2874_reg_read(struct em2874 *dev, u16 reg, u8 *value)
{
	return em2874_reg_read_dl(dev, dev->deadline_ms, reg, value);
}

int em2874_reg_write(struct em2874 *dev, u16 reg, u8 value)
{
	/* GPIO は、観測した遷移の列 (初期化、カードのリセット、終了) だけが書く。冒頭の理由を参照。 */
	if (reg == EM2874_REG_GPIO)
		return -EINVAL;
	return em2874_reg_write_dl(dev, dev->deadline_ms, reg, value);
}

/* 完了 (0x00) まで、レジスター 0x05 を読む。観測では、2 回以内に完了した。 */
static int em2874_i2c_wait_done(struct em2874 *dev, u64 deadline)
{
	for (;;) {
		u8 status;
		int ret = em2874_reg_read_dl(dev, deadline, EM2874_REG_I2C_STATUS, &status);

		if (ret)
			return ret;
		if (status == EM2874_I2C_DONE) {
			/* 最後の転送の確認の後に中断されて期限を過ぎたときは、成功にしない (NACK は、期限にかかわらず機器の応答として返す) */
			if (dev->ops->now_ms(dev->priv) >= deadline)
				return -ETIMEDOUT;
			return 0;
		}
		if (status == EM2874_I2C_NACK)
			return -ENXIO;
		if (dev->ops->now_ms(dev->priv) >= deadline)
			return -ETIMEDOUT;
	}
}

static int em2874_i2c_check(const struct em2874 *dev, u8 addr, const void *data, u16 len)
{
	if (!em2874_ops_valid(dev) || !data || !len || len > EM2874_I2C_MAX_LEN)
		return -EINVAL;
	/* 8 ビット表記の下位ビットは読み書きの向きで、観測した宛先はすべて 0。未観測の値は断る。 */
	if (addr & 1)
		return -EINVAL;
	return 0;
}

int em2874_i2c_write(struct em2874 *dev, u8 addr, const u8 *data, u16 len, bool stop)
{
	u8 buf[EM2874_I2C_MAX_LEN];
	u64 deadline;
	int ret;

	ret = em2874_i2c_check(dev, addr, data, len);
	if (ret)
		return ret;
	ret = em2874_op_deadline(dev, EM2874_I2C_DEFAULT_DEADLINE_MS, &deadline);
	if (ret)
		return ret;
	memcpy(buf, data, len);
	ret = em2874_transfer(dev, deadline, EM2874_REQ_OUT,
			      stop ? EM2874_REQ_I2C_STOP : EM2874_REQ_I2C_NOSTOP, 0, addr, buf, len);
	if (ret)
		return ret;
	return em2874_i2c_wait_done(dev, deadline);
}

int em2874_i2c_read(struct em2874 *dev, u8 addr, u8 *data, u16 len)
{
	u8 buf[EM2874_I2C_MAX_LEN];
	u64 deadline;
	int ret;

	ret = em2874_i2c_check(dev, addr, data, len);
	if (ret)
		return ret;
	ret = em2874_op_deadline(dev, EM2874_I2C_DEFAULT_DEADLINE_MS, &deadline);
	if (ret)
		return ret;
	ret = em2874_transfer(dev, deadline, EM2874_REQ_IN, EM2874_REQ_I2C_STOP, 0, addr, buf, len);
	if (ret)
		return ret;
	/* 宛先が応答しなかったとき (NACK) は、読み出した値が無効なため、呼び出し側へ渡さない。 */
	ret = em2874_i2c_wait_done(dev, deadline);
	if (ret)
		return ret;
	memcpy(data, buf, len);
	return 0;
}

struct em2874_reg_step {
	u8 reg;
	u8 value;
};

/*
 * 観測した初期化の書き込み (チップ ID の確認の後)。GPIO (0x80) は ff、fe、3e の順。
 * 各レジスターの意味は確認していないため、値の再現だけを扱う。
 */
static const struct em2874_reg_step em2874_init_steps[] = {
	{ EM2874_REG_GPIO, 0xff }, { 0x0c, 0x10 }, { 0x12, 0x27 }, { EM2874_REG_GPIO, 0xfe },
	{ EM2874_REG_CARD_CTRL0, 0x00 }, { 0x13, 0x10 }, { 0x10, 0x00 }, { 0x11, 0x11 },
	{ 0x28, 0x01 }, { 0x29, 0xff }, { 0x2a, 0x01 }, { 0x2b, 0xff },
	{ 0x1c, 0x00 }, { 0x1d, 0x00 }, { 0x1e, 0x00 }, { 0x1f, 0x00 }, { 0x1b, 0x00 },
	{ 0x5e, 0x80 }, { EM2874_REG_TS_CTRL, EM2874_TS_DISABLE }, { EM2874_REG_GPIO, 0x3e },
};

/* 観測した終了の書き込み。0x5f の 2 回目の書き込みも、観測した列のまま再現する。 */
static const struct em2874_reg_step em2874_shutdown_steps[] = {
	{ EM2874_REG_TS_CTRL, EM2874_TS_DISABLE }, { EM2874_REG_GPIO, 0xfe },
	{ EM2874_REG_TS_CTRL, EM2874_TS_DISABLE }, { EM2874_REG_GPIO, 0xff },
	{ EM2874_REG_CARD_CTRL0, 0x00 }, { 0x0c, 0x00 },
};

int em2874_init_bridge(struct em2874 *dev)
{
	u8 v;
	unsigned int i;
	int ret;

	if (!em2874_ops_valid(dev))
		return -EINVAL;
	/* 途中の失敗で、初期化が済んだ状態が残らないように、先に落としておく。 */
	dev->bridge_ready = false;
	memset(&dev->card, 0, sizeof(dev->card));

	ret = em2874_reg_read_dl(dev, dev->deadline_ms, EM2874_REG_CHIP_ID, &v);
	if (ret)
		return ret;
	if (v != EM2874_CHIP_ID_EM2874) {
		EM2874_LOG(dev, EM2874_LOG_ERR, "em2874: unexpected chip id 0x%02x\n", v);
		return -EPROTO;
	}
	/* 観測した順序では、0x0c、0x0b を読んでから書き込みへ進む。読み出しの影響は未確認のため、順序を再現する。 */
	ret = em2874_reg_read_dl(dev, dev->deadline_ms, 0x0c, &v);
	if (ret)
		return ret;
	ret = em2874_reg_read_dl(dev, dev->deadline_ms, 0x0b, &v);
	if (ret)
		return ret;
	for (i = 0; i < sizeof(em2874_init_steps) / sizeof(em2874_init_steps[0]); i++) {
		ret = em2874_reg_write_dl(dev, dev->deadline_ms, em2874_init_steps[i].reg,
					  em2874_init_steps[i].value);
		if (ret) {
			EM2874_LOG(dev, EM2874_LOG_ERR, "em2874: init step %u failed (%d)\n", i, ret);
			/*
			 * 機器が受理した書き込み (0x0c の 0x10 など) を残したまま戻ると、呼び出し側は bridge_ready が偽のため
			 * 終了の列を送らない。接続が残っているときだけ、観測した終了の列を試し、元のエラーを返す。
			 * チップ ID の確認までの失敗は、書き込み前のため、ここへ来ない。
			 */
			if (ret != -ENODEV && dev->available)
				(void)em2874_shutdown(dev);
			return ret;
		}
	}
	dev->bridge_ready = true;
	return 0;
}

int em2874_shutdown(struct em2874 *dev)
{
	unsigned int i;
	int first_error = 0;

	if (!em2874_ops_valid(dev))
		return -EINVAL;
	/*
	 * 停止は、操作の成否にかかわらず、先に停止済みとして記録する。投入だけを、成功を確認してから記録する
	 * (原著者の電源の設計と同じ非対称。AGENTS.md の「調査の進め方」)。
	 */
	dev->bridge_ready = false;
	memset(&dev->card, 0, sizeof(dev->card));
	if (!dev->available)
		return -ENODEV;
	for (i = 0; i < sizeof(em2874_shutdown_steps) / sizeof(em2874_shutdown_steps[0]); i++) {
		int ret = em2874_reg_write_dl(dev, dev->deadline_ms, em2874_shutdown_steps[i].reg,
					      em2874_shutdown_steps[i].value);

		if (ret && !first_error)
			first_error = ret;
		/* 切断のときは、以後の書き込みを転送しても失敗する。 */
		if (ret == -ENODEV)
			break;
	}
	return first_error;
}

int em2874_ts_enable(struct em2874 *dev, bool enable)
{
	if (!em2874_ops_valid(dev))
		return -EINVAL;
	/* 切断の後は、初期化前 (-EINVAL) と区別できるよう、先に -ENODEV を返す */
	if (enable && !dev->available)
		return -ENODEV;
	/* 開始は、初期化の後でなければ、受信の前提 (GPIO、カードの順序) が整っていない。停止は、いつでも行える。 */
	if (enable && !dev->bridge_ready)
		return -EINVAL;
	return em2874_reg_write_dl(dev, dev->deadline_ms, EM2874_REG_TS_CTRL,
				   enable ? EM2874_TS_ENABLE : EM2874_TS_DISABLE);
}
