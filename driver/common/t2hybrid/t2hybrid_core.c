// SPDX-License-Identifier: GPL-2.0-only
/*
 * t2hybrid_core.c - Astrometa T2hybrid の接続層
 *
 * 手順と I2C 要求のフラグの根拠は t2hybrid_core.h を参照。
 */
#include "t2hybrid_core.h"

#define PERIOD_OFFICIAL CX23102_I2C_SPEED_OFFICIAL
/* R828D の、初期値の続きの書き込みと、1 バイトの読み出しだけが使う周期 */
#define PERIOD_TUNER_CONT 5

/* --- ブリッジ --- */

static int bridge_control(void *priv, u8 request_type, u8 request, u16 value, u16 index, void *buf,
			  u16 len, u32 timeout_ms)
{
	struct t2hybrid *d = priv;

	return d->ops->control(d->priv, request_type, request, value, index, buf, len, timeout_ms);
}

static u64 bridge_now_ms(void *priv)
{
	struct t2hybrid *d = priv;

	return d->ops->now_ms(d->priv);
}

static void bridge_log(void *priv, int level, const char *fmt, ...)
{
	/* 可変引数は、上位のログへ渡さず、位置だけを残す (ホストが、必要になった時に差し替える)。 */
	(void)priv;
	(void)level;
	(void)fmt;
}

static const struct cx23102_ops bridge_ops_with_clock = { bridge_control, bridge_now_ms, bridge_log };
static const struct cx23102_ops bridge_ops_no_clock = { bridge_control, NULL, bridge_log };

/* --- チューナー (R828D) --- */

static int tuner_write(void *priv, u8 reg, const u8 *data, u16 len)
{
	struct t2hybrid *d = priv;
	u8 buf[CX23102_I2C_MAX_LEN];
	int ret;

	/* 初期値の書き込み: レジスタ 0x05 から 15 バイトは nostop 付きの 16 バイトで、続きは 12 バイトでレジスタ番号を付けない。 */
	if (reg == 0x05 && len == 15) {
		buf[0] = reg;
		memcpy(&buf[1], data, len);
		ret = cx23102_i2c_write(&d->bridge, T2HYBRID_I2C_MASTER, T2HYBRID_ADDR_R828D, 0, 0, PERIOD_OFFICIAL,
					true, buf, (u16)(len + 1));
		d->tuner_block_pending = !ret;
		d->tuner_block_next = (u8)(reg + len);
		return ret;
	}
	if (d->tuner_block_pending && reg == d->tuner_block_next && len == 12) {
		d->tuner_block_pending = false;
		memcpy(buf, data, len);
		return cx23102_i2c_write(&d->bridge, T2HYBRID_I2C_MASTER, T2HYBRID_ADDR_R828D, 0, 0, PERIOD_TUNER_CONT,
					 false, buf, len);
	}
	d->tuner_block_pending = false;
	if (len > CX23102_I2C_MAX_LEN - 1)
		return -EINVAL;
	buf[0] = reg;
	memcpy(&buf[1], data, len);
	return cx23102_i2c_write(&d->bridge, T2HYBRID_I2C_MASTER, T2HYBRID_ADDR_R828D, 0, 0, PERIOD_OFFICIAL, false,
				 buf, (u16)(len + 1));
}

static int tuner_read(void *priv, enum r828d_read_kind kind, u8 *data, u16 len)
{
	struct t2hybrid *d = priv;
	u8 period = PERIOD_OFFICIAL;
	bool nostop = false;

	d->tuner_block_pending = false;
	switch (kind) {
	case R828D_READ_VCO_PROBE_4:
		nostop = true;
		break;
	case R828D_READ_VCO_PROBE_1:
		period = PERIOD_TUNER_CONT;
		break;
	case R828D_READ_LOCK:
	case R828D_READ_CAL:
	default:
		break;
	}
	return cx23102_i2c_read(&d->bridge, T2HYBRID_I2C_MASTER, T2HYBRID_ADDR_R828D, 0, 0, period, nostop, data, len);
}

static void tuner_msleep(void *priv, unsigned int ms)
{
	struct t2hybrid *d = priv;

	if (d->ops->msleep)
		d->ops->msleep(d->priv, ms);
}

static u64 tuner_now_ms(void *priv)
{
	struct t2hybrid *d = priv;

	return d->ops->now_ms(d->priv);
}

static const struct r828d_ops tuner_ops_with_clock = { tuner_write, tuner_read, tuner_msleep, tuner_now_ms, NULL };
static const struct r828d_ops tuner_ops_no_clock = { tuner_write, tuner_read, tuner_msleep, NULL, NULL };

/* --- 復調器 (MN88473) --- */

static u8 demod_addr(u8 bank)
{
	return (u8)(T2HYBRID_ADDR_MN88473_BASE + 2 * bank);
}

static int demod_write(void *priv, u8 bank, u8 reg, const u8 *data, u16 len)
{
	struct t2hybrid *d = priv;
	u8 buf[CX23102_I2C_MAX_LEN];

	d->tuner_block_pending = false;
	if (bank >= MN88473_NUM_BANKS || len > CX23102_I2C_MAX_LEN - 1)
		return -EINVAL;
	buf[0] = reg;
	memcpy(&buf[1], data, len);
	return cx23102_i2c_write(&d->bridge, T2HYBRID_I2C_MASTER, demod_addr(bank), 0, 0, PERIOD_OFFICIAL, false, buf,
				 (u16)(len + 1));
}

static int demod_read(void *priv, u8 bank, u8 reg, u8 *data, u16 len)
{
	struct t2hybrid *d = priv;
	int ret;

	d->tuner_block_pending = false;
	if (bank >= MN88473_NUM_BANKS)
		return -EINVAL;
	/* レジスタ番号を書いてから、読む (公式の採取と同じ 2 回の転送)。 */
	ret = cx23102_i2c_write(&d->bridge, T2HYBRID_I2C_MASTER, demod_addr(bank), 0, 0, PERIOD_OFFICIAL, false, &reg, 1);
	if (ret)
		return ret;
	return cx23102_i2c_read(&d->bridge, T2HYBRID_I2C_MASTER, demod_addr(bank), 0, 0, PERIOD_OFFICIAL, false, data,
				len);
}

static const struct mn88473_ops demod_ops = { demod_write, demod_read, NULL };

/* --- 全体 --- */

void t2hybrid_init(struct t2hybrid *dev, const struct t2hybrid_ops *ops, void *priv, u32 timeout_ms)
{
	memset(dev, 0, sizeof(*dev));
	dev->ops = ops;
	dev->priv = priv;
	dev->demod_flags = T2HYBRID_DEFAULT_DEMOD_FLAGS;
	cx23102_init(&dev->bridge, ops->now_ms ? &bridge_ops_with_clock : &bridge_ops_no_clock, dev, timeout_ms);
	r828d_init_struct(&dev->tuner, ops->now_ms ? &tuner_ops_with_clock : &tuner_ops_no_clock, dev);
	mn88473_init_struct(&dev->demod, &demod_ops, dev);
}

void t2hybrid_set_available(struct t2hybrid *dev, bool available)
{
	cx23102_set_available(&dev->bridge, available);
	r828d_set_available(&dev->tuner, available);
	mn88473_set_available(&dev->demod, available);
	dev->tuner_block_pending = false;
}

void t2hybrid_set_deadline(struct t2hybrid *dev, u64 deadline_ms)
{
	cx23102_set_deadline(&dev->bridge, deadline_ms);
	r828d_set_deadline(&dev->tuner, deadline_ms);
}

/* 3 つの層のどれかが切断を返したら、残りの層の状態も捨てる。 */
static int t2hybrid_finish(struct t2hybrid *dev, int ret)
{
	if (ret == -ENODEV)
		t2hybrid_set_available(dev, false);
	return ret;
}

#define STEP(expr)                                                                     \
	do {                                                                           \
		ret = (expr);                                                          \
		if (ret)                                                               \
			goto out;                                                      \
	} while (0)

int t2hybrid_load_demod_firmware(struct t2hybrid *dev, const u8 *firmware, size_t size)
{
	int ret;

	if (!dev)
		return -EINVAL;
	STEP(cx23102_digital_prepare(&dev->bridge, true));
	STEP(mn88473_init(&dev->demod, firmware, size));
out:
	return t2hybrid_finish(dev, ret);
}

int t2hybrid_start(struct t2hybrid *dev, u32 freq_khz, u8 init_imr_gain, u8 init_imr_phase, u8 tune_imr_gain,
		   u8 tune_imr_phase)
{
	int ret;

	if (!dev)
		return -EINVAL;
	if (!dev->demod.available)
		return -ENODEV;
	if (!dev->demod.active)
		return -ENXIO;
	/*
	 * 最初の転送より前に、引数を検査する。復調器の準備とチューナーポートへの切り替えの後で失敗すると、
	 * 復調器のポートへ戻れないまま残る。無効な要求では、現在のポートと状態を変えない。
	 */
	if (init_imr_gain & 0xc0 || init_imr_phase & 0xc0 || tune_imr_gain & 0xc0 || tune_imr_phase & 0xc0)
		return -EINVAL;
	{
		struct r828d_plan plan;

		ret = r828d_plan(freq_khz, &plan);
		if (ret)
			return ret;
	}
	STEP(cx23102_digital_prepare(&dev->bridge, true));
	STEP(mn88473_prepare_tune(&dev->demod));
	STEP(cx23102_select_tuner_port(&dev->bridge));
	STEP(r828d_init(&dev->tuner, init_imr_gain, init_imr_phase));
	STEP(r828d_set_imr(&dev->tuner, tune_imr_gain, tune_imr_phase));
	STEP(r828d_tune(&dev->tuner, freq_khz));
	STEP(cx23102_select_demod_port(&dev->bridge));
	STEP(mn88473_set_dvbc(&dev->demod, dev->demod_flags));
out:
	return t2hybrid_finish(dev, ret);
}

int t2hybrid_tune(struct t2hybrid *dev, u32 freq_khz)
{
	int ret;

	if (!dev)
		return -EINVAL;
	if (!dev->demod.available)
		return -ENODEV;
	if (!dev->demod.active || !dev->tuner.state_valid)
		return -ENXIO;
	/* 範囲外の周波数は、最初の転送より前に断り、現在のポートと状態を変えない (t2hybrid_start() も同じ)。 */
	{
		struct r828d_plan plan;

		ret = r828d_plan(freq_khz, &plan);
		if (ret)
			return ret;
	}
	STEP(cx23102_digital_prepare(&dev->bridge, false));
	STEP(mn88473_prepare_tune(&dev->demod));
	STEP(cx23102_select_tuner_port(&dev->bridge));
	STEP(r828d_tune(&dev->tuner, freq_khz));
	STEP(cx23102_select_demod_port(&dev->bridge));
	STEP(mn88473_set_dvbc(&dev->demod, dev->demod_flags));
out:
	return t2hybrid_finish(dev, ret);
}

/*
 * 復調器のポートが選ばれていない間 (選局の途中や、失敗して戻れなかった後) は、復調器への転送を断る。
 * チューナーのポートのまま復調器のレジスタを読むと、I2C の要求がチューナーへ届き、選局の列を乱す。
 * 切断と未初期化のときは、断らずに、下位層が -ENODEV などを返す。
 */
static bool t2hybrid_demod_port_blocked(const struct t2hybrid *dev)
{
	return dev->demod.available && dev->bridge.available &&
	       !(dev->bridge.pwr_ctl_valid && dev->bridge.pwr_ctl == CX23102_PWR_DEMOD_PORT);
}

int t2hybrid_read_lock(struct t2hybrid *dev, bool *locked)
{
	if (!dev)
		return -EINVAL;
	if (t2hybrid_demod_port_blocked(dev))
		return -EAGAIN;
	return t2hybrid_finish(dev, mn88473_read_lock(&dev->demod, locked));
}

int t2hybrid_read_cnr(struct t2hybrid *dev, s32 *cnr_mdb)
{
	if (!dev)
		return -EINVAL;
	if (t2hybrid_demod_port_blocked(dev))
		return -EAGAIN;
	return t2hybrid_finish(dev, mn88473_read_cnr(&dev->demod, cnr_mdb));
}

int t2hybrid_poll(struct t2hybrid *dev, struct mn88473_poll *out)
{
	if (!dev || !out)
		return -EINVAL;
	/* チューナーのポートが選ばれている間 (選局の途中) の復調器への転送は、選局の列を乱すため、断る。 */
	if (t2hybrid_demod_port_blocked(dev))
		return -EAGAIN;
	return t2hybrid_finish(dev, mn88473_poll(&dev->demod, out));
}
