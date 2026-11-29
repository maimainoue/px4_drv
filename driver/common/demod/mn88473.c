// SPDX-License-Identifier: GPL-2.0-only
/*
 * mn88473.c - Panasonic MN88473 (Astrometa T2hybrid、DVB-C / ISDB-C 受信) の共通層
 *
 * 手順の根拠と確認できた範囲は mn88473.h を参照。
 */
#include "mn88473.h"

#define MN88473_LOG(dev, level, ...)                                                   \
	do {                                                                           \
		if ((dev)->ops->log)                                                   \
			(dev)->ops->log((dev)->priv, (level), __VA_ARGS__);            \
	} while (0)

void mn88473_init_struct(struct mn88473 *dev, const struct mn88473_ops *ops, void *priv)
{
	memset(dev, 0, sizeof(*dev));
	dev->ops = ops;
	dev->priv = priv;
	dev->fw_chunk = MN88473_DEFAULT_FW_CHUNK;
	dev->available = true;
}

void mn88473_set_available(struct mn88473 *dev, bool available)
{
	dev->available = available;
	if (!available)
		dev->active = false;
}

static int mn88473_write_reg(struct mn88473 *dev, u8 bank, u8 reg, u8 val)
{
	int ret;

	if (!dev->available)
		return -ENODEV;
	ret = dev->ops->write(dev->priv, bank, reg, &val, 1);
	if (ret == -ENODEV)
		mn88473_set_available(dev, false);
	return ret;
}

static int mn88473_read_reg(struct mn88473 *dev, u8 bank, u8 reg, u8 *val)
{
	int ret;

	if (!dev->available)
		return -ENODEV;
	ret = dev->ops->read(dev->priv, bank, reg, val, 1);
	if (ret == -ENODEV)
		mn88473_set_available(dev, false);
	return ret;
}

int mn88473_init(struct mn88473 *dev, const u8 *firmware, size_t size)
{
	size_t pos;
	u8 v;
	int ret;

	if (!dev || !dev->ops || !dev->ops->write || !dev->ops->read || !dev->fw_chunk)
		return -EINVAL;
	dev->active = false;
	ret = mn88473_read_reg(dev, MN88473_BANK_0, 0xf5, &v);
	if (ret)
		return ret;
	if (!(v & 0x01)) {
		/* ファームウェアはすでに動作している (warm)。転送しない。 */
		dev->active = true;
		return 0;
	}
	if (!firmware || !size)
		return -ENOENT;

	ret = mn88473_write_reg(dev, MN88473_BANK_0, 0xf5, 0x03);
	if (ret)
		return ret;
	for (pos = 0; pos < size;) {
		size_t len = size - pos;

		if (len > dev->fw_chunk)
			len = dev->fw_chunk;
		if (!dev->available)
			return -ENODEV;
		ret = dev->ops->write(dev->priv, MN88473_BANK_0, 0xf6, &firmware[pos], (u16)len);
		if (ret) {
			if (ret == -ENODEV)
				mn88473_set_available(dev, false);
			MN88473_LOG(dev, MN88473_LOG_ERR, "mn88473: firmware download failed (%d)\n", ret);
			return ret;
		}
		pos += len;
	}

	ret = mn88473_read_reg(dev, MN88473_BANK_0, 0xf8, &v);
	if (ret)
		return ret;
	if (v & 0x10) {
		/* Linux は -EINVAL を返すが、引数の誤りと区別するため、別の値にする。 */
		MN88473_LOG(dev, MN88473_LOG_ERR, "mn88473: firmware parity check failed\n");
		return -EBADMSG;
	}
	ret = mn88473_write_reg(dev, MN88473_BANK_0, 0xf5, 0x00);
	if (ret)
		return ret;
	dev->active = true;
	return 0;
}

int mn88473_prepare_tune(struct mn88473 *dev)
{
	if (!dev)
		return -EINVAL;
	if (!dev->available)
		return -ENODEV;
	if (!dev->active)
		return -ENXIO;
	return mn88473_write_reg(dev, MN88473_BANK_2, 0x05, 0x00);
}

struct dvbc_write {
	u8 bank, reg, val;
	/* 0 は常に書く。それ以外は、flags にそのビットが立っているときだけ書く。 */
	u8 flag;
};

/*
 * DVB-C の設定。公式の採取と同じ順序。採取した 26 回の選局で全部同じだった。
 * Linux の mn88473.c にあって、公式の採取にないもの: bank 2 のレジスタ 0xfb、0xef、0xf9 (0x13) と、
 * bank 0 のレジスタ 0x01、0x06、0x07。公式はこれらを書かずにロックしているため、書かない。
 */
static const struct dvbc_write dvbc_before_ts[] = {
	{ MN88473_BANK_2, 0x00, 0x18, 0 },
	{ MN88473_BANK_2, 0x01, 0x01, 0 },
	{ MN88473_BANK_2, 0x02, 0x21, 0 },
	{ MN88473_BANK_2, 0x03, 0x04, 0 }, /* DVB-C */
	{ MN88473_BANK_2, 0x0b, 0x00, 0 },
	{ MN88473_BANK_2, 0x10, (MN88473_IF_REG_VALUE >> 16) & 0xff, 0 },
	{ MN88473_BANK_2, 0x11, (MN88473_IF_REG_VALUE >> 8) & 0xff, 0 },
	{ MN88473_BANK_2, 0x12, MN88473_IF_REG_VALUE & 0xff, 0 },
	{ MN88473_BANK_2, 0x13, 0xaf, MN88473_CFG_OFFICIAL_BANK2_13_19 },
	{ MN88473_BANK_2, 0x14, 0x00, MN88473_CFG_OFFICIAL_BANK2_13_19 },
	{ MN88473_BANK_2, 0x15, 0x00, MN88473_CFG_OFFICIAL_BANK2_13_19 },
	{ MN88473_BANK_2, 0x16, 0x11, MN88473_CFG_OFFICIAL_BANK2_13_19 },
	{ MN88473_BANK_2, 0x17, 0xec, MN88473_CFG_OFFICIAL_BANK2_13_19 },
	{ MN88473_BANK_2, 0x18, 0x11, MN88473_CFG_OFFICIAL_BANK2_13_19 },
	{ MN88473_BANK_2, 0x19, 0xec, MN88473_CFG_OFFICIAL_BANK2_13_19 },
	{ MN88473_BANK_2, 0x2d, 0x3b, 0 },
	{ MN88473_BANK_2, 0x2e, 0x00, 0 },
	{ MN88473_BANK_2, 0x56, 0x0d, 0 },
	{ MN88473_BANK_0, 0x02, 0x13, 0 },
	{ MN88473_BANK_0, 0x03, 0x80, 0 },
	{ MN88473_BANK_0, 0x04, 0xba, 0 },
	{ MN88473_BANK_0, 0x05, 0x91, 0 },
	{ MN88473_BANK_0, 0x08, 0x28, 0 },
	{ MN88473_BANK_0, 0x0a, 0x1a, 0 },
	{ MN88473_BANK_0, 0x13, 0x1f, 0 },
	{ MN88473_BANK_0, 0x19, 0x03, 0 },
	{ MN88473_BANK_0, 0x1d, 0xb0, 0 },
	{ MN88473_BANK_0, 0x2a, 0x72, 0 },
	{ MN88473_BANK_0, 0x2d, 0x00, 0 },
	{ MN88473_BANK_0, 0x3c, 0x00, 0 },
	{ MN88473_BANK_0, 0x3f, 0xf8, 0 },
	{ MN88473_BANK_0, 0x40, 0xf4, 0 },
	{ MN88473_BANK_0, 0x41, 0x08, 0 },
	{ MN88473_BANK_0, 0xd2, 0x29, 0 },
	{ MN88473_BANK_0, 0xd4, 0x55, 0 },
	{ MN88473_BANK_0, 0xd7, 0x04, 0 },
	{ MN88473_BANK_1, 0x10, 0x10, 0 },
	{ MN88473_BANK_1, 0x11, 0xab, 0 },
	{ MN88473_BANK_1, 0x12, 0x0d, 0 },
	{ MN88473_BANK_1, 0x13, 0xae, 0 },
	{ MN88473_BANK_1, 0x14, 0x1d, 0 },
	{ MN88473_BANK_1, 0x15, 0x9d, 0 },
	{ MN88473_BANK_1, 0xbe, 0x08, 0 },
	{ MN88473_BANK_1, 0xc6, 0x22, MN88473_CFG_OFFICIAL_BANK1_C6 },
};

/* TS の設定の後 (Linux の mn88473_init の warm 側の「TS config」と同じ値)。 */
static const struct dvbc_write dvbc_after_ts[] = {
	{ MN88473_BANK_0, 0xb2, 0x37, 0 },
	{ MN88473_BANK_0, 0xd7, 0x04, 0 },
	/* FSM のリセット */
	{ MN88473_BANK_2, 0xf8, 0x9f, 0 },
};

#define ARRAY_LEN(a) (sizeof(a) / sizeof((a)[0]))

static int mn88473_write_table(struct mn88473 *dev, const struct dvbc_write *t, unsigned int n,
			       unsigned int flags)
{
	unsigned int i;
	int ret;

	for (i = 0; i < n; i++) {
		if (t[i].flag && !(flags & t[i].flag))
			continue;
		ret = mn88473_write_reg(dev, t[i].bank, t[i].reg, t[i].val);
		if (ret)
			return ret;
	}
	return 0;
}

int mn88473_set_dvbc(struct mn88473 *dev, unsigned int flags)
{
	u8 v;
	int ret;

	if (!dev)
		return -EINVAL;
	if (!dev->available)
		return -ENODEV;
	if (!dev->active)
		return -ENXIO;
	ret = mn88473_write_table(dev, dvbc_before_ts, (unsigned int)ARRAY_LEN(dvbc_before_ts), flags);
	if (ret)
		return ret;
	/*
	 * TS の設定。公式は bank 2 のレジスタ 0x09 を読んでから、0x09 と 0x08 を書く。読んだ値は、採取では
	 * 常に 0x08 で、書く値を変えた例がないため、読んでから定数を書く (読み出しの影響は未確認)。
	 */
	ret = mn88473_read_reg(dev, MN88473_BANK_2, 0x09, &v);
	if (ret)
		return ret;
	ret = mn88473_write_reg(dev, MN88473_BANK_2, 0x09, 0x08);
	if (ret)
		return ret;
	ret = mn88473_write_reg(dev, MN88473_BANK_2, 0x08, 0x1d);
	if (ret)
		return ret;
	return mn88473_write_table(dev, dvbc_after_ts, (unsigned int)ARRAY_LEN(dvbc_after_ts), flags);
}

int mn88473_read_lock(struct mn88473 *dev, bool *locked)
{
	u8 v;
	int ret;

	if (!dev || !locked)
		return -EINVAL;
	if (!dev->active)
		return dev->available ? -ENXIO : -ENODEV;
	*locked = false;
	ret = mn88473_read_reg(dev, MN88473_BANK_1, 0x85, &v);
	if (ret)
		return ret;
	if (v & 0x40)
		return 0;
	ret = mn88473_read_reg(dev, MN88473_BANK_1, 0x89, &v);
	if (ret)
		return ret;
	*locked = !!(v & 0x01);
	return 0;
}

/* log2(v) を Q16 で求める。v は 1 以上。除算を使わない (32 ビットのカーネルでも u64 の除算が要らない)。 */
static u32 mn88473_log2_q16(u32 v)
{
	u32 n = 0;
	u32 frac = 0;
	u64 m;
	int i;

	while ((v >> n) > 1)
		n++;
	m = (u64)v << (31 - n); /* 仮数部 [1, 2) を Q31 で持つ */
	for (i = 0; i < 16; i++) {
		m = (m * m) >> 31;
		if (m >= (1ULL << 32)) {
			m >>= 1;
			frac |= 1U << (15 - i);
		}
	}
	return (n << 16) | frac;
}

s32 mn88473_cnr_mdb(u16 signal, u16 noise)
{
	/* 10 × log10(2) = 3.0102999566 dB。Q24 の定数 = round(3010.2999566 × 2^24 / 2^16)。 */
	const u64 k = 770637;
	s64 diff;
	u64 mag;

	if (!signal || !noise)
		return 0;
	/* log2(8 × signal / noise) = 3 + log2(signal) - log2(noise) */
	diff = ((s64)3 << 16) + (s64)mn88473_log2_q16(signal) - (s64)mn88473_log2_q16(noise);
	mag = (u64)(diff < 0 ? -diff : diff);
	mag = (mag * k) >> 24;
	return diff < 0 ? -(s32)mag : (s32)mag;
}

int mn88473_read_cnr(struct mn88473 *dev, s32 *cnr_mdb)
{
	u8 b[4];
	unsigned int i;
	int ret;

	if (!dev || !cnr_mdb)
		return -EINVAL;
	if (!dev->active)
		return dev->available ? -ENXIO : -ENODEV;
	for (i = 0; i < 4; i++) {
		ret = mn88473_read_reg(dev, MN88473_BANK_1, (u8)(0xa1 + i), &b[i]);
		if (ret)
			return ret;
	}
	*cnr_mdb = mn88473_cnr_mdb((u16)((b[0] << 8) | b[1]), (u16)((b[2] << 8) | b[3]));
	return 0;
}

int mn88473_poll(struct mn88473 *dev, struct mn88473_poll *out)
{
	static const u8 ber_regs[5] = { 0x92, 0x93, 0x94, 0x95, 0x96 };
	u8 v, sig_hi, sig_lo, noi_hi, noi_lo;
	u8 s85, s89;
	unsigned int i;
	int ret;

	if (!dev || !out)
		return -EINVAL;
	if (!dev->active)
		return dev->available ? -ENXIO : -ENODEV;

	/* 公式は、周期の先頭で bank 1 の 0x85 と 0x89 を読むが、値は、後ろで読み直した値を使うため、捨てる。 */
	ret = mn88473_read_reg(dev, MN88473_BANK_1, 0x85, &v);
	if (ret)
		return ret;
	ret = mn88473_read_reg(dev, MN88473_BANK_1, 0x89, &v);
	if (ret)
		return ret;
	ret = mn88473_write_reg(dev, MN88473_BANK_2, 0x7b, 0x01);
	if (ret)
		return ret;
	ret = mn88473_read_reg(dev, MN88473_BANK_2, 0x86, &out->agc86);
	if (ret)
		return ret;
	ret = mn88473_read_reg(dev, MN88473_BANK_2, 0x87, &out->agc87);
	if (ret)
		return ret;
	ret = mn88473_read_reg(dev, MN88473_BANK_1, 0xa1, &sig_hi);
	if (ret)
		return ret;
	ret = mn88473_read_reg(dev, MN88473_BANK_1, 0xa2, &sig_lo);
	if (ret)
		return ret;
	ret = mn88473_read_reg(dev, MN88473_BANK_1, 0xa3, &noi_hi);
	if (ret)
		return ret;
	ret = mn88473_read_reg(dev, MN88473_BANK_1, 0xa4, &noi_lo);
	if (ret)
		return ret;
	out->cnr_mdb = mn88473_cnr_mdb((u16)((sig_hi << 8) | sig_lo), (u16)((noi_hi << 8) | noi_lo));

	/* 読んだ値をそのまま書き戻す。採取では、283 周期とも、0x5b は 0x59、0x60 は 0x05 だった。 */
	ret = mn88473_read_reg(dev, MN88473_BANK_0, 0x5b, &v);
	if (ret)
		return ret;
	ret = mn88473_write_reg(dev, MN88473_BANK_0, 0x5b, v);
	if (ret)
		return ret;
	ret = mn88473_read_reg(dev, MN88473_BANK_0, 0x60, &v);
	if (ret)
		return ret;
	ret = mn88473_write_reg(dev, MN88473_BANK_0, 0x60, v);
	if (ret)
		return ret;
	for (i = 0; i < sizeof(ber_regs); i++) {
		ret = mn88473_read_reg(dev, MN88473_BANK_0, ber_regs[i], &out->ber[i]);
		if (ret)
			return ret;
	}
	ret = mn88473_read_reg(dev, MN88473_BANK_1, 0x83, &out->status83);
	if (ret)
		return ret;
	ret = mn88473_read_reg(dev, MN88473_BANK_1, 0x85, &s85);
	if (ret)
		return ret;
	ret = mn88473_read_reg(dev, MN88473_BANK_1, 0x89, &s89);
	if (ret)
		return ret;
	out->locked = !(s85 & 0x40) && (s89 & 0x01);
	return 0;
}

int mn88473_read_agc(struct mn88473 *dev, u8 *reg86, u8 *reg87)
{
	int ret;

	if (!dev || !reg86 || !reg87)
		return -EINVAL;
	if (!dev->active)
		return dev->available ? -ENXIO : -ENODEV;
	ret = mn88473_read_reg(dev, MN88473_BANK_2, 0x86, reg86);
	if (ret)
		return ret;
	return mn88473_read_reg(dev, MN88473_BANK_2, 0x87, reg87);
}
