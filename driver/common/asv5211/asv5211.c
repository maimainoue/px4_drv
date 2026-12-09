// SPDX-License-Identifier: GPL-2.0-only
/*
 * asv5211.c - ASV5211 ブリッジの要求 (firmware の送信、レジスタ、GPIO)、周期処理のうちブリッジの分。
 * 要求番号と値は docs/devices/hz2w_records.md (ベンダーのドライバーの通信記録の再現) による。
 */
#include "asv5211.h"
#include "asv5211_internal.h"

void asv5211_bridge_init(struct asv5211_bridge *bridge, const struct asv5211_ops *ops, void *priv)
{
	bridge->ops = ops;
	bridge->priv = priv;
}

int asv5211_ctl_in(struct asv5211_bridge *b, u8 request, u16 value, u16 index, void *buf, u16 len)
{
	int ret = b->ops->control(b->priv, ASV5211_REQ_IN, request, value, index, buf, len);

	if (ret < 0)
		return ret;
	/* 短い転送は成功として扱わない (応答の先頭は状態か値で、欠けると誤った値を使う) */
	return ret == len ? 0 : -EIO;
}

int asv5211_gpio(struct asv5211_bridge *b, bool extended, u8 value, u8 mask, u8 *readback)
{
	u8 buf[1] = { 0 };
	int ret = asv5211_ctl_in(b, extended ? 0x10 : 0x08, (u16)(value | (mask << 8)), 0, buf, 1);

	if (!ret && readback)
		*readback = buf[0];
	return ret;
}

/* 状態の 1 バイトと、書いた値の反響の 2 バイトで返る。状態が 1 でなければ失敗。 */
int asv5211_reg_write(struct asv5211_bridge *b, u8 addr, u8 reg, u8 value)
{
	u8 buf[2] = { 0, 0 };
	int ret = asv5211_ctl_in(b, 0x03, (u16)(addr | (reg << 8)), value, buf, 2);

	if (ret)
		return ret;
	return buf[0] == 1 ? 0 : -EIO;
}

int asv5211_reg_read(struct asv5211_bridge *b, u8 addr, u8 reg, u8 *value)
{
	u8 buf[2] = { 0, 0 };
	int ret = asv5211_ctl_in(b, 0x02, (u16)(addr | (reg << 8)), 0, buf, 2);

	if (ret)
		return ret;
	if (buf[0] != 1)
		return -EIO;
	*value = buf[1];
	return 0;
}

int asv5211_i2c_write(struct asv5211_bridge *b, u8 target, const u8 *data, u8 len, bool nostop)
{
	u8 buf[ASV5211_I2C_WRITE_MAX + 1];
	u8 offset = 0;
	int ret;

	if (!data || !len || len > ASV5211_I2C_WRITE_MAX)
		return -EINVAL;
	while (offset < len) {
		const u8 n = (u8)(len - offset > 3 ? 3 : len - offset);
		const u8 *p = data + offset;
		/* wValue = 先頭の 1 バイト | 溜めた位置、wIndex = 続く 2 バイト (下位が先)。応答は状態 + n バイト分の領域 */
		const u16 value = (u16)((p[0] << 8) | offset);
		const u16 index = n == 3 ? (u16)((p[2] << 8) | p[1]) : n == 2 ? p[1] : 0;

		memset(buf, 0, 4);
		ret = asv5211_ctl_in(b, 0x0d, value, index, buf, (u16)(n + 1));
		if (ret)
			return ret;
		if (buf[0] != 1)
			return -EIO;
		offset = (u8)(offset + n);
	}
	memset(buf, 0, sizeof(buf));
	ret = asv5211_ctl_in(b, 0x0e, (u16)(target | (nostop ? 0x100 : 0)), 0, buf, (u16)(len + 1));
	if (ret)
		return ret;
	return buf[0] == 1 ? 0 : -EIO;
}

int asv5211_i2c_raw_read(struct asv5211_bridge *b, u8 target, u8 *data, u8 len)
{
	u8 buf[ASV5211_I2C_READ_MAX + 1] = { 0 };
	int ret;

	if (!data || !len || len > ASV5211_I2C_READ_MAX)
		return -EINVAL;
	ret = asv5211_ctl_in(b, 0x19, target, 0, buf, (u16)(len + 1));
	if (ret)
		return ret;
	if (buf[0] != 1)
		return -EIO;
	memcpy(data, buf + 1, len);
	return 0;
}

/* ガード表 (要求 0x1c)。coax の asv5211/card.go と、ベンダーのドライバーの表と同じ。 */
static const u8 guard_table[16] = {
	0x39, 0x72, 0x30, 0xc3, 0xad, 0xd4, 0x46, 0x36,
	0xba, 0xe5, 0x5f, 0x48, 0xae, 0x14, 0x06, 0xc1,
};

int asv5211_guarded_write(struct asv5211_bridge *b, u8 addr, u8 reg, u8 value)
{
	u8 nonce[16] = { 0 };
	u8 buf[2] = { 0, 0 };
	const u8 r = 0xcd;
	u8 e;
	int ret = asv5211_ctl_in(b, 0x1a, 0, 0, nonce, sizeof(nonce));

	if (ret)
		return ret;
	e = (u8)(value ^ guard_table[r & 15] ^ nonce[r >> 4]);
	ret = asv5211_ctl_in(b, 0x1c, (u16)(addr | (reg << 8)), (u16)(e | ((r ^ e) << 8)), buf, 2);
	if (ret)
		return ret;
	return buf[0] == 1 ? 0 : -EIO;
}

/*
 * cold への firmware の送信は、ユーザー空間のホストだけが使う。4 KB の転送用の領域をスタックに持つため、カーネルモジュールには含めない
 * (QRS-UT100B と GV-MVP/HZ2W のカーネルモジュールは、firmware を送った後の warm の機器だけを対象にする)。
 */
#ifndef __KERNEL__
int asv5211_fw_load(struct asv5211_bridge *b, const u8 *fw, size_t size, u16 boot_index)
{
	/* ローダーと同じ区切り (0x4000 バイトのうち 0x0c00-0x2000 と 0x2400-0x2800 は 0 で、ブート ROM へ送らない) */
	static const struct {
		u8 request;
		u16 offset;
		u16 length;
	} chunks[] = {
		{ 0xab, 0x0000, 0x0c00 },
		{ 0xab, 0x2000, 0x0400 },
		{ 0xab, 0x2800, 0x1000 },
		{ 0xac, 0x3800, 0x0800 },
	};
	u8 buf[0x1000];
	unsigned int i;

	if (!fw || size != ASV5211_FIRMWARE_SIZE)
		return -EINVAL;
	for (i = 0; i < sizeof(chunks) / sizeof(chunks[0]); i++) {
		int ret;

		const bool last = i == sizeof(chunks) / sizeof(chunks[0]) - 1;

		memcpy(buf, fw + chunks[i].offset, chunks[i].length);
		ret = b->ops->control(b->priv, ASV5211_REQ_OUT, chunks[i].request, chunks[i].offset,
				      boot_index, buf, chunks[i].length);
		/* 最後の転送の直後に機器が切り離される。その失敗だけは再列挙の始まりとして扱う。 */
		if (last && (ret == -ENODEV || ret == -EIO))
			return ASV5211_FW_REENUMERATING;
		if (ret < 0)
			return ret;
		if (ret != chunks[i].length)
			return -EIO;
	}
	return 0;
}
#endif

int asv5211_keepalive_watchdog(struct asv5211_bridge *b)
{
	u8 buf[1];
	int ret = asv5211_ctl_in(b, 0x22, 0, 0, buf, 1);

	if (ret)
		return ret;
	return asv5211_ctl_in(b, 0x22, 1, 0, buf, 1);
}
