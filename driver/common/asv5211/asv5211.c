// SPDX-License-Identifier: GPL-2.0-only
/*
 * asv5211.c - ASV5211 ブリッジの要求 (firmware の送信、レジスタ、GPIO)、周期処理のうちブリッジの分。
 * 要求番号と値は docs/devices/hz2w.md (ベンダーのドライバーの通信記録の再現) による。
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
