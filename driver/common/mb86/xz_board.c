// SPDX-License-Identifier: GPL-2.0-only
/*
 * GV-MVP/XZ 系: SoC 初期化表の再生。
 * 表の種類 (type) の意味は fz_board.c と同じ作法:
 *   0, 6: 語全体を (value | (mask & 現在の値)) にする
 *   3:    語全体を value にする
 *   1, 2: 上位半語だけを ((半語 & mask) | value) にする
 *   5:    先に上位半語へ 0x1000 を足してから 1 と同じ
 */
#include "xz_board.h"

struct xz_soc_record {
	u32 address, value, mask;
	u16 delay_ms;
	u8 type;
};

static const struct xz_soc_record soc_records[] = {
	{ 0xf10114, 0x00008008, 0x00000000, 0, 1 },
	{ 0xf10118, 0x0000ffff, 0x00000000, 0, 1 },	/* クロックゲート全開 (取り込み 0xD00000 もここ) */
	{ 0xf10128, 0x00006100, 0x00000e0e, 0, 1 },
	{ 0xf10014, 0x0000d0f4, 0x0000ffff, 0, 1 },
	{ 0xf10018, 0x000000e4, 0x0000ff1b, 10, 5 },
	{ 0xfd8010, 0x00000010, 0xffffffff, 0, 0 },	/* I2C コントローラと端子 */
	{ 0xfd8014, 0x00000000, 0xffffffef, 0, 0 },
	{ 0xfd80c0, 0x00000000, 0x00000000, 0, 3 },
	{ 0xfd8fe8, 0x0000003c, 0x00000000, 0, 6 },
};

int mb86_xz_board_open(struct mb86_bridge *b)
{
	unsigned int i;

	for (i = 0; i < sizeof(soc_records) / sizeof(soc_records[0]); ++i) {
		const struct xz_soc_record *r = &soc_records[i];
		u32 old, value;
		int ret = mb86_read32(b, r->address, &old);

		if (ret)
			return ret;
		if (r->type == 3) {
			value = r->value;
		} else if (r->type == 0 || r->type == 6) {
			value = r->value | (r->mask & old);
		} else {
			u32 v16 = r->value & 0xffffu, m16 = r->mask & 0xffffu, half;

			if ((r->value >> 16) || (r->mask >> 16)) {
				v16 = r->value >> 16;
				m16 = r->mask >> 16;
			}
			half = old >> 16;
			if (r->type == 5)
				half |= 0x1000u;
			half = ((half & m16) | v16) & 0xffffu;
			value = (half << 16) | (old & 0xffffu);
		}
		ret = mb86_write32(b, r->address, value);
		if (ret)
			return ret;
		if (r->delay_ms)
			b->ops->msleep(b->priv, r->delay_ms);
	}
	return 0;
}
