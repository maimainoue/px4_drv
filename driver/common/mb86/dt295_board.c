// SPDX-License-Identifier: GPL-2.0-only
#include "dt295_board.h"

#define WINDOW_IMM_A 0xea3d8u
#define WINDOW_IMM_B 0xe9ebcu
#define WINDOW_DEFAULT 0x00f00000u
#define CAPTURE_BASE 0x01900000u
#define CAPTURE_WIN_BASE 0x80000u

static u32 blk_addr(u32 reg)
{
	return CAPTURE_WIN_BASE + (reg - 0x1900000u);
}

static int blk_write(struct mb86_bridge *b, u32 reg, u32 value)
{
	return mb86_write_masked32(b, blk_addr(reg), value, 0xffffffffu);
}

static int blk_mask(struct mb86_bridge *b, u32 reg, u32 value, u32 mask)
{
	return mb86_write_masked32(b, blk_addr(reg), value, mask);
}

int mb86_dt295_window_set_base(struct mb86_bridge *b, u32 base)
{
	u32 back = 0;
	int ret = mb86_write32(b, WINDOW_IMM_A, base);

	if (!ret)
		ret = mb86_write32(b, WINDOW_IMM_B, base);
	if (!ret)
		ret = mb86_read32(b, WINDOW_IMM_A, &back);
	if (!ret && back != base)
		ret = -EIO;
	if (!ret)
		ret = mb86_read32(b, WINDOW_IMM_B, &back);
	if (!ret && back != base)
		ret = -EIO;
	return ret;
}

int mb86_dt295_window_restore_base(struct mb86_bridge *b)
{
	return mb86_dt295_window_set_base(b, WINDOW_DEFAULT);
}

struct cap_write {
	u32 reg, value, mask;
};

/* 取り込みブロックの設定列 (リセット解除 → 入力停止 → ポートとパケット形式 → タイムスタンプ → リング → 入力開始) */
static const struct cap_write cap_config[] = {
	{ 0x19000c4, 0x00000000, 0xffffffff },
	{ 0x1900004, 0x001f11ff, 0xffffffff },
	{ 0x1900000, 0x3002ffff, 0xffffffff },
	{ 0x1900000, 0x00020000, 0xffffffff },
	{ 0x1900004, 0x00001100, 0xffffffff },
	{ 0x1901040, 0x00000000, 0xffffffff },
	{ 0x1901064, 0x00000000, 0xffffffff },
	{ 0x19010a0, 0x00000000, 0xffffffff },
	{ 0x19010a4, 0x00000000, 0xffffffff },
	{ 0x19010a8, 0x00000000, 0xffffffff },
	{ 0x1901000, 0x06000000, 0xffff0000 },
	{ 0x1901020, 0x02000000, 0xffffffff },
	{ 0x1901004, 0x04000000, 0xffffffff },
	{ 0x1901000, 0x00000000, 0x0000ffff },
	{ 0x1901044, 0x00bc0000, 0xffffffff },
	{ 0x1901048, 0x47000000, 0xffffffff },
	{ 0x190104c, 0x00ffffff, 0xffffffff },
	{ 0x1901050, 0x00000000, 0xffffffff },
	{ 0x1901060, 0x00000000, 0xffffffff },
	{ 0x1901080, 0x01000000, 0xffffffff },
	{ 0x1901088, 0x00000000, 0xffffffff },
	{ 0x190108c, 0xffffffff, 0xffffffff },
	{ 0x1901084, 0x00000000, 0xffffffff },
	{ 0x1901090, 0x01000000, 0xffffffff },
	{ 0x1902020, 0x0138ec00, 0xffffffff },
	{ 0x1902024, 0x00030000, 0xffffffff },
	{ 0x1902028, 0x00000000, 0xffffffff },
	{ 0x190202c, 0x00000000, 0xffffffff },
	{ 0x1902030, 0x00000000, 0xffffffff },
	{ 0x1902000, 0x03020300, 0xffffffff },
	{ 0x1901000, 0x06070000, 0xffff0000 },
	{ 0x1901040, 0x00000000, 0xffffffff },
	{ 0x1901020, 0x00000000, 0xffffffff },
	{ 0x1901040, 0x03000000, 0xffffffff },
	{ 0x19010a4, 0x13170400, 0xffffffff },
	{ 0x1900484, 0x01000000, 0xffffffff },
	{ 0x1900488, 0x206c0000, 0xffffffff },
};

int mb86_dt295_cap_stop(struct mb86_bridge *b)
{
	int ret = blk_write(b, 0x1902010, 0x04000000);

	if (!ret)
		ret = blk_write(b, 0x1901040, 0);
	if (!ret)
		ret = blk_write(b, 0x1901020, 0x02000000);
	return ret;
}

int mb86_dt295_cap_start(struct mb86_bridge *b)
{
	unsigned int i;
	int ret = mb86_dt295_window_set_base(b, CAPTURE_BASE);

	if (!ret)
		ret = mb86_dt295_cap_stop(b);
	for (i = 0; !ret && i < sizeof(cap_config) / sizeof(cap_config[0]); ++i)
		ret = blk_mask(b, cap_config[i].reg, cap_config[i].value, cap_config[i].mask);
	if (ret) {
		mb86_dt295_cap_stop(b);
		mb86_dt295_window_restore_base(b);
	}
	return ret;
}

int mb86_dt295_cap_run(struct mb86_bridge *b)
{
	return blk_write(b, 0x1902010, 0x02000000);
}

int mb86_dt295_cap_wptr(struct mb86_bridge *b, u32 *wptr)
{
	return mb86_read32(b, blk_addr(0x1902028), wptr);
}

int mb86_dt295_cap_set_rptr(struct mb86_bridge *b, u32 rptr)
{
	return blk_write(b, 0x190202c, rptr);
}
