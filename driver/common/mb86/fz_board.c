// SPDX-License-Identifier: GPL-2.0-only
/*
 * GV-MVP/FZ 系: SoC 初期化表の再生と取り込みブロック (0xD00000 台)。
 * SoC 表の種類 (type) の意味は、同じチップ (MB8AC018) の xz_board.c が文書化した作法と同じ:
 *   0, 6: 語全体を (value | (mask & 現在の値)) にする
 *   3:    語全体を value にする
 *   1, 2: 上位半語だけを ((半語 & mask) | value) にする
 *   5:    先に上位半語へ 0x1000 を足してから 1 と同じ
 * 半語演算の value / mask は、表の値の上位半語が使われていればそちらを、なければ下位半語を使う。
 */
#include "fz_board.h"

struct soc_record {
	u32 address, value, mask;
	u16 delay_ms;
	u8 type;
};

static const struct soc_record soc_records[] = {
	{ 0xf10114, 0x00008008, 0x00000000, 0, 1 },
	{ 0xf10118, 0x0000ffff, 0x00000000, 0, 1 },
	{ 0xf1011c, 0x00000006, 0x00000000, 0, 1 },
	{ 0xf10120, 0x00000100, 0x00001080, 0, 1 },
	{ 0xf10124, 0x0000128a, 0x00000000, 0, 1 },
	{ 0xf10128, 0x00006100, 0x00000e0e, 0, 1 },
	{ 0xf1012c, 0x00004007, 0x000021f8, 0, 1 },
	{ 0xf10014, 0x0000d0f4, 0x0000ffff, 0, 1 },
	{ 0xf10018, 0x00000004, 0x0000ff1b, 10, 5 },
	{ 0xf10018, 0x00000044, 0x0000ff1b, 10, 5 },
	{ 0xf10018, 0x000000c4, 0x0000ff1b, 1000, 5 },
	{ 0xf10018, 0x000000e4, 0x0000ff1b, 10, 5 },
	{ 0xf1010c, 0x00000000, 0x7fff0000, 0, 1 },
	{ 0xf1010c, 0x00000000, 0x00ff0000, 0, 1 },
	{ 0xf1010c, 0x02000000, 0x00ff0000, 0, 1 },
	{ 0xf10128, 0x00002100, 0x0000ceff, 0, 2 },
	{ 0xf1010c, 0x00008200, 0x000000ff, 0, 1 },
	{ 0xfd8010, 0x00000010, 0xffffffff, 0, 0 },
	{ 0xfd8014, 0x00000000, 0xffffffef, 0, 0 },
	{ 0xfd80c0, 0x00000001, 0x00000000, 0, 3 },
	{ 0xfd80c0, 0x00000000, 0x00000000, 0, 3 },
	{ 0xfd80c4, 0x00000000, 0x00000000, 0, 6 },
	{ 0xfd8ff8, 0x00000006, 0x00000000, 0, 6 },
	{ 0xfd8ff4, 0x00000010, 0x00000000, 0, 6 },
	{ 0xfd8fe8, 0x0000003c, 0x00000000, 0, 6 },
	{ 0xfd8fe4, 0x00000040, 0x00000000, 0, 3 },
};

int mb86_fz_soc_replay(struct mb86_bridge *b)
{
	unsigned int i;

	for (i = 0; i < sizeof(soc_records) / sizeof(soc_records[0]); ++i) {
		const struct soc_record *r = &soc_records[i];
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

/* ---- 取り込みブロック (xz_board.c の cap と同じ設定列。窓から CPU アドレスへ直接届く) ---- */

struct reg_write {
	u32 address, value;
};

static int write_list(struct mb86_bridge *b, const struct reg_write *list, unsigned int count)
{
	unsigned int i;

	for (i = 0; i < count; ++i) {
		int ret = mb86_write32(b, list[i].address, list[i].value);

		if (ret)
			return ret;
	}
	return 0;
}

int mb86_fz_cap_start(struct mb86_bridge *b)
{
	static const struct reg_write release[] = {
		{ 0xd000c4, 0 }, { 0xd00000, 0xffffffff }, { 0xd00004, 0x001f33ff },
		{ 0xd00000, 0x30030fff }, { 0xd00000, 0x00030000 }, { 0xd00004, 0x00003305 },
	};
	static const struct reg_write config[] = {
		{ 0xd01040, 0 }, { 0xd01064, 0 }, { 0xd010a0, 0 }, { 0xd010a4, 0 }, { 0xd010a8, 0 },
		{ 0xd01020, 0x02000000 },
		{ 0xd01004, 0x04000000 }, { 0xd01044, 0x00bc0000 },
		{ 0xd01048, 0x47000000 },
		{ 0xd0104c, 0x00ffffff }, { 0xd01050, 0 }, { 0xd01060, 0 },
		{ 0xd01000, 0x06070000 },
		{ 0xd01080, 0x01000000 },
		{ 0xd01088, 0 }, { 0xd0108c, 0xffffffff }, { 0xd01084, 0 }, { 0xd01090, 0x01000000 },
		{ 0xd02028, 0 }, { 0xd0202c, 0 }, { 0xd02030, 0 }, { 0xd02038, 0 },
		{ 0xd02000, 0x03020300 }, { 0xd02020, MB86_FZ_RING_BASE }, { 0xd02024, MB86_FZ_RING_SIZE },
		{ 0xd00004, 0x00043305 },
	};
	u32 check = 0;
	int ret = write_list(b, release, sizeof(release) / sizeof(release[0]));

	if (!ret)
		ret = mb86_write32(b, 0xd01044, 0x00bc0000);
	if (!ret)
		ret = mb86_read32(b, 0xd01044, &check);
	if (!ret && check != 0x00bc0000)
		ret = -EIO;
	if (ret)
		return ret;
	return write_list(b, config, sizeof(config) / sizeof(config[0]));
}

int mb86_fz_cap_run(struct mb86_bridge *b)
{
	static const struct reg_write run[] = {
		{ 0xd02010, 0x04000000 }, { 0xd01040, 0 }, { 0xd01020, 0x02000000 },
		{ 0xd02028, 0 }, { 0xd0202c, 0 }, { 0xd02030, 0 }, { 0xd02038, 0 },
		{ 0xd01020, 0 }, { 0xd01040, 0x03000000 }, { 0xd010a4, 0x13170400 },
		{ 0xd00484, 0x01000000 }, { 0xd00488, 0x206c0000 }, { 0xd02010, 0x02000000 },
	};

	return write_list(b, run, sizeof(run) / sizeof(run[0]));
}

int mb86_fz_cap_stop(struct mb86_bridge *b)
{
	static const struct reg_write stop[] = {
		{ 0xd02010, 0x04000000 }, { 0xd01040, 0 }, { 0xd01020, 0x02000000 },
	};

	return write_list(b, stop, sizeof(stop) / sizeof(stop[0]));
}

int mb86_fz_cap_wptr(struct mb86_bridge *b, u32 *wptr)
{
	u32 value = 0;
	int ret = mb86_read32(b, 0xd02028, &value);

	if (ret)
		return ret;
	*wptr = value % MB86_FZ_RING_SIZE;
	return 0;
}

int mb86_fz_cap_set_rptr(struct mb86_bridge *b, u32 rptr)
{
	if (rptr >= MB86_FZ_RING_SIZE || rptr % MB86_FZ_UNIT_SIZE)
		return -EINVAL;
	return mb86_write32(b, 0xd0202c, rptr);
}
