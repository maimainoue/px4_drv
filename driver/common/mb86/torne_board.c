// SPDX-License-Identifier: GPL-2.0-only
#include "torne_board.h"
#include "torne_target.h"

struct reg_write {
	u32 address;
	u32 value;
};

static int write_list(struct mb86_bridge *b, const struct reg_write *steps, unsigned int count)
{
	unsigned int i;
	int ret = 0;

	for (i = 0; !ret && i < count; ++i)
		ret = mb86_write32(b, steps[i].address, steps[i].value);
	return ret;
}

/* 16 ビットレジスタは語の上位 16 ビット: 読み→上位差し替え→書き (torne の write16) */
static int write16(struct mb86_bridge *b, u32 address, u16 value)
{
	u32 old = 0;
	int ret = mb86_read32(b, address, &old);

	if (ret)
		return ret;
	return mb86_write32(b, address, ((u32)value << 16) | (old & 0xffffu));
}

static int set32(struct mb86_bridge *b, u32 address, u32 bits)
{
	u32 old = 0;
	int ret = mb86_read32(b, address, &old);

	if (ret)
		return ret;
	return mb86_write32(b, address, old | bits);
}

static int clear32(struct mb86_bridge *b, u32 address, u32 bits)
{
	u32 old = 0;
	int ret = mb86_read32(b, address, &old);

	if (ret)
		return ret;
	return mb86_write32(b, address, old & ~bits);
}

#define USB_ENABLE 0xfd8010u
#define USB_RESET 0xfd8014u
#define USB_BLOCK_I2C 0x10u

/* torne_bridge の clocks() のうち、窓 (24 ビット) で届く範囲。
 * 各クラスタのスタンバイ解除 (25 ビットアドレス) は行わない (recmb86 で不要と確認済み)。 */
static int clocks(struct mb86_bridge *b)
{
	static const struct {
		u32 address;
		u16 value;
	} steps[] = {
		{ 0xf1010c, 0x8201 },	/* PLL */
		{ 0xf10114, 0x8008 },
		{ 0xf10118, 0xffff },	/* ゲート */
		{ 0xf1011c, 6 },
		{ 0xf10128, 0x6000 },
		{ 0xf1012c, 0x4007 },
		{ 0xf12144, 3 },	/* メモリ形式 */
		{ 0xf12178, 0x0880 },
		{ 0xf1217c, 0x0880 },
		{ 0xf12198, 0x0880 },
		{ 0xf1219c, 0x0880 },
	};
	unsigned int i;
	int ret = 0;

	for (i = 0; !ret && i < sizeof(steps) / sizeof(steps[0]); ++i)
		ret = write16(b, steps[i].address, steps[i].value);
	return ret;
}

/* torne_bridge の i2c_init() (codec コアを使わない形) */
static int i2c_init(struct mb86_bridge *b)
{
	int ret = set32(b, USB_ENABLE, USB_BLOCK_I2C);

	if (!ret)
		ret = clear32(b, USB_RESET, USB_BLOCK_I2C);
	if (!ret)
		ret = mb86_write32(b, 0xfd80c0, 1);
	if (!ret)
		ret = mb86_write32(b, 0xfd80c0, 0);
	if (!ret)
		ret = mb86_write32(b, 0xfd80c4, 0);
	if (!ret)
		ret = write16(b, 0x90114, 0x8008);
	if (!ret)
		ret = mb86_write32(b, 0xfd8ff8, 0x06);
	if (!ret)
		ret = mb86_write32(b, 0xfd8ff4, 0x08);
	if (!ret)
		ret = mb86_write32(b, 0xfd8fe8, 0x3c);
	if (!ret)
		ret = mb86_write32(b, 0xfd8fe4, 0x40);
	return ret;
}

/* 復調器のリセット: GPIO のビット 0 と 6 をパルスする */
static int reset_demod(struct mb86_bridge *b)
{
	u32 value = 0, direction = 0;
	int ret = mb86_read32(b, 0x90018, &value);

	if (!ret)
		ret = mb86_read32(b, 0x90014, &direction);
	if (ret)
		return ret;
	value >>= 16;
	direction >>= 16;
	ret = write16(b, 0x90018, (u16)((value & ~1u) | (1u << 6)));
	if (!ret)
		ret = write16(b, 0x90014, (u16)(direction | 1u | (1u << 6)));
	if (ret)
		return ret;
	b->ops->msleep(b->priv, 50);
	ret = write16(b, 0x90018, (u16)(value | 1u | (1u << 6)));
	if (!ret)
		b->ops->msleep(b->priv, 10);
	return ret;
}

int mb86_torne_board_open(struct mb86_bridge *b)
{
	int ret = clocks(b);

	if (!ret)
		ret = i2c_init(b);
	if (!ret)
		ret = reset_demod(b);
	return ret;
}

/* ---- 取り込みブロック ---- */

static const struct reg_write cap_release[] = {
	{ 0xd000c4, 0 }, { 0xd00000, 0xffffffff }, { 0xd00004, 0x001f33ff },
	{ 0xd00000, 0x30030fff }, { 0xd00000, 0x00030000 }, { 0xd00004, 0x00003305 },
};

static const struct reg_write cap_config[] = {
	{ 0xd01040, 0 }, { 0xd01064, 0 }, { 0xd010a0, 0 }, { 0xd010a4, 0 }, { 0xd010a8, 0 },
	{ 0xd01020, 0x02000000 },	/* 入力を保持 */
	{ 0xd01004, 0 },
	{ 0xd01044, 0x00bc0000 },	/* 188 バイトパケット */
	{ 0xd01048, 0x47000000 },	/* 同期バイト */
	{ 0xd0104c, 0x00ffffff }, { 0xd01050, 0 }, { 0xd01060, 0 },
	{ 0xd01000, 0x06070000 },	/* ポートモード */
	{ 0xd01080, 0x01000000 },	/* タイムスタンプ: 192 バイト単位 */
	{ 0xd01088, 0 }, { 0xd0108c, 0xff }, { 0xd01084, 0 }, { 0xd01090, 0x01000000 },
	{ 0xd02028, 0 }, { 0xd0202c, 0 }, { 0xd02030, 0 }, { 0xd02038, 0 },
	{ 0xd02000, 0x03020300 }, { 0xd02020, MB86_TORNE_RING_BUS }, { 0xd02024, MB86_TORNE_RING_SIZE },
	{ 0xd00004, 0x00043305 },
};

static const struct reg_write cap_run[] = {
	{ 0xd02010, 0x04000000 }, { 0xd01040, 0 }, { 0xd01020, 0x02000000 },
	{ 0xd02028, 0 }, { 0xd0202c, 0 }, { 0xd02030, 0 }, { 0xd02038, 0 },
	{ 0xd01020, 0 }, { 0xd01040, 0x03000000 },	/* 入力開始 */
	{ 0xd010a4, 0x13170400 },
	{ 0xd00484, 0x01000000 },	/* タイムスタンプクロック */
	{ 0xd00488, 0x206c0000 },
	{ 0xd02010, 0x02000000 },	/* ライタ開始 */
};

static const struct reg_write cap_stop[] = {
	{ 0xd02010, 0x04000000 }, { 0xd01040, 0 }, { 0xd01020, 0x02000000 },
};

int mb86_torne_cap_start(struct mb86_bridge *b)
{
	u32 back = 0;
	int ret = write_list(b, cap_release, sizeof(cap_release) / sizeof(cap_release[0]));

	/* 書き込みが保持されるか (ブロックの電源が入っているか) を確かめる */
	if (!ret)
		ret = mb86_write32(b, 0xd01044, 0x00bc0000);
	if (!ret)
		ret = mb86_read32(b, 0xd01044, &back);
	if (!ret && back != 0x00bc0000)
		ret = -EIO;
	if (!ret)
		ret = write_list(b, cap_config, sizeof(cap_config) / sizeof(cap_config[0]));
	return ret;
}

int mb86_torne_cap_run(struct mb86_bridge *b)
{
	static const struct reg_write usb_tail[] = {
		{ 0xfd8200, 1 },		/* DMA0 制御 */
		{ 0xfd8220, 1 },		/* DMA1 制御 */
		{ 0xfd8240, 0 },		/* DMA2 制御 */
		{ 0xfd82a0, 0 },		/* DMA5 制御 */
		{ 0xfd8200, 0 },		/* DMA0 制御 */
		{ 0xfd8204, 0xb09f0000 },	/* DMA0 設定 */
		{ 0xfd8200, 2 },		/* DMA0 制御 */
		{ 0xfd8220, 0 },		/* DMA1 制御 */
		{ 0xfd8224, 0xb09f2000 },	/* DMA1 設定 */
		{ 0xfd8220, 2 },		/* DMA1 制御 */
		{ 0xfd8300, 1 },		/* DMA8 制御 */
		{ 0xfd8304, 0x00008004 },	/* DMA8 設定 */
	};
	u32 v = 0;
	unsigned int i;
	int ret = set32(b, USB_ENABLE, 0xf0000);

	if (!ret)
		ret = clear32(b, USB_RESET, 0xf0000);
	if (!ret)
		ret = write_list(b, usb_tail, sizeof(usb_tail) / sizeof(usb_tail[0]));
	if (ret)
		return ret;
	/* EP1 のリセット: 制御語へ 1 を立て、抜けるまで待って戻す */
	ret = mb86_write32(b, 0xfdbd08, 0x00ff6001);
	for (i = 0; !ret && i < 100; ++i) {
		ret = mb86_read32(b, 0xfdbd08, &v);
		if (!ret && !(v & 1))
			break;
	}
	if (!ret)
		ret = mb86_write32(b, 0xfdbd08, 0x00ff6000);
	/*
	 * EP モード (ビット 16+n: EPn を DMA で使う、ビット n: EPn の割り込み)。
	 * ポンプは CPU から EP1 の FIFO へ書くので、EP1 (ビット 17) は DMA にしない。
	 * DMA のままだと、他の機器と USB を共有して送出が詰まったときに、512 バイトのパケットが消えて連続性エラーになる。
	 */
	if (!ret)
		ret = mb86_write32(b, 0xfdbc14, 0x00040030);
	if (!ret)
		ret = write_list(b, cap_run, sizeof(cap_run) / sizeof(cap_run[0]));
	return ret;
}

int mb86_torne_cap_stop(struct mb86_bridge *b)
{
	return write_list(b, cap_stop, sizeof(cap_stop) / sizeof(cap_stop[0]));
}

int mb86_torne_cap_wptr(struct mb86_bridge *b, u32 *pos)
{
	u32 v = 0;
	int ret = mb86_read32(b, 0xd02038, &v);

	if (!ret)
		*pos = v % MB86_TORNE_RING_SIZE;
	return ret;
}

int mb86_torne_cap_set_rptr(struct mb86_bridge *b, u32 rptr)
{
	if (rptr >= MB86_TORNE_RING_SIZE || rptr % MB86_TORNE_RING_UNIT)
		return -EINVAL;
	return mb86_write32(b, 0xd0202c, rptr);
}
