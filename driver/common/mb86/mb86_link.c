// SPDX-License-Identifier: GPL-2.0-only
/*
 * MB86 系: ベンダー要求 0xBC によるメモリとレジスタの読み書き。
 * XZ の xz_link.c と同じ作法 (読み 64 バイト、書き 4 バイト、書き込みは一時領域から送る)。
 */
#include "mb86_core.h"

#define LINK_TIMEOUT_MS 2000U
#define LINK_READ_CHUNK 64U	/* 読みは 1 回 64 バイトまで (boot0 の staging バッファ長) */
#define LINK_WRITE_CHUNK 4U	/* 書きは 1 回 4 バイトまで (全系統で通る) */
#define LINK_ADDRESS_LIMIT 0x1000000u	/* 24 ビット */

void mb86_bridge_init(struct mb86_bridge *b, const struct mb86_ops *ops, void *priv)
{
	memset(b, 0, sizeof(*b));
	b->ops = ops;
	b->priv = priv;
}

/* 24 ビットのアドレスの上位 8 ビットは wValue の上位バイト、下位 16 ビットは wIndex。wValue の下位バイトはフラグ。 */
static int link_transfer(struct mb86_bridge *b, u8 request_type, u32 at, u8 *buf, unsigned int chunk, u16 flag)
{
	int ret = b->ops->control(b->priv, request_type, (u16)(((at >> 8) & 0xff00) | flag), (u16)at, buf, (u16)chunk, LINK_TIMEOUT_MS);

	if (ret < 0)
		return ret;
	return (unsigned int)ret == chunk ? 0 : -EIO;
}

int mb86_read(struct mb86_bridge *b, u32 address, void *buf, unsigned int len)
{
	unsigned int offset;

	if (!b || !buf || !len || address >= LINK_ADDRESS_LIMIT || len > LINK_ADDRESS_LIMIT - address)
		return -EINVAL;
	for (offset = 0; offset < len; offset += LINK_READ_CHUNK) {
		unsigned int chunk = len - offset < LINK_READ_CHUNK ? len - offset : LINK_READ_CHUNK;
		int ret = link_transfer(b, 0xc0, address + offset, (u8 *)buf + offset, chunk, 0);

		if (ret)
			return ret;
	}
	return 0;
}

int mb86_write(struct mb86_bridge *b, u32 address, const void *buf, unsigned int len)
{
	unsigned int offset;

	if (!b || !buf || !len || address >= LINK_ADDRESS_LIMIT || len > LINK_ADDRESS_LIMIT - address)
		return -EINVAL;
	for (offset = 0; offset < len; offset += LINK_WRITE_CHUNK) {
		unsigned int chunk = len - offset < LINK_WRITE_CHUNK ? len - offset : LINK_WRITE_CHUNK;
		u8 tmp[LINK_WRITE_CHUNK];
		int ret;

		/*
		 * 書き込みのデータは、呼び出し側のバッファ (機材内プログラムの機械語のような読み取り専用のデータを含む) ではなく、
		 * 書き込み可能な一時の領域から転送する。WinUSB は、書き込み (OUT) の制御転送でも、書き込み可能なメモリを要求し、
		 * 読み取り専用のデータを渡すとエラー 998 (ERROR_NOACCESS) で失敗する (XZ で確認した作法)。
		 */
		memcpy(tmp, (const u8 *)buf + offset, chunk);
		ret = link_transfer(b, 0x40, address + offset, tmp, chunk, 0);

		if (ret)
			return ret;
	}
	return 0;
}

int mb86_write_once(struct mb86_bridge *b, u32 address, const void *buf, unsigned int len)
{
	u8 tmp[LINK_READ_CHUNK];

	if (!b || !buf || !len || len > sizeof(tmp) || address >= LINK_ADDRESS_LIMIT || len > LINK_ADDRESS_LIMIT - address)
		return -EINVAL;
	/* 書き込み可能な一時の領域から送る (mb86_write と同じ理由) */
	memcpy(tmp, buf, len);
	return link_transfer(b, 0x40, address, tmp, len, 0);
}

int mb86_read32(struct mb86_bridge *b, u32 address, u32 *value)
{
	u8 data[4];
	int ret = mb86_read(b, address, data, sizeof(data));

	if (ret)
		return ret;
	*value = (u32)data[0] << 24 | (u32)data[1] << 16 | (u32)data[2] << 8 | data[3];
	return 0;
}

int mb86_write32(struct mb86_bridge *b, u32 address, u32 value)
{
	u8 data[4] = { (u8)(value >> 24), (u8)(value >> 16), (u8)(value >> 8), (u8)value };

	return mb86_write(b, address, data, sizeof(data));
}

int mb86_read16(struct mb86_bridge *b, u32 address, u16 *value)
{
	u8 data[2];
	int ret = mb86_read(b, address, data, sizeof(data));

	if (ret)
		return ret;
	*value = (u16)((u16)data[0] << 8 | data[1]);
	return 0;
}

int mb86_write_masked32(struct mb86_bridge *b, u32 address, u32 value, u32 mask)
{
	u8 data[8];

	if (!b || address >= LINK_ADDRESS_LIMIT || LINK_ADDRESS_LIMIT - address < 4)
		return -EINVAL;
	data[0] = (u8)(value >> 24);
	data[1] = (u8)(value >> 16);
	data[2] = (u8)(value >> 8);
	data[3] = (u8)value;
	data[4] = (u8)(mask >> 24);
	data[5] = (u8)(mask >> 16);
	data[6] = (u8)(mask >> 8);
	data[7] = (u8)mask;
	/* フラグ 1 はマスク付き書き込み。値とマスクは区切らずに 1 回で送る。 */
	return link_transfer(b, 0x40, address, data, sizeof(data), 1);
}

u32 mb86_cpu_addr_for_window(u32 address)
{
	if (address >= 0x80000u && address < 0xa0000u)
		return (address & 0x3ffffu) + 0xf00000u;
	return address;
}
