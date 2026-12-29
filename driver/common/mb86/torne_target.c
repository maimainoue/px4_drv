// SPDX-License-Identifier: GPL-2.0-only
/*
 * torne CECH-ZD1 (MB86H47A、チップ窓 MB8AC018) の記述子と、専用のカード列。
 * boot0 は dione 系だが FZ / XZ とは版が違い、ハンドラの配置がずれている
 * (実機の boot0 ダンプの解析で特定。ダンプ自体はリポジトリに入れない)。
 * 契約は XZ と同じ郵便受け方式だが、本体は torne 専用 (316 バイト)。
 * 根拠は recmb86 の torne ターゲット (実機で probe / card / record を確認済み)。
 */
#include "torne_target.h"
#include "torne_program_gen.h"

static const u8 chip_expect[] = { 'M', 'B', '8', 'A', 'C', '0', '1', '8' };
/* boot0 の署名 (0xE9D94)。バイト列は FZ / XZ と同じだが、置かれている位置が違う */
static const u8 signature[] = { 0xb4, 0x27, 0x9f, 0x8d, 0x00, 0x0c, 0x46, 0x00 };
/* 起動直後の hook の原状 (0xE9E08) */
static const u8 hook_original[] = { 0xc4, 0x4d, 0x00, 0xa4, 0x9b, 0x80, 0x00, 0x00 };

const struct mb86_target mb86_torne_target = {
	.name = "torne",
	.chip_address = 0x80000,
	.chip_expect = chip_expect,
	.chip_expect_len = sizeof(chip_expect),
	.state_address = 0x82008,
	.signature_address = 0xe9d94,
	.signature = signature,
	.signature_len = sizeof(signature),
	.hook_address = 0xe9e08,
	.hook_len = sizeof(hook_original),
	.hook_original = hook_original,
	.hook_patch = mb86_torne_stub,	/* 8 バイト全体がジャンプスタブ */
	.body_address = 0xe1000,
	.body = mb86_torne_program,
	.body_len = MB86_TORNE_PROGRAM_BYTES,
	.body_save_len = 512,
	.staging_address = 0,		/* パケット交換は使わない (郵便受け方式) */
	.packet_magic = 0x54523836,	/* 'TR86'。郵便受け方式では使わない */
	.exchange_marker = 0,
	.hook_write = MB86_HOOK_FRONT_FIRST,
	.mailbox_address = MB86_TORNE_MAILBOX_ADDRESS,
	.mailbox_ring_base = MB86_TORNE_RING_CPU,
	.mailbox_ring_size = MB86_TORNE_RING_SIZE,
	.card_third = 0,		/* torne のリセットは専用列 (下記) で、third は使わない */
	.card_present_mode = MB86_CARD_PRESENT_IRQ_BIT10_INVERTED,
	.card_third_mode = MB86_CARD_THIRD_FIXED,
};

/* ---- カードの専用列 (torne_card の power_down_registers / reset と同じ) ---- */

#define TCARD_ENABLE 0xfea000u
#define TCARD_LINES 0xfea004u
#define TCARD_BAUD 0xfea008u
#define TCARD_FIFO 0xfea014u
#define TCARD_IRQ_MASK 0xfea018u
#define TCARD_IRQ 0xfea01cu
#define TCARD_CWT 0xfea020u
#define TCARD_BWT 0xfea024u
#define TCARD_POWER 0xfea034u
#define TCARD_RECV_LRC 0xfea03cu

/* レジスタの一部ビットだけを読み→計算→書きで更新する (torne_card の update_bits) */
static int update_bits(struct mb86_bridge *b, u32 address, u32 mask, u32 value)
{
	u32 cur = 0;
	int ret = mb86_read32(b, address, &cur);

	if (ret)
		return ret;
	return mb86_write32(b, address, (cur & ~mask) | value);
}

static int power_down_registers(struct mb86_bridge *b)
{
	int ret = update_bits(b, TCARD_LINES, 4, 0);

	if (!ret)
		ret = mb86_write32(b, TCARD_FIFO, 0);
	if (!ret)
		ret = update_bits(b, TCARD_ENABLE, 4, 0);
	if (!ret)
		ret = update_bits(b, TCARD_LINES, 0xa, 0);
	if (!ret)
		ret = mb86_write32(b, TCARD_IRQ_MASK, 1);
	if (!ret)
		ret = mb86_write32(b, TCARD_POWER, 0);
	return ret;
}

int mb86_torne_card_power_down(struct mb86_bridge *b)
{
	return power_down_registers(b);
}

int mb86_torne_card_reset(struct mb86_bridge *b)
{
	int ret = power_down_registers(b);

	if (ret)
		return ret;
	b->ops->msleep(b->priv, 10);
	ret = mb86_write32(b, TCARD_IRQ, 0x3ff);
	if (!ret)
		ret = mb86_write32(b, TCARD_POWER, 1);
	if (!ret)
		ret = update_bits(b, TCARD_LINES, 4, 0);
	if (!ret)
		ret = mb86_write32(b, TCARD_FIFO, 0);
	if (!ret)
		ret = mb86_write32(b, TCARD_ENABLE, 0);
	if (!ret)
		ret = mb86_write32(b, TCARD_ENABLE, 7);
	if (!ret)
		ret = update_bits(b, TCARD_LINES, 0, 8);
	if (!ret)
		ret = mb86_write32(b, TCARD_BAUD, 0xba7f);
	if (ret)
		return ret;
	b->ops->msleep(b->priv, 2);
	ret = update_bits(b, TCARD_LINES, 0, 2);
	if (!ret)
		ret = mb86_write32(b, TCARD_RECV_LRC, 0x3b);
	if (!ret)
		ret = mb86_write32(b, TCARD_CWT, 9600);
	if (!ret)
		ret = mb86_write32(b, TCARD_BWT, 0);
	if (!ret)
		ret = mb86_write32(b, TCARD_IRQ_MASK, 0x1ff);
	if (ret)
		return ret;
	b->ops->msleep(b->priv, 1);
	return update_bits(b, TCARD_LINES, 0, 4);
}
