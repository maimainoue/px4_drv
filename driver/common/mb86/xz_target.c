// SPDX-License-Identifier: GPL-2.0-only
#include "xz_target.h"
#include "xz_program_gen.h"

static const u8 chip_expect[] = { 'M', 'B', '8', 'A', 'C', '0', '1', '8' };
/* boot0 の署名 (0xE9CE8)。FZ と同じバイト列だが、hook の位置が違う版を弾くため XZ でも照合する */
static const u8 signature[] = { 0xb4, 0x27, 0x9f, 0x8d, 0x00, 0x0c, 0x46, 0x00 };
/* 起動直後の hook の原状 (手元の boot0 ダンプから転記。ダンプ自体はリポジトリに入れない) */
static const u8 hook_original[] = { 0xc4, 0x0d, 0x02, 0xa0, 0xa8, 0x10, 0xe3, 0x0e };

const struct mb86_target mb86_xz_target = {
	.name = "xz",
	.chip_address = 0x80000,
	.chip_expect = chip_expect,
	.chip_expect_len = sizeof(chip_expect),
	.state_address = 0x82008,
	.signature_address = 0xe9ce8,
	.signature = signature,
	.signature_len = sizeof(signature),
	.hook_address = 0xe9f48,
	.hook_len = sizeof(hook_original),
	.hook_original = hook_original,
	.hook_patch = mb86_xz_stub,	/* 8 バイト全体がジャンプスタブ */
	.body_address = 0xe1000,
	.body = mb86_xz_program,
	.body_len = MB86_XZ_PROGRAM_BYTES,
	.body_save_len = 512,
	.staging_address = 0,		/* パケット交換は使わない (郵便受け方式) */
	.packet_magic = 0x585a3836,	/* 'XZ86'。郵便受け方式では使わない */
	.exchange_marker = 0,
	.hook_write = MB86_HOOK_FRONT_FIRST,
	.mailbox_address = MB86_XZ_MAILBOX_ADDRESS,
	.mailbox_ring_base = MB86_XZ_RING_CPU,
	.mailbox_ring_size = MB86_XZ_RING_SIZE,
	.card_third = 0,
	.card_present_mode = MB86_CARD_PRESENT_IRQ_BIT10,
	.card_third_mode = MB86_CARD_THIRD_FIXED,
};
