// SPDX-License-Identifier: GPL-2.0-only
#include "dt295_target.h"
#include "dt295_program_gen.h"

static const u8 chip_expect[] = { 'M', 'B', '8', 'A', 'C', '0', '3', '1' };
/* 起動直後の hook の原状 (手元の boot0 ダンプから転記。ダンプ自体はリポジトリに入れない) */
static const u8 hook_original[] = { 0xc4, 0x6d, 0x02, 0xb0, 0xa8, 0x10, 0xe3, 0x2b };

const struct mb86_target mb86_dt295_target = {
	.name = "dt295",
	.chip_address = 0x80000,
	.chip_expect = chip_expect,
	.chip_expect_len = sizeof(chip_expect),
	.state_address = 0x82008,
	.signature_address = 0,		/* DT295 系は署名の照合をしない */
	.signature = NULL,
	.signature_len = 0,
	.hook_address = 0xea6fc,
	.hook_len = sizeof(hook_original),
	.hook_original = hook_original,
	.hook_patch = mb86_dt295_stub,	/* 8 バイト全体がジャンプスタブ */
	.body_address = 0xe1000,
	.body = mb86_dt295_program,
	.body_len = MB86_DT295_PROGRAM_BYTES,
	.body_save_len = 512,
	.staging_address = 0xc4620,
	.packet_magic = 0x444e5431,	/* 'DNT1' */
	.exchange_marker = 0x0c7d,	/* アドレス上位 0x0C00 | マーカ 0x7D */
	.hook_write = MB86_HOOK_SINGLE,
	.card_third = 0,		/* PIN_WORDS なので使わない */
	.card_present_mode = MB86_CARD_PRESENT_IRQ_XOR_INSERT,
	.card_third_mode = MB86_CARD_THIRD_PIN_WORDS,
};
