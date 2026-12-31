/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef MB86_TORNE_TARGET_H
#define MB86_TORNE_TARGET_H

#include "mb86_core.h"

#ifdef __cplusplus
extern "C" {
#endif

#define MB86_TORNE_USB_VENDOR 0x054c
#define MB86_TORNE_USB_PRODUCT 0x04b2

/* 郵便受け (本体の領域内。XZ 系と同じ置き場と起動方法) */
#define MB86_TORNE_MAILBOX_ADDRESS 0xe1180u
#define MB86_TORNE_TRIGGER_ADDRESS 0xe11fcu
#define MB86_TORNE_TRIGGER_VALUE 0x0e7d
/* SDRAM のリング (CPU から見たアドレス。バス側は 0x00ae4000) */
#define MB86_TORNE_RING_CPU 0x80ae4000u
#define MB86_TORNE_RING_SIZE 0x600000u

extern const struct mb86_target mb86_torne_target;

/*
 * torne のカードのリセットと電源切断は専用の列 (レジスタの部分更新を含む) なので、
 * 共通の mb86_card の列は使わない (検出だけは mb86_card_detect が担う)。
 * 値は torne_card (driver/common/torne) と recmb86 で実証済みのもの。
 */
int mb86_torne_card_reset(struct mb86_bridge *b);
int mb86_torne_card_power_down(struct mb86_bridge *b);

#ifdef __cplusplus
}
#endif

#endif /* MB86_TORNE_TARGET_H */
