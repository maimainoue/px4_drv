/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef MB86_XZ_TARGET_H
#define MB86_XZ_TARGET_H

#include "mb86_core.h"

#ifdef __cplusplus
extern "C" {
#endif

/*
 * GV-MVP/XZ / XZ2 / XZ3 (MB86H58A、チップ窓 MB8AC018) の記述子。
 * USB の製品 ID は 3 機種共通 (04bb:0530) で、扱いは同じ。実機確認は XZ2 のみ。
 * アドレスと定数は recmb86 の XZ ターゲット (実機確認済み) が正。
 * FZ と同じチップだが boot0 の版が違い、hook の位置と交換方式 (郵便受け) が異なる。
 * 交換の操作は xz_mailbox.h。
 */

#define MB86_XZ_USB_VENDOR 0x04bbu
#define MB86_XZ_USB_PRODUCT 0x0530u

/* 郵便受け (本体の領域内) と起動の書き込み先 */
#define MB86_XZ_MAILBOX_ADDRESS 0xe1180u
#define MB86_XZ_TRIGGER_ADDRESS 0xe11fcu
#define MB86_XZ_TRIGGER_VALUE 0x0e7du	/* アドレス上位 0x0E00 | マーカ 0x7D */

/* SDRAM のリング (FZ と同じ) */
#define MB86_XZ_RING_CPU 0x8138ec00u
#define MB86_XZ_RING_SIZE 0x30000u
#define MB86_XZ_RING_UNIT 192u

extern const struct mb86_target mb86_xz_target;

#ifdef __cplusplus
}
#endif

#endif /* MB86_XZ_TARGET_H */
