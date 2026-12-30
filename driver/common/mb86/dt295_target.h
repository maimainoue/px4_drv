/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef MB86_DT295_TARGET_H
#define MB86_DT295_TARGET_H

#include "mb86_core.h"

#ifdef __cplusplus
extern "C" {
#endif

/*
 * PIX-DT295 Rev.01 / Rev.02 と PIX-DT195 (MB86M01、チップ窓 MB8AC031) の記述子。
 * アドレスと定数は recmb86 の DT295 ターゲット (実機確認済み) と、px4_drv の
 * driver/common/dt295 (dt295_program.c / dt295_board.c) が正。
 * Rev.01 と Rev.02 の違いは USB の製品 ID だけで、扱いは同じ。DT195 も boot0 の
 * 契約が DT295 と一致する実測があるため、同じ記述子で扱う。
 */

#define MB86_DT295_USB_VENDOR 0x06b8u
#define MB86_DT295_USB_PRODUCT_REV01 0x103bu
#define MB86_DT295_USB_PRODUCT_REV02 0x105cu
#define MB86_DT195_USB_PRODUCT 0x103au

extern const struct mb86_target mb86_dt295_target;

#ifdef __cplusplus
}
#endif

#endif /* MB86_DT295_TARGET_H */
