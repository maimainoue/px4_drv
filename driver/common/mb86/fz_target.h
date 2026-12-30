/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef MB86_FZ_TARGET_H
#define MB86_FZ_TARGET_H

#include "mb86_core.h"

#ifdef __cplusplus
extern "C" {
#endif

/*
 * GV-MVP/FZ 系 (Fujitsu MB86H57A、チップ窓 MB8AC018) の記述子。
 * 対象は USB ID 04bb:0533 (GV-MVP/FZ)、04bb:0539 (GV-MVP/FZ/WH)、04bb:053e (GV-MVP/FZ-LO)、
 * 04bb:053d (GV-DTX051) の 4 機種。アドレスと契約は recmb86 の FZ ターゲットで実証したもの。
 * boot0 の実ダンプ自体はリポジトリへ入れない (照合に使う hook の原状と署名だけをここへ持つ)。
 */

#define MB86_FZ_USB_VENDOR 0x04bb
#define MB86_FZ_USB_PRODUCT_FZ 0x0533
#define MB86_FZ_USB_PRODUCT_FZ_WH 0x0539
#define MB86_FZ_USB_PRODUCT_FZ_LO 0x053e
#define MB86_FZ_USB_PRODUCT_DTX051 0x053d

extern const struct mb86_target mb86_fz_target;

#ifdef __cplusplus
}
#endif

#endif /* MB86_FZ_TARGET_H */
