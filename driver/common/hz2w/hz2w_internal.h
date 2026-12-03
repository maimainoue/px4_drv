/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef HZ2W_INTERNAL_H
#define HZ2W_INTERNAL_H

#include "hz2w_core.h"
#include "asv5211_internal.h"

/* 1 系統目のカードインターフェース IC (ASIE5606B) の I2C アドレス */
#define HZ2W_ASIE_ADDR 0x4a

/* 1 系統目の ASIE5606B のリセット (GPIO のパルス) と、要求 0x23、0x21 の再投入。レジスタが初期値に戻る。 */
int hz2w_card_ic_reset(struct asv5211_bridge *b);

#endif
