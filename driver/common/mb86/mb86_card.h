/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef MB86_CARD_H
#define MB86_CARD_H

#include "mb86_core.h"

/*
 * MB86 系の内蔵カードリーダーのレジスタエンジン (0xFEA000 台)。
 *
 * レジスタ配置と電源投入の 17 段・電源切断の 5 段は、DT295 / XZ の手順 (px4_drv の dt295_card / xz_card) と
 * recmb86 の card 実装で実証済みの並び。系統差は次の 2 点だけで、記述子 (struct mb86_target) へ閉じ込める:
 *  - カード検出の判定式 (FZ は IRQ bit10 単独)
 *  - リセット列の途中で LINES へ書く値 third (MB8AC018 系は 0 固定、MB8AC031 系は端子語由来)
 * ATR の読み取りと T=1 のフレーム処理は、この層には置かない (呼び出し側 / 上位のカード層が担当する)。
 */

#ifdef __cplusplus
extern "C" {
#endif

int mb86_card_detect(struct mb86_bridge *b, const struct mb86_target *target, bool *present);
/* 電源を入れ、UART を ATR 待ちにする (17 段、各段の後に待つ)。ATR の読み取りは呼び出し側が行う。 */
int mb86_card_reset(struct mb86_bridge *b, const struct mb86_target *target);
int mb86_card_power_down(struct mb86_bridge *b);

#ifdef __cplusplus
}
#endif

#endif /* MB86_CARD_H */
