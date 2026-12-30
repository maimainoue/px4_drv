/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef MB86_XZ_BOARD_H
#define MB86_XZ_BOARD_H

#include "mb86_core.h"

/*
 * GV-MVP/XZ 系のボード層: SoC 初期化表 (9 件) の再生。
 * 表は mAgicVISION 常駐ファームウェアの表から、px4_drv の xz_board.c の実機試験
 * (ddmin) で地上波の受信に必要と確かめた 9 件で、recmb86 の XZSoCReplay と同じ。
 * 0xFD8010 / 0xFD8014 は読み -> 計算 -> 語書きでだけ触る (FZ で実証済みの注意と同じ)。
 * 取り込みブロックとリングは FZ と同じ (mb86_fz_cap_* と MB86_FZ_RING_* を使う)。
 */

#ifdef __cplusplus
extern "C" {
#endif

/* SoC 初期化表 (9 件) を順に再生する */
int mb86_xz_board_open(struct mb86_bridge *b);

#ifdef __cplusplus
}
#endif

#endif /* MB86_XZ_BOARD_H */
