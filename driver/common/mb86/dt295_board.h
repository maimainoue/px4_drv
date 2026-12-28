/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef MB86_DT295_BOARD_H
#define MB86_DT295_BOARD_H

#include "mb86_core.h"

/*
 * PIX-DT295 / DT195 の取り込みブロック (ベース 0x1900000)。
 *
 * 窓の変換即値 (0xEA3D8 / 0xE9EBC) を差し替えると、窓アドレス 0x80000 から
 * 取り込みブロックへ届く。設定値と並びは px4_drv の dt295_board.c と recmb86 で
 * 実証済みのもの。書き込みはすべて boot0 のマスク付き書き込みで行う。
 */

#define MB86_DT295_RING_BASE 0x0138ec00u	/* リングの物理アドレス */
#define MB86_DT295_RING_CPU 0x8138ec00u		/* 機材内プログラムへ渡すアドレス */
#define MB86_DT295_RING_SIZE 0x30000u
#define MB86_DT295_RING_UNIT 192u		/* タイムスタンプ 4 バイト + TS 188 バイト */

#ifdef __cplusplus
extern "C" {
#endif

/* 窓の変換即値を base へ差し替える (読み戻しで確かめる)。既定は 0x00F00000。 */
int mb86_dt295_window_set_base(struct mb86_bridge *b, u32 base);
int mb86_dt295_window_restore_base(struct mb86_bridge *b);
/* 窓を取り込みブロックへ向け直し、止めてから設定列を書く。ライタの開始は mb86_dt295_cap_run で分ける。 */
int mb86_dt295_cap_start(struct mb86_bridge *b);
int mb86_dt295_cap_stop(struct mb86_bridge *b);
int mb86_dt295_cap_run(struct mb86_bridge *b);
int mb86_dt295_cap_wptr(struct mb86_bridge *b, u32 *wptr);
int mb86_dt295_cap_set_rptr(struct mb86_bridge *b, u32 rptr);

#ifdef __cplusplus
}
#endif

#endif /* MB86_DT295_BOARD_H */
