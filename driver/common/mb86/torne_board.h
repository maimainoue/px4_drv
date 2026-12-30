/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef MB86_TORNE_BOARD_H
#define MB86_TORNE_BOARD_H

#include "mb86_core.h"

#ifdef __cplusplus
extern "C" {
#endif

/*
 * torne の基板側: クロック設定、I2C 初期化、復調器リセットと、取り込みブロック。
 * 手順は torne_bridge (driver/common/torne) の clocks / i2c_init /
 * reset_demodulator / stream_setup に倣うが、codec コアとアドレス拡張は
 * 使わない (I2C は SoC のコントローラを直接駆動し、TS の送出は機材内
 * プログラムのポンプが担う)。値は recmb86 の torne ターゲットで実証済み。
 * torne の 16 ビットレジスタは語の上位 16 ビットにある。
 */

/* リングはバス側 0x00AE4000 から 0x600000 バイト。単位は 192 バイト */
#define MB86_TORNE_RING_BUS 0x00ae4000u
#define MB86_TORNE_RING_UNIT 192u

/* クロック設定 → I2C 初期化 → 復調器リセットの順に行う */
int mb86_torne_board_open(struct mb86_bridge *b);

int mb86_torne_cap_start(struct mb86_bridge *b);
int mb86_torne_cap_run(struct mb86_bridge *b);
int mb86_torne_cap_stop(struct mb86_bridge *b);
/* 書き込み位置は 0xD02038 (FZ / XZ の 0xD02028 とは別物) */
int mb86_torne_cap_wptr(struct mb86_bridge *b, u32 *pos);
/* 読み出し位置は 0xD0202C へ 192 バイト単位で書く */
int mb86_torne_cap_set_rptr(struct mb86_bridge *b, u32 rptr);

#ifdef __cplusplus
}
#endif

#endif /* MB86_TORNE_BOARD_H */
