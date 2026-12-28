/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef MB86_FZ_BOARD_H
#define MB86_FZ_BOARD_H

#include "mb86_core.h"

/*
 * GV-MVP/FZ 系のボード層: SoC 初期化表の再生と取り込みブロック。
 * 表と設定列は recmb86 で FZ の実 TS が取れたもの (SoC 表は mAgicVISION 常駐ファームウェアの
 * 初期化表を読み解いた 26 記録、取り込みは同じ MB8AC018 の XZ で実機確認された設定列)。
 * 0xFD8010 / 0xFD8014 は読み -> 計算 -> 語書きでだけ触る (他のビットを潰す書き方や
 * boot0 のマスク付き書き込みでは機器が応答しなくなる。実測済み)。
 */

#define MB86_FZ_RING_BASE 0x8138ec00u	/* CPU アドレス */
#define MB86_FZ_RING_SIZE 0x30000u
#define MB86_FZ_UNIT_SIZE 192u		/* タイムスタンプ 4 バイト + TS 188 バイト */

#ifdef __cplusplus
extern "C" {
#endif

/* SoC 初期化表 (26 記録) を順に再生する。F10018 の type 5 の列には 1 秒の待ちが含まれる。 */
int mb86_fz_soc_replay(struct mb86_bridge *b);
/* 取り込みブロック: cap_start はリセット解除と設定 (書き込みが保持されるかも確かめる)、cap_run は位置を 0 に戻してライタを開始する (読み出し側が動いてから呼ぶ)。 */
int mb86_fz_cap_start(struct mb86_bridge *b);
int mb86_fz_cap_run(struct mb86_bridge *b);
int mb86_fz_cap_stop(struct mb86_bridge *b);
/* 書き込み位置 (リングの先頭からのバイト数) と、読み出し位置の更新 (192 の倍数)。 */
int mb86_fz_cap_wptr(struct mb86_bridge *b, u32 *wptr);
int mb86_fz_cap_set_rptr(struct mb86_bridge *b, u32 rptr);

#ifdef __cplusplus
}
#endif

#endif /* MB86_FZ_BOARD_H */
