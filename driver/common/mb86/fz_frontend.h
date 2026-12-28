/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef MB86_FZ_FRONTEND_H
#define MB86_FZ_FRONTEND_H

#include "mb86_core.h"

/*
 * GV-MVP/FZ 系のフロントエンド (Sony MJ111 チューナーモジュール)。
 * I2C は SoC のコントローラ直接駆動 (mb86_i2c_transfer) で復調器 (7 ビットアドレス 0x18) へ届ける。
 * 純正プロキシ (ベンダー要求 0xBD) は boot0 状態では応答しないため使わない。
 * 復調器への書きは [レジスタ, 値]、チューナーへの書きは復調器の中継 [0xFE, 0xC0, レジスタ, 値]。
 * 初期化と選局の表は recmb86 で FZ の実 TS が取れたもの。
 */

#ifdef __cplusplus
extern "C" {
#endif

/* ソフトウェアリセット -> 復調器初期化 -> チューナー初期化。*reg03 には復調器レジスタ 0x03 の読み値を返す。 */
int mb86_fz_fe_init(struct mb86_bridge *b, u8 *reg03);
/* 物理チャンネル (UHF 13..52) へ選局し、ロックを最大 2 秒待つ。*raw には信号強度の生値 (レジスタ 0x8B-0x8D) を返す。 */
int mb86_fz_fe_tune(struct mb86_bridge *b, unsigned int channel, bool *locked, u32 *raw);
/* 中心周波数 (kHz) で選局する版。周波数から物理チャンネルへ換算し、チャンネルの中心と 3 MHz 以上ずれる周波数は -EINVAL。 */
int mb86_fz_fe_tune_freq(struct mb86_bridge *b, u32 freq_khz, bool *locked, u32 *raw);
/* ロック状態を 1 回だけ判定する (判定中は未ロックとして返す)。 */
int mb86_fz_fe_locked(struct mb86_bridge *b, bool *locked);
/* 信号強度の生値 (レジスタ 0x8B-0x8D を 1 つの値に並べたもの)。 */
int mb86_fz_fe_signal_raw(struct mb86_bridge *b, u32 *raw);
/* 物理チャンネルから中心周波数 (kHz) と PLL 分周値を返す。 */
void mb86_fz_pll_divider(unsigned int channel, u32 *freq_khz, u32 *divider);

#ifdef __cplusplus
}
#endif

#endif /* MB86_FZ_FRONTEND_H */
