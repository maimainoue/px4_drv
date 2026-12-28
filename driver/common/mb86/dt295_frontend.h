/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef MB86_DT295_FRONTEND_H
#define MB86_DT295_FRONTEND_H

#include "mb86_core.h"

/*
 * PIX-DT295 / DT195 のフロントエンド (地上波)。
 * 復調器は TC90522 系 (I2C 0x10)、チューナーは MxL603 系で復調器の中継の先。
 * DT195 は復調器が TC90532XBG だが、同じ初期化と選局でロックすることが実機で
 * 確認されている。I2C は mb86_i2c (SoC のコントローラ直接駆動) を使う。
 * C/N の生値は小さいほど良い (FZ の MJ111 とは向きが違う)。
 */

#ifdef __cplusplus
extern "C" {
#endif

/* チップ側の設定と I2C コントローラの準備 (選局より前に 1 回) */
int mb86_dt295_board_open(struct mb86_bridge *b);
int mb86_dt295_fe_init(struct mb86_bridge *b);
/* 中心周波数 (kHz) での選局。範囲は 90,000〜770,000 kHz */
int mb86_dt295_fe_tune_freq(struct mb86_bridge *b, u32 freq_khz);
/* 物理チャンネル (13〜52) での選局 */
int mb86_dt295_fe_tune(struct mb86_bridge *b, unsigned int channel);
int mb86_dt295_fe_locked(struct mb86_bridge *b, bool *locked);
/* C/N の生値 (3 バイト)。小さいほど良い */
int mb86_dt295_fe_signal_raw(struct mb86_bridge *b, u32 *raw);

#ifdef __cplusplus
}
#endif

#endif /* MB86_DT295_FRONTEND_H */
