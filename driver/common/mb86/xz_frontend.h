/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef MB86_XZ_FRONTEND_H
#define MB86_XZ_FRONTEND_H

#include "mb86_core.h"

/*
 * GV-MVP/XZ 系のフロントエンド: 復調器 TC90512 (TC90522 系。I2C 0x18 が地上波、
 * 0x19 が衛星) と、その中継 (データ先頭の 0xFE 0xC0) の先のチューナーモジュール
 * (Sony SMT-LJ100)。I2C は SoC のコントローラ直接駆動 (mb86_i2c) を使う。
 * 表と手順は recmb86 の XZ フロントエンド (実機確認済み) が正。
 * 各項目の送信の後には、ファームウェアの再生と同じ 2 ミリ秒の間隔を空ける。
 */

#ifdef __cplusplus
extern "C" {
#endif

/* 前面の初期化の列 (58 件) を再生する */
int mb86_xz_fe_init(struct mb86_bridge *b);
/* 選局の列 (18 件)。ch は UHF 物理チャンネル (13〜62)、中心 = 473143+(ch-13)*6000 kHz */
int mb86_xz_fe_tune(struct mb86_bridge *b, unsigned int ch);
/* 周波数 (kHz) で選局する。確認済みの範囲 (UHF 470000〜770000 kHz) の外は -EINVAL */
int mb86_xz_fe_tune_freq(struct mb86_bridge *b, u32 freq_khz);
/* ロック判定: (0x80 & 0x28) == 0 かつ (0xB0 & 0x0F) >= 8 */
int mb86_xz_fe_locked(struct mb86_bridge *b, bool *locked);
/* C/N の生の値 (復調器 0x8B から 3 バイト。小さいほど良い) */
int mb86_xz_fe_signal_raw(struct mb86_bridge *b, u32 *raw);
/* 復調器を休止させる (地上波 0x03 = 0x90、衛星 0x17 = 0x01) */
int mb86_xz_fe_sleep(struct mb86_bridge *b);

#ifdef __cplusplus
}
#endif

#endif /* MB86_XZ_FRONTEND_H */
