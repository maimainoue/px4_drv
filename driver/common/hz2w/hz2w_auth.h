/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * hz2w_auth.h - GV-MVP/HZ2W のチューナー直接 I2C の認証 (チャレンジ・レスポンス) の計算
 *
 * 入出力も状態も持たない純粋な関数。OS に依存しない。
 * 解除と選局のたびに、チューナー (I2C 0xc0) から読んだ 4 バイトの問い (直前の読み出し) から、
 * 書き込む 8 バイトの答えを作る。手順と検証の範囲は docs/devices/hz2w_records.md の「チャレンジ・レスポンス認証」を参照。
 *
 * 計算式の出典: musemugi1980/rechz2w の internal/tenbyte (MIT、Copyright (c) 2026 musemugi1980)。
 * 同氏がベンダーのドライバー (mtvManager.exe) の解析から書いた式を、C に写した。
 * 4 組のベンダーの通信記録との一致は、このリポジトリの試験 (tests/hz2w_auth_test.c) でも確かめる。
 */
#ifndef HZ2W_AUTH_H
#define HZ2W_AUTH_H

/* u8 と u32 の型は、OS ごとの定義を持つ asv5211.h から受ける */
#include "asv5211.h"

#define HZ2W_AUTH_CHALLENGE_SIZE 4
#define HZ2W_AUTH_RESPONSE_SIZE 8

#ifdef __cplusplus
extern "C" {
#endif

/* challenge (4 バイト) から response (8 バイト) を作る。同じ入力は、いつも同じ出力になる。 */
void hz2w_auth_response(const u8 challenge[HZ2W_AUTH_CHALLENGE_SIZE], u8 response[HZ2W_AUTH_RESPONSE_SIZE]);

#ifdef __cplusplus
}
#endif

#endif /* HZ2W_AUTH_H */
