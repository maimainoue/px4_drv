/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * ut100b_core.h - Quixun QRS-UT100B (ASICEN ASV5211 + ASIE5606) の共通層 (地上波の受信とカード)
 *
 * OS に依存しない。USB の制御転送と時刻は、HZ2W の共通層 (hz2w_core.h) の struct asv5211_ops で受ける。
 * 同じ ASV5211 と ASIE5606 を使うため、firmware の送信、周期処理、内蔵カードの処理は HZ2W の共通層をそのまま使い、
 * この層は、復調器、チューナー、TS の設定と、TS の暗号の解除だけを持つ。
 *
 * 手順と値 (復調器とチューナーの初期化表、GPIO の順と待ち時間、周波数の式、TS フィルターの設定、DES の鍵) は、
 * 次の資料による。実機 (docs/devices/ut100b.md) では、ここの手順で TS が欠けなく取れることを確認した。
 *   - recfriio (Copyright (c) 2008 FUKAUMI Naoki、2 条項 BSD): recfriior5/Hdp.cpp。
 *     UT100B と HDP の対応は tslroom (2012)、stz2012 (2016) による追加。
 *   - waya0125/recfriio (MIT、Copyright (c) 2026 waya0125): internal/ut100b、internal/asie5606、internal/asv5211。
 *     レジスタの名前、0x1c の読み直し、C/N の式、受け始めのデータを捨てる処理、DES を外す処理。
 *   - Till0196/coax (Apache-2.0 OR GPL-2.0-or-later): ASIE5606 の手順。
 * 2 条項 BSD の条文は、このファイルの末尾にある。
 */
#ifndef UT100B_CORE_H
#define UT100B_CORE_H

#include "hz2w_core.h"
#include "asie5606_stream.h"

#define UT100B_USB_VENDOR 0x3275
#define UT100B_USB_PRODUCT 0x7020

/* TS が来る bulk IN のエンドポイントと、受信の設定 (recfriio の HDP の設定と同じ) */
#define UT100B_STREAM_ENDPOINT 0x81
#define UT100B_URB_COUNT 32
#define UT100B_URB_SIZE 16384

/* 受け始めに捨てるバイト数。機器の中に前回の受信の終わり (13 KB 以内) が残っていて、先に出てくる。 */
#define UT100B_STALE_DISCARD_BYTES (2 * UT100B_URB_SIZE)

#ifdef __cplusplus
extern "C" {
#endif

/*
 * 機器の起動: 基板の電源、チューナーと復調器の初期化、ASIE5606 のリセットと TS の暗号の設定。
 * warm (3275:7020) の機器に対して呼ぶ。成功したら、周期処理 (hz2w_keepalive_*) を直ちに始める必要がある。
 * 内蔵カード用の hz2w_card は、ut100b_card_init() で作る。
 */
int ut100b_board_open(struct asv5211_bridge *bridge);

/*
 * 閉じる手順 (受信の停止、フィルターのリセット、カード側のレジスタを 0、チューナーの電源を切る)。
 * 周期処理を止める前に呼ぶ。失敗しても最後まで進める。
 */
void ut100b_board_close(struct asv5211_bridge *bridge);

/* 地上波の中心周波数 (kHz) を選局する。freq_khz は 473143 など (UHF 13ch の中心)。TS は流し始めない (ut100b_stream_start)。 */
int ut100b_tune(struct asv5211_bridge *bridge, unsigned int freq_khz);

/*
 * TS を流し始める (TS フィルターの設定と、受信の開始)。機器の中の FIFO (約 260 KB) は、始めた時点から溜まり、読み出されないと
 * 満杯のまま止まるため、ロックと安定の待ちが済み、読み出し (URB) を始める直前に呼ぶ。
 */
int ut100b_stream_start(struct asv5211_bridge *bridge);

/* 受信を止める (チャンネルの切り替えの前、読み出しを止めるとき、または閉じる前)。 */
int ut100b_stream_stop(struct asv5211_bridge *bridge);

/* 復調器が地上波を捕まえているか (TC90522 と同じ判定: レジスタ 0x80 の bit 3、5 が 0、かつレジスタ 0xb0 の下位 4 ビットが 8 以上)。 */
int ut100b_is_locked(struct asv5211_bridge *bridge, bool *locked);

/* 復調器の C/N の生の値 (24 ビット)。 */
int ut100b_read_cndat(struct asv5211_bridge *bridge, u32 *cndat);

/* 内蔵カードの hz2w_card を、UT100B 用に初期化する (TS の暗号の設定を壊さないよう、ASIE5606 を初期値へ戻さない)。 */
void ut100b_card_init(struct hz2w_card *card, struct asv5211_bridge *bridge);

/*
 * TS の暗号の解除 (ASIE5606 が USB 転送でかける DES) と、188 バイトへの区切りは、HZ2W と共有する asie5606_stream.h にある。
 *
 * aligner が 1 回の入力から出す最大の長さ。持ち越した 2 パケット分 (376 バイト未満) と、1 回の URB の入力を合わせて、
 * 188 バイトに切り捨てた値が収まる。出力の領域は、この長さ以上にする。
 */
#define UT100B_ALIGNED_OUT_SIZE (UT100B_URB_SIZE + ASIE5606_TS_PACKET_SIZE * 2)

#ifdef __cplusplus
}
#endif

/*
 * recfriio の 2 条項 BSD (Copyright (c) 2008 FUKAUMI Naoki):
 *
 * Redistribution and use in source and binary forms, with or without modification, are permitted provided that
 * the following conditions are met:
 * 1. Redistributions of source code must retain the above copyright notice, this list of conditions and the
 *    following disclaimer.
 * 2. Redistributions in binary form must reproduce the above copyright notice, this list of conditions and the
 *    following disclaimer in the documentation and/or other materials provided with the distribution.
 *
 * THIS SOFTWARE IS PROVIDED BY THE AUTHOR ``AS IS'' AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 * LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO
 * EVENT SHALL THE AUTHOR BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL
 * DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR
 * PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 * LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN
 * IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 */

#endif
