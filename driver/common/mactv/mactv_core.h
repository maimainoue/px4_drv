/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * mactv_core.h - I-O DATA GV-MACTV (ASICEN ASV5211 + ASIE5606 + Sony SMT-MJ110) の共通層
 * (基板の起動、地上波の受信、内蔵カードの初期化)。
 *
 * OS に依存しない。USB の制御転送と時刻は struct asv5211_ops (asv5211.h) で受ける。
 * ブリッジの要求、TS の DES 解除と 188 バイトへの区切り、内蔵カードの交換は、
 * HZ2W／QRS-UT100B と共有する層 (asv5211、asie5606_stream、hz2w_card) が持ち、
 * この層は GV-MACTV の基板とフロントエンド (SMT-MJ110) の差だけを持つ。
 *
 * 手順と値は、recasv (musemugi1980/recasv) で GV-MACTV の実機確認をした記録による
 * (起動の順序、FE 電源の GPIO 列、初期化表、選局、ロック判定、ASIC の応答条件、
 * フィルタ経路、閉じる手順)。実機の記録の要約は docs/devices/mactv.md にある。
 */
#ifndef MACTV_CORE_H
#define MACTV_CORE_H

#include "hz2w_core.h"
#include "asie5606_stream.h"

#define MACTV_USB_VENDOR 0x04bb
#define MACTV_USB_PRODUCT 0x0523

/* 内蔵カードの IC (ASIE5606) の I2C アドレス。HZ2W／UT100B の 0x4a と異なる。 */
#define MACTV_ASIE_ADDR 0x48

/* TS が来る bulk IN のエンドポイント */
#define MACTV_STREAM_ENDPOINT 0x81

/* TS の URB の数と大きさ (QRS-UT100B と同じ値。実機の転送量は約 2 MB/秒) */
#define MACTV_URB_COUNT 32
#define MACTV_URB_SIZE 16384

/* aligner が 1 回の入力から出す最大の長さ (持ち越した 2 パケット分と、1 回の URB の入力) */
#define MACTV_ALIGNED_OUT_SIZE (MACTV_URB_SIZE + ASIE5606_TS_PACKET_SIZE * 2)

/*
 * 受け始めに捨てるバイト数。実機確認では、チャンネル切り替えの直後に前の
 * チャンネルのパケットが先頭の数パケットだけ残っていた (PAT の混入はなし)。
 * 前のチャンネルの TS を次のチャンネルへ引き継がないため、QRS-UT100B と
 * 同じ 32 KB (URB 2 つ分) を捨てる。約 174 パケット、受信量で約 16 ms 分で、
 * 自局の PAT が最初に出る位置 (切り替え確認で 316 から 606 パケット目)
 * より手前に収まる。
 */
#define MACTV_STALE_DISCARD_BYTES (2 * MACTV_URB_SIZE)

#ifdef __cplusplus
extern "C" {
#endif

/*
 * 機器の起動: 識別情報の確認、フロントエンドの電源と初期化、ASIC のリセットと版の確認まで。
 * warm (04bb:0523) の機器に対して呼ぶ。ASIC はフロントエンドの電源が入った後でなければ
 * 応答しないため、この順序を変えられない。成功したら、周期処理
 * (hz2w_keepalive_card_state_addr に MACTV_ASIE_ADDR を渡すものと
 * asv5211_keepalive_watchdog) を直ちに始める必要がある (止まると機器が USB から消える)。
 */
int mactv_board_open(struct asv5211_bridge *bridge);

/*
 * 閉じる手順 (受信の停止、ASIC のレジスタを 0、GPIO の後始末)。
 * 周期処理を止める前に呼ぶ。この手順の後に周期処理を止めても機器は USB に残る
 * (実機で確認)。失敗しても最後まで進める。
 */
void mactv_board_close(struct asv5211_bridge *bridge);

/* 地上波の中心周波数 (kHz) を選局する。freq_khz は 557143 など (UHF 27ch の中心)。TS は流し始めない。 */
int mactv_tune(struct asv5211_bridge *bridge, unsigned int freq_khz);

/* 復調器が地上波を捕まえているか (レジスタ 0x80 の bit 3、5 が 0、かつレジスタ 0xb0 の下位 4 ビットが 8 以上)。 */
int mactv_is_locked(struct asv5211_bridge *bridge, bool *locked);

/* 復調器の C/N の生の値 (24 ビット、レジスタ 0x8b から 0x8d)。 */
int mactv_read_cnr_raw(struct asv5211_bridge *bridge, u32 *raw);

/* C/N の生の値から 0.01 dB 単位への換算 (32.0 dB − raw / 2000)。 */
u32 mactv_cnr_centi_db(u32 raw);

/*
 * TS を出すための ASIC 側の仕上げ: レジスタ 0x05 へ 0x81 の書き込みと、
 * レジスタ 0x10 から 0x1f へのガード付きの 0 の書き込み。
 * これで ASIC の DES の鍵が、ホスト側の固定鍵 (asie5606_stream) と一致する状態になる。
 * 選局とロックの後、mactv_stream_start の前に呼ぶ。
 */
int mactv_prepare_stream(struct asv5211_bridge *bridge);

/*
 * TS を流し始める (フィルタ経路の設定と要求 0x06)。
 * 読み出し (URB) を始めてから呼ぶこと (機器側に TS が溜まる経路のため、
 * フィルタ経路より前に読み出しを張る順序が実機で確認された形)。
 */
int mactv_stream_start(struct asv5211_bridge *bridge);

/* 受信を止める (要求 0x07)。 */
int mactv_stream_stop(struct asv5211_bridge *bridge);

/*
 * 内蔵カードの hz2w_card を、GV-MACTV 用に初期化する (アドレス 0x48)。
 * 受信中も使うため、QRS-UT100B と同じく keep_ic_state を真にする
 * (ASIE5606 を初期値へ戻す手順は、TS の暗号の設定であるレジスタ 0x05 と
 * 0x10 から 0x1f を壊すため)。
 */
void mactv_card_init(struct hz2w_card *card, struct asv5211_bridge *bridge);

#ifdef __cplusplus
}
#endif

#endif /* MACTV_CORE_H */
