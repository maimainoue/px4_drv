/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * hz2w_rx.h - I-O DATA GV-MVP/HZ2W (ASICEN ASV5211 + ASIE5606B + 地上波 2 系統) の受信の共通層
 *
 * 復調器の初期化、解除 (TS の暗号のシードと、チューナー直接 I2C の認証)、選局、ロックと C/N の読み出し、
 * ストリームの開始と停止を、ASV5211 のブリッジの要求の列として出す。OS に依存せず、制御転送と時刻は
 * struct asv5211_ops のコールバックで受けるため、ホストの実装と自動試験 (模擬機材) が同じコードを使う。
 * TS のバルク転送 (URB の管理)、DES の解除、同期の判定は、この層に含まない (asie5606_stream、ts_sync を使う)。
 *
 * 呼び出し側は、制御転送の列を 1 つずつ通す (周期処理 hz2w_keepalive_* と同じ bus の排他の中で呼ぶ)。
 * この層の関数は、状態を持たない。失敗した関数は、その時点で止まり、続きの要求を出さない。
 *
 * 呼び出しの順序は、docs/20261201_hz2w_receiver_design.md の D4 に従う。
 *   1. hz2w_rx_demod_init (チューナー 1 のときは、先に チューナー 0 の復調器を初期化する)
 *   2. hz2w_rx_unlock
 *   3. hz2w_rx_tune
 *   4. (呼び出し側が) バルク IN の URB を並べる
 *   5. hz2w_rx_stream_start (フィルタ経路と 0x06)
 *   6. hz2w_rx_wait_lock (絶対期限)
 *   停止は hz2w_rx_stream_stop。
 * 順序を入れ替えると、ロックしても TS が 0 になることが、rechz2w の作者によって記録されている。
 *
 * 手順と値は musemugi1980/rechz2w の internal/frontend と internal/stream (MIT、Copyright (c) 2026 musemugi1980)、
 * 同氏が出典とした waya0125/recgvmvp (MIT) と DTH10-series-driver (MIT) の表、
 * docs/devices/hz2w_records.md の実機の確認による。
 */
#ifndef HZ2W_RX_H
#define HZ2W_RX_H

#include "asv5211.h"

#define HZ2W_RX_TUNERS 2

/* 復調器の I2C アドレス (チューナー 0 は 0x30、1 は 0x34)。範囲外は 0。 */
#define HZ2W_RX_DEMOD_ADDR(tuner) ((tuner) == 0 ? 0x30 : (tuner) == 1 ? 0x34 : 0)

/* TS のバルク IN エンドポイント (チューナー 0 は 0x81、1 は 0x82) */
#define HZ2W_RX_BULK_ENDPOINT(tuner) (0x81 + (tuner))

/* 選局できる周波数の範囲 (Hz)。773.142857 MHz (62ch) を含むため、上限は 774 MHz。 */
#define HZ2W_RX_FREQ_MIN_HZ 90000000u
#define HZ2W_RX_FREQ_MAX_HZ 774000000u

/* ロックの待ちの間隔 (ミリ秒) */
#define HZ2W_RX_LOCK_POLL_MS 250

#ifdef __cplusplus
extern "C" {
#endif

/* 地上波の UHF の物理チャンネル (13〜62) の中心周波数 (Hz)。範囲外は -EINVAL。 */
int hz2w_rx_uhf_channel_hz(unsigned int channel, u32 *hz);
/* 周波数 (Hz) を、チューナーに書く 1/64 MHz 単位の値にする ((kHz * 64 + 500) / 1000) */
u16 hz2w_rx_freq_code(u32 hz);

/*
 * 1 系統の復調器とチューナーの初期化。電源 (I2C 0x80) を入れ、復調器とチューナーの表を送って戻す。
 * チューナー 1 の復調器 (0x34) は、チューナー 0 の復調器 (0x30) の初期化で作られる状態に依存するため、
 * 呼び出し側が先に tuner = 0 で呼ぶ。
 */
int hz2w_rx_demod_init(struct asv5211_bridge *bridge, unsigned int tuner);

/*
 * 解除。両系統の ASIE5606B (0x4a、0x4c) の TS の暗号のシード (レジスタ 0x10-0x1f) へ 0 を書き、
 * レジスタ 0x05 へ 0xa0 を書き、チューナー直接 I2C の認証 (hz2w_auth) を行う。1 系統目には、
 * カードのセッションの命令 (IFS 要求とカード情報の問い合わせ) も送る。
 * シードが全部 0 のときの TS の暗号の鍵は、asie5606_stream の鍵と同じ (UT100B と rechz2w で確認済み)。
 */
int hz2w_rx_unlock(struct asv5211_bridge *bridge);

/* 周波数 (Hz) へ選局する。範囲外は、要求を出さずに -EINVAL。ロックの確認は hz2w_rx_wait_lock。 */
int hz2w_rx_tune(struct asv5211_bridge *bridge, unsigned int tuner, u32 hz);

/* 復調器のロックを 1 回読む。locked の条件は、0x80 の下位 6 ビットが 0 で、0xb0 の下位 4 ビットが 8 以上。 */
int hz2w_rx_lock(struct asv5211_bridge *bridge, unsigned int tuner, bool *locked, u8 *reg80, u8 *regb0);

/*
 * ロックを、絶対期限 (呼び出した時刻から timeout_ms) まで待つ。HZ2W_RX_LOCK_POLL_MS おきに読み、
 * ロックすれば 0。期限を過ぎてもロックしなければ -ETIMEDOUT (最後の読み値を reg80、regb0 へ返す)。
 * 期限は、1 回の読み出しの途中でも延びない。読み出しが失敗したときは、その負のエラーを返す。
 */
int hz2w_rx_wait_lock(struct asv5211_bridge *bridge, unsigned int tuner, unsigned int timeout_ms,
		      u8 *reg80, u8 *regb0);

/* C/N の生の値 (レジスタ 0x8b-0x8d の 24 ビット) と、dB の 100 倍 (5〜35 dB に丸める。生の値が 0 なら 25 dB) */
int hz2w_rx_cnr_raw(struct asv5211_bridge *bridge, unsigned int tuner, u32 *raw);
u32 hz2w_rx_cnr_centi_db(u32 raw);

/*
 * ストリームの開始。フィルタ経路 (フィルタ表の読み出し 0x04、リセット 0x09、150 ミリ秒の待ち、
 * フィルタの書き込み 0x05 を 3 回) と、状態の読み出し 0x06。呼び出し側は、この前にバルク IN の URB を
 * 並べておく (URB が待っているときのリセットで、機器が TS を流し始める)。
 */
int hz2w_rx_stream_start(struct asv5211_bridge *bridge, unsigned int tuner);
/* ストリームの停止 (要求 0x07) */
int hz2w_rx_stream_stop(struct asv5211_bridge *bridge, unsigned int tuner);

#ifdef __cplusplus
}
#endif

#endif /* HZ2W_RX_H */
