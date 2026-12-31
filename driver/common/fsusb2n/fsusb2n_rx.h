/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * fsusb2n_rx.h - 慶安 KTV-FSUSB2N / KTV-FSPCIE (EM2874、MB86A20S、TDA18211HD/C2) の受信の手順
 *
 * チューナーの型番は、基板の刻印が TDA18211HD/C2 で、機器が返す ID と Linux の tda18271 での名前が TDA18271HD/C2 (同じ系列)。
 * ここでは、識別の定数だけを 18271 と書き、基板の表記を TDA18211HD/C2 とする。
 *
 * ブリッジ (レジスター、I2C) は driver/common/bridge/em2874.h を使う。この層は、観測した I2C の列
 * (docs/20261206_fsusb2n_receiver_design.md の「観測の記録」) を、順序、値、待ちのまま再現する。
 * 復調器のレジスターの意味は確認しておらず、観測した値をそのまま送る。チューナーは、UHF 27ch の列を雛形にして、
 * チャンネルによって変わる 5 か所の書き込みだけを fsusb2n_tuner.h の計算で置き換える (UHF 13〜62ch)。
 *
 * 呼び出しの順序: em2874_init_bridge、em2874_card_reset (観測した順序。em2874.h)、
 * fsusb2n_rx_identify、fsusb2n_rx_tune、fsusb2n_rx_wait_lock、em2874_ts_enable(true)、
 * OS の API で SET_INTERFACE の alt 1。
 * 観測した停止の順序は、em2874_ts_enable(false)、fsusb2n_rx_standby、em2874_shutdown (ブリッジの終了列) の後に、alt 0。
 * Linux 版は、受信の停止 (em2874_ts_enable(false)、alt 0) を、ブリッジを閉じる (standby、shutdown) より先に行う。
 * alt 0 の位置は、観測した順序と異なる。
 */
#ifndef FSUSB2N_RX_H
#define FSUSB2N_RX_H

#include "../bridge/em2874.h"

/* I2C の宛先 (8 ビット表記) */
#define FSUSB2N_I2C_EEPROM 0xa0
#define FSUSB2N_I2C_DEMOD 0x20
#define FSUSB2N_I2C_TUNER 0xc0

/*
 * レジスター 0x06 は、観測では、I2C の書き込みの直前に毎回書かれていた (最初の EEPROM は 0x42、以後は 0x44)。
 * 意味は未確認で、書く回数を減らして動くかも確かめていないため、観測した回数のまま再現する。
 */
#define FSUSB2N_REG_I2C_CLOCK 0x06
#define FSUSB2N_I2C_CLOCK_EEPROM 0x42
#define FSUSB2N_I2C_CLOCK_DEFAULT 0x44

/* EEPROM のオフセット 0x006a の 2 バイト。この文書の対象の個体 (PID 0x0029) は 29 00 */
#define FSUSB2N_EEPROM_ID_OFFSET_HI 0x00
#define FSUSB2N_EEPROM_ID_OFFSET_LO 0x6a

/* チューナーのレジスター 0 の下位 7 ビット。TDA18271HD/C2 は 4 */
#define FSUSB2N_TUNER_ID_MASK 0x7f
#define FSUSB2N_TUNER_ID_TDA18271HD 0x04

/* 復調器 */
#define FSUSB2N_DEMOD_REG_GATE 0xfe /* チューナーの I2C を通すゲートと推定 (00 で開き、01 で閉じる) */
#define FSUSB2N_DEMOD_REG_STATE 0x0a
/*
 * 0x0a の値の推移 (観測): 2、5、6、7、8、9。9 になった直後に、観測した録画は 0x5f を書いて TS を始めた。
 * Linux の mb86a20s の同期と lock の段階 (7 と 8 以上) とは、値の区切りが違うため、観測した値で判定する。
 */
#define FSUSB2N_DEMOD_STATE_LOCKED 9
/* 観測した状態の確認の間隔 (ミリ秒)。復調器の初期化の後、最初の確認までも同じだけ待つ。 */
#define FSUSB2N_LOCK_POLL_MS 100U

/*
 * TS を有効にした直後に届く先頭のデータのうち、捨てるバイト数。TS を止めた時点で機器の FIFO に残った前の TS が、次の開始の先頭に出る。
 * 捨てないと、先頭の 4〜10 パケット目で連続性カウンターが飛ぶ (ホスト直結、24ch と 27ch の交互の選局で、60 周期のうち約 6 割)。
 * 実測 (ホスト直結、60 周期ずつ): 0 バイトは約 6 割の周期で CC の飛び、1536 バイトは 1 周期だけ TEI と CC (TEI が先頭の
 * 古いデータの影響かは未確認)、2048 / 3072 / 4096 バイトはすべて 0。最小の 2048 の 2 倍を採り、開始の遅れは 4096 バイトの受信時間だけで済む。
 * 開始が確定する前に完了した転送は、リングと同期器 (配信側) へ書かず、この量へ数える (Linux もホストも同じ)。開始が失敗したときに、
 * 確定前の TS を配信しないため。確定前に捨てる量は、確定までに完了した転送の分で、1 回の転送は最大 32768 バイトのため、4096 バイトを超え得る。
 */
#define FSUSB2N_TS_START_DISCARD_BYTES 4096U

/* 雛形にした、観測したチャンネル。UHF 27ch (557 MHz)。 */
#define FSUSB2N_CHANNEL_UHF27 27

/* チューナーの 1 回の書き込み (ゲートで囲む)。wait_ms は、この書き込みの前の待ち。 */
struct fsusb2n_tuner_step {
	u16 wait_ms;
	u8 len;
	u8 data[39];
};

#ifdef __cplusplus
extern "C" {
#endif

/*
 * 個体の識別。EEPROM が 29 00 (D2) で、チューナーのレジスター 0 が TDA18271HD/C2 のとき 0。
 * 読み出しの失敗はそのエラーを返す。値が違うときは -EOPNOTSUPP (この文書の対象外の個体)。
 */
int fsusb2n_rx_identify(struct em2874 *dev);

/*
 * 選局。チューナーの初期化、校正、選局 (53 回の書き込み) と、復調器の初期化 (271 回の書き込み) を、観測した順序と待ちで行う。
 * channel は UHF の 13〜62 (fsusb2n_tuner.h)。範囲外のときは、何も転送せず -EOPNOTSUPP。
 * 前のチャンネルの TS やバッファの端数を引き継がないため、呼び出し側は、TS を止めてから呼ぶ。
 * 途中で失敗したときは、その時点で中断して負の errno を返す。呼び出し側は、選局済みとして扱わない。
 * 機器が受理した書き込み (最後の復調器の書き込みで、完了の確認だけが失敗した場合を含む) は、機器に残り得るため、
 * 次の選局は、チューナーと復調器の初期化からやり直す。
 */
int fsusb2n_rx_tune(struct em2874 *dev, unsigned int channel);

/*
 * 復調器の状態 (0x0a) が FSUSB2N_DEMOD_STATE_LOCKED 以上になるまで待つ。timeout_ms は、この操作全体の絶対期限
 * (呼び出し時点からの時間)。期限までに達しないときは -ETIMEDOUT。最後に読んだ値を *state へ入れる (NULL 可)。
 */
int fsusb2n_rx_wait_lock(struct em2874 *dev, u32 timeout_ms, u8 *state);

/*
 * 復調器の状態 (0x0a) を 1 回読む (待たない)。同期の判定は FSUSB2N_DEMOD_STATE_LOCKED 以上。
 * ホストが、自分の期限と待ちでロックを確認するために使う。
 */
int fsusb2n_rx_read_state(struct em2874 *dev, u8 *state);

/* 録画の終了で、チューナーへ観測した書き込み (レジスター 5 へ 0xdd) を行う。TS を止めた後に呼ぶ。 */
int fsusb2n_rx_standby(struct em2874 *dev);

#ifdef __cplusplus
}
#endif

#endif
