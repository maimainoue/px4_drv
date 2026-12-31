/* SPDX-License-Identifier: GPL-2.0-or-later */
/*
 * fsusb2n_tuner.h - 慶安 KTV-FSUSB2N / KTV-FSPCIE のチューナー (TDA18211HD/C2) の周波数に依存する値の計算
 *
 * 入出力を持たない計算だけの層。UHF 13〜62ch の中心周波数 (473.142857 MHz + 6 MHz x (ch-13)) から、
 * 選局の列のうち、チャンネルによって変わる値だけを求める。列の他の部分はチャンネルによらず同一で、
 * UHF 13、20、27、28、35、40、45、52、62ch の 9 つを、第三者製の recfsusb2n の usbmon の記録と照らして確認した
 * (docs/20261206_fsusb2n_receiver_design.md の「チューナーの周波数の計算」)。
 *
 * 表の値は Linux の drivers/media/tuners/tda18271-maps.c (GPL-2.0-or-later、Copyright (C) 2007, 2008
 * Michael Krufky) の TDA18271C2 用の表から、UHF の範囲に当たる行だけを写した。
 */
#ifndef FSUSB2N_TUNER_H
#define FSUSB2N_TUNER_H

#include "../bridge/em2874.h"

#define FSUSB2N_CHANNEL_UHF_MIN 13
#define FSUSB2N_CHANNEL_UHF_MAX 62

/* チャンネルによって変わる、チューナーのレジスターへ書く値 */
struct fsusb2n_tuner_params {
	u8 ep2; /* RF バンドとゲインテーパー。EP2 (レジスター 4) */
	u8 ep5_ir; /* イメージ除去の測定の選択。EP5 (レジスター 7) の下位 3 ビット */
	u8 km; /* RF フィルターの K と M。EB13 (レジスター 0x1c) のビット 6〜2 */
	u8 cal_pd; /* 校正用 PLL の CPD (レジスター 8) */
	u8 cal_div[3]; /* CD1〜CD3 (レジスター 9〜0xb) */
	u8 main_pd; /* メイン PLL の MPD (レジスター 0xc)。IF ノッチ (0x80) と、観測した 0x08 を含む */
	u8 main_div[3]; /* MD1〜MD3 (レジスター 0xd〜0xf) */
};

#ifdef __cplusplus
extern "C" {
#endif

/*
 * channel (UHF の 13〜62) の値を求める。範囲外のときは -EOPNOTSUPP (VHF、CATV は対象外)。
 * 校正用 PLL は中心周波数 + 3 MHz、メイン PLL は + 4 MHz (IF 4 MHz の DVB-T 8 MHz 設定。観測)。
 */
int fsusb2n_tuner_calc(unsigned int channel, struct fsusb2n_tuner_params *params);

/*
 * 周波数 (kHz) から UHF のチャンネルを求める。中心周波数 (473143 + 6000 x (ch - 13)) との差が
 * FSUSB2N_FREQ_TOLERANCE_KHZ 以内のときだけ成功し、範囲外では -EINVAL。
 * このチューナーは、チャンネルごとの固定の列で選局するため、中心から外れた周波数へは合わせられない。
 */
#define FSUSB2N_FREQ_TOLERANCE_KHZ 1000U
int fsusb2n_tuner_channel_from_khz(u32 khz, unsigned int *channel);

#ifdef __cplusplus
}
#endif

#endif
