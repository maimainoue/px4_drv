/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef MB86_TORNE_FRONTEND_H
#define MB86_TORNE_FRONTEND_H

#include "mb86_core.h"

/*
 * torne (CECH-ZD1) のフロントエンド: DiB8096 (DiB8000 復調器 + DiB0090
 * チューナー)。I2C は SoC のコントローラ直接駆動 (mb86_i2c) を使い、復調器は
 * 7 ビットアドレス 0x09、チューナーは 0x60 (復調器のゲート越し)。
 * 手順とレジスタ列は recmb86 の torne_dib / torne_tun (Linux の dib8000 /
 * dib0090 / dibx000_common の移植) が正。対象は 13 セグメント ISDB-T・6 MHz
 * のみ。
 *
 * 前提として mb86_torne_board_open (クロック設定、I2C 初期化、復調器リセット)
 * が済んでいること。状態は struct mb86_torne_fe に持ち、呼び出し側が用意する。
 * 最初のバスエラーは状態へ残し、以後のアクセスは飛ばす (原典の sticky な
 * エラー保持と同じ)。
 */

#ifdef __KERNEL__
typedef s16 mb86_torne_s16;
typedef s32 mb86_torne_s32;
typedef s8 mb86_torne_s8;
#else
typedef int16_t mb86_torne_s16;
typedef int32_t mb86_torne_s32;
typedef int8_t mb86_torne_s8;
#endif

/* ISDB-T の 1 レイヤー分 (原典の dibLayer) */
struct mb86_torne_layer {
	int fec;
	int modulation;
	u8 interleaving;
	u8 segment_count;
};

/* 選局チャンネル (原典の dibChannel) */
struct mb86_torne_channel {
	int delivery_system;
	u32 frequency;		/* Hz */
	u32 bandwidth_hz;
	int inversion;
	int transmission_mode;
	int guard_interval;
	u8 isdbt_partial;
	u8 isdbt_sb_mode;
	u8 isdbt_layer_enabled;
	struct mb86_torne_layer layer[3];
};

struct mb86_torne_fe {
	int err;		/* 最初のバスエラー (負の errno)。0 でなければ以後のアクセスは飛ばす */
	u64 start_ms;		/* 初期化時の now_ms (相対時刻の起点) */
	bool asleep;
	struct mb86_torne_channel c;

	/* 復調器 */
	u16 master_base;
	u16 master_selected;
	u8 master_gate;		/* 開いているゲートの 8 ビットアドレス、閉じているとき 0 */
	u16 wbd_ref;
	u8 current_band;
	int current_agc;	/* AGC 設定表の添字。-1 は未設定 */
	u32 timf;
	u32 timf_default;
	u8 differential_constellation;
	int diversity_onoff;
	u16 revision;
	u8 isdbt_cfg_loaded;
	int tune_state;		/* 復調器と AGC の状態機械 (原典の tuneState) */
	mb86_torne_s32 status;
	u16 current_demod_bw;
	u16 seg_mask;
	u16 seg_diff_mask;
	u16 mode;
	u8 layer_b_nb_seg;
	u8 layer_c_nb_seg;
	int channel_parameters_set;
	int autosearch_state;
	int found_nfft;
	int found_guard;
	u8 symbol_duration;
	u64 timeout_ms;
	u8 longest_intl_layer;
	int output_mode;
	u16 cfg_gpio_dir;
	u16 cfg_gpio_val;
	int cfg_output_mode;

	/* チューナー */
	u8 t_current_band;
	int t_tune_state;
	u32 t_current_rf;	/* kHz */
	u16 t_wbd_offset;
	mb86_torne_s16 t_wbd_target;
	mb86_torne_s16 t_rf_gain_limit;
	mb86_torne_s16 t_current_gain;
	u8 t_agc_step;
	u8 t_agc_freeze;
	u16 t_gain[2];
	u16 t_gain_reg[4];
	const u16 *t_rf_ramp;
	unsigned int t_rf_ramp_len;
	const u16 *t_bb_ramp;
	unsigned int t_bb_ramp_len;
	u16 t_bb1_def;
	u16 t_rf_lt_def;
	mb86_torne_s8 t_step;
	mb86_torne_s16 t_adc_diff;
	mb86_torne_s16 t_min_adc_diff;
	mb86_torne_s8 t_captrim;
	mb86_torne_s8 t_fcaptrim;
	int t_dc_p1g;		/* DC 較正表の選択 (0: 標準、1: P1G) */
	int t_dc_next;
	u16 t_bb6, t_bb7;
	int t_tune_table;	/* 選局表の種類 (torne_frontend.c の TT_*) */
	int t_tune_index;	/* 選局表の添字。-1 は未設定 */
	int t_pll_table;	/* PLL 表の種類 (0: 標準、1: P1G) */
	int t_pll_index;	/* PLL 表の添字。-1 は未設定 */
	u8 t_tuner_is_tuned;
	u8 t_id_version;
	u8 t_id_product;
	u8 t_id_p1g;
	u8 t_id_in_soc;
	u32 t_rf_request;
	u8 t_current_standard;
	u8 t_calibrate;
	u32 t_rest;
	u16 t_bias;
	mb86_torne_s16 t_temperature;
	u8 t_wbd_calibration_gain;
	u16 t_wbd_mux;
};

#ifdef __cplusplus
extern "C" {
#endif

/* DiB8096 を同定・初期化し、TS 出力をパラレル・ゲートモードにする */
int mb86_torne_fe_init(struct mb86_bridge *b, struct mb86_torne_fe *fe);
/* UHF 物理チャンネル (13〜62) へ選局する。中心 = 473143+(ch-13)*6000 kHz */
int mb86_torne_fe_tune(struct mb86_bridge *b, struct mb86_torne_fe *fe, unsigned int channel);
/* 中心周波数 (kHz) で選局する。470000〜770000 の外は -EINVAL。
 * 戻り値は転送の成否で、ロックしたかは mb86_torne_fe_status で見る */
int mb86_torne_fe_tune_freq(struct mb86_bridge *b, struct mb86_torne_fe *fe, u32 freq_khz);
/*
 * 現在のロック状態を読む (原典の TorneDibReadStatus)。
 * locked は FE_HAS_LOCK 相当。cnr_x100 は 0.01 dB 単位で、ロックしているとき
 * だけ有効 (ロックしていないときは 0 を返す)。strength_dbm_x1000 は
 * 0.001 dBm 単位で常時有効。不要な出力には NULL を渡せる。
 */
int mb86_torne_fe_status(struct mb86_bridge *b, struct mb86_torne_fe *fe, bool *locked, int *cnr_x100, int *strength_dbm_x1000);

#ifdef __cplusplus
}
#endif

#endif /* MB86_TORNE_FRONTEND_H */
