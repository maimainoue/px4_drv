// SPDX-License-Identifier: GPL-2.0-only
/*
 * torne の DiB8096 (DiB8000 復調器 + DiB0090 チューナー) の制御。
 *
 * Copyright (C) 2005-9 DiBcom, SA et al   (Linux dib8000.c, dib0090.c, dibx000_common.c)
 * Port to Go: Copyright 2026 Till0196 (coax, internal/coaxd/demod/dib8096), GPL-2.0-only
 *
 * recmb86 の torne_dib.go / torne_tun.go / torne_dib_tables.go の移植で、
 * 関数構成とレジスタ番号 (復調器は 10 進、チューナーは 16 進) は原典に合わせる。
 * 13 セグメント ISDB-T・6 MHz のみを対象とする。
 * I2C は SoC のコントローラ直接駆動 (mb86_i2c_transfer) で、復調器は
 * 7 ビットアドレス 0x09、チューナーは 0x60。原典のアドレスは 8 ビット表記
 * (復調器 0x12、チューナー 0xC0) で、ゲート制御の値もその表記のまま使う。
 */
#include "torne_frontend.h"

#define DIB_I2C_ADDRESS 0x09	/* 復調器 (原典の 0x12 は 8 ビット表記) */
#define DIB_TUNER_ADDR7 0x60	/* チューナー (原典の 0xC0) */
#define DIB_TUNER_ADDR8 0xc0

/* バンド (dibx000_common.h) */
#define BAND_LBAND 0x01
#define BAND_UHF   0x02
#define BAND_VHF   0x04
#define BAND_SBAND 0x08
#define BAND_FM    0x10
#define BAND_CBAND 0x20

/* 出力モード (dib8000) */
#define OUTMODE_HIGH_Z 0
#define OUTMODE_PARALLEL_GATED 1
#define OUTMODE_PARALLEL_CONT 2
#define OUTMODE_DIVERSITY 4
#define OUTMODE_FIFO 5
#define OUTMODE_ANALOG_ADC 6
#define OUTMODE_SERIAL 7

/* ADC 状態 */
enum {
	ADC_SLOW_ON = 0,
	ADC_SLOW_OFF,
	ADC_ON,
	ADC_OFF,
	ADC_VBG_ENABLE,
	ADC_VBG_DISABLE
};

/* チューナーの状態機械 */
enum {
	TUNER_START = 10,
	TUNER_STEP_0 = 11,
	TUNER_STEP_1 = 12,
	TUNER_STEP_2 = 13,
	TUNER_STEP_3 = 14,
	TUNER_STEP_4 = 15,
	TUNER_STEP_5 = 16,
	TUNER_STEP_6 = 17,
	TUNER_STEP_7 = 18,
	TUNER_STOP = 19
};

/* AGC の状態機械 */
enum {
	AGC_START = 20,
	AGC_STEP_0 = 21,
	AGC_STEP_1 = 22,
	AGC_STEP_2 = 23,
	AGC_STEP_3 = 24,
	AGC_STEP_4 = 25,
	AGC_STOP = 26
};

/* 復調器の状態機械 */
enum {
	DEMOD_START = 30,
	DEMOD_STEP_1 = 31,
	DEMOD_STEP_2 = 32,
	DEMOD_STEP_3 = 33,
	DEMOD_STEP_4 = 34,
	DEMOD_STEP_5 = 35,
	DEMOD_STEP_6 = 36,
	DEMOD_STEP_7 = 37,
	DEMOD_STEP_8 = 38,
	DEMOD_STEP_9 = 39,
	DEMOD_STEP_10 = 40,
	DEMOD_STEP_11 = 41,
	DEMOD_SEARCH_NEXT = 51,
	DEMOD_STEP_LOCKED = 52,
	DEMOD_STOP = 53
};

/* 選局の状態値 */
#define STATUS_TUNE_FAILED 0
#define STATUS_TUNE_TIMED_OUT (-1)
#define STATUS_TUNE_TIME_TOO_SHORT (-2)
#define STATUS_TUNE_PENDING (-3)
#define STATUS_STD_SUCCESS (-4)
#define STATUS_FFT_SUCCESS (-5)
#define STATUS_DEMOD_SUCCESS (-6)
#define STATUS_LOCKED (-7)
#define STATUS_DATA_LOCKED (-8)

#define CALLBACK_TIME_NEVER 0xffffffffu

/* TIMF 操作 */
enum {
	TIMF_SET = 0,
	TIMF_GET,
	TIMF_UPDATE
};

/* 自動探索の状態 */
enum {
	AUTOSEARCH_START = 0,
	AUTOSEARCH_SEARCHING_FFT = 1,
	AUTOSEARCH_SEARCHING_GUARD = 2,
	AUTOSEARCH_DONE = 100
};

/* 電源モード */
enum {
	POWER_ALL = 0,
	POWER_INTERFACE_ONLY
};

/* ループ調整の段階 */
enum {
	LOOP_TUNE_1 = 0,
	LOOP_TUNE_2
};

/* 変調・符号化率・伝送モード・ガード (linux/dvb/frontend.h) */
#define MODULATION_QPSK 0
#define MODULATION_QAM16 1
#define MODULATION_QAM32 2
#define MODULATION_QAM64 3
#define MODULATION_QAM_AUTO 6
#define MODULATION_DQPSK 12

#define FEC_NONE 0
#define FEC_1_2 1
#define FEC_2_3 2
#define FEC_3_4 3
#define FEC_4_5 4
#define FEC_5_6 5
#define FEC_6_7 6
#define FEC_7_8 7
#define FEC_AUTO 9

#define TRANSMISSION_2K 0
#define TRANSMISSION_8K 1
#define TRANSMISSION_AUTO 2
#define TRANSMISSION_4K 3

#define GUARD_1_32 0
#define GUARD_1_16 1
#define GUARD_1_8 2
#define GUARD_1_4 3
#define GUARD_AUTO 4

#define INVERSION_AUTO 2
#define SYSTEM_ISDBT 8
#define INTERFACE_TUNER 0

/* FE_HAS_* (状態読み出し) */
#define FE_HAS_SIGNAL 0x01
#define FE_HAS_CARRIER 0x02
#define FE_HAS_VITERBI 0x04
#define FE_HAS_SYNC 0x08
#define FE_HAS_LOCK 0x10

/*
 * 構成定数 (原典の DIB8000_CFG_* / DIB0090_CFG_*)。
 * 原典で定数だったものはそのまま、状態に持っていた GPIO と出力モードだけ
 * struct mb86_torne_fe 側 (cfg_gpio_dir / cfg_gpio_val / cfg_output_mode)。
 */
#define CFG_OUTPUT_MPEG2_IN_188_BYTES 1
#define CFG_TUNER_IS_BASEBAND 1
#define CFG_GPIO_PWM_POS 0xffff
#define CFG_PWM_FREQ_DIV 0
#define CFG_HOSTBUS_DIVERSITY 1
#define CFG_DIV_CFG 0x31
#define CFG_OUTPUT_MODE 1
#define CFG_DRIVES 0x2d98
#define CFG_DIVERSITY_DELAY 48
#define CFG_REFCLKSEL 3

#define CFG_CLKOUT_TO_BAMSE 1
#define CFG_ANALOG_OUTPUT 1
#define CFG_USE_PWM_AGC 1
#define CFG_CLKOUT_DRIVE 1
#define CFG_FREQ_OFFSET_KHZ_UHF (-63)
#define CFG_FREQ_OFFSET_KHZ_VHF (-143)
#define CFG_FREF_CLOCK_RATIO 6
#define CFG_IO_PLL_BYPASS 1
#define CFG_IO_PLL_RANGE 1
#define CFG_IO_PLL_PREDIV 1
#define CFG_IO_PLL_LOOPDIV 20
#define CFG_IO_ADC_CLOCK_RATIO 8
#define CFG_IO_PLL_INT_LOOP_FILT 0
#define CFG_IO_CLOCK_KHZ 12000
#define CFG_WBD_VHF_OFFSET 0
#define CFG_WBD_CBAND_OFFSET 0
#define CFG_FORCE_CRYSTAL_MODE 0

/* ---- 定数表 (torne_dib_tables.go) ---- */

static const mb86_torne_s16 ana_fe_coeff_3seg[24] = {
	81, 80, 78, 74, 68, 61, 54, 45, 37, 28,
	19, 11, 4, 1022, 1017, 1013, 1010, 1008, 1008, 1008,
	1008, 1010, 1014, 1017
};

static const mb86_torne_s16 ana_fe_coeff_1seg[24] = {
	249, 226, 164, 82, 5, 981, 970, 988, 1018, 20,
	31, 26, 8, 1012, 1000, 1018, 1012, 8, 15, 14,
	9, 3, 1017, 1003
};

static const mb86_torne_s16 ana_fe_coeff_13seg[24] = {
	396, 305, 105, -51, -77, -12, 41, 31, -11, -30,
	-11, 14, 15, -2, -13, -7, 5, 8, 1, -6,
	-7, -3, 0, 1
};

/* (個数, 先頭レジスタ, 値...) の組の列。個数 0 で終わる */
static const u16 dib8000_defaults[] = {
	3, 7, 4, 1024, 2068, 12, 11, 27, 30528, 91,
	36224, 457, 50048, 0, 128, 0, 144, 1, 54464, 11,
	80, 7250, 7238, 7264, 7309, 7338, 7382, 7427, 7456, 7500,
	7544, 7574, 4, 108, 0, 0, 0, 0, 1, 175,
	1040, 1, 179, 8192, 6, 181, 10240, 10240, 10240, 10240,
	10240, 10240, 2, 193, 1638, 0, 2, 205, 8207, 15,
	5, 215, 573, 164, 164, 32752, 15564, 1, 230, 0,
	1, 263, 2048, 1, 268, 1063, 1, 270, 1, 1,
	285, 32, 1, 299, 98, 1, 338, 5217, 0
};

static const u16 adc_target_16db[11] = {
	7250, 7238, 7264, 7309, 7338, 7382, 7427, 7456, 7500, 7544,
	7574
};

static const u16 adp_q64[4] = { 328, 65520, 164, 65528 };
static const u16 adp_q16[4] = { 573, 65503, 164, 65520 };
static const u16 adp_q_default[4] = { 2458, 65454, 819, 65528 };

static const u8 permu_seg[13] = {
	6, 5, 7, 4, 8, 3, 9, 2, 10, 1,
	11, 0, 12
};

static const u16 bb_ramp_pwm_normal[7] = { 500, 8, 400, 1024, 168, 1192, 400 };
static const u16 bb_ramp_pwm_normal_socs[7] = { 550, 520, 440, 2048, 208, 2256, 440 };

static const u16 rf_ramp_pwm_cband_7090p[11] = {
	280, 18, 504, 30060, 504, 61668, 364, 34925, 228, 37888,
	109
};

static const u16 rf_ramp_pwm_cband[11] = {
	314, 33, 1023, 8935, 1023, 15829, 742, 9450, 468, 9216,
	233
};

static const u16 rf_ramp_pwm_vhf[11] = {
	398, 24, 954, 7168, 290, 17083, 954, 17988, 699, 7458,
	580
};

static const u16 rf_ramp_pwm_uhf[11] = {
	398, 24, 954, 7168, 290, 17083, 954, 17988, 699, 7458,
	580
};

static const mb86_torne_s32 lut_1000ln_mant[11] = {
	908, 7003, 7090, 7170, 7244, 7313, 7377, 7438, 7495, 7549,
	7600
};

/* (個数, 先頭レジスタ, 値...) の組の列。個数 0 で終わる */
static const u16 dib0090_defaults[] = {
	25, 1, 0, 39328, 24584, 0, 35787, 0, 1029, 0,
	0, 0, 47106, 768, 11538, 47808, 31744, 56249, 2388, 1859,
	32768, 1, 64, 256, 0, 59664, 5278, 1, 28, 65325,
	1, 57, 0, 2, 30, 2047, 7, 1, 36, 8939,
	2, 60, 1023, 273, 0
};

static const u16 dib0090_p1g_additional_defaults[] = {
	1, 5, 43981, 1, 17, 180, 1, 28, 65533, 1,
	64, 264, 0
};

struct linear_segment {
	u32 x;
	mb86_torne_s32 y;
};

static const struct linear_segment strength_to_db_table[] = {
	{ 55953, 108500 },
	{ 55394, 108000 },
	{ 53834, 107000 },
	{ 52863, 106000 },
	{ 52239, 105000 },
	{ 52012, 104000 },
	{ 51803, 103000 },
	{ 51566, 102000 },
	{ 51356, 101000 },
	{ 51112, 100000 },
	{ 50869, 99000 },
	{ 50600, 98000 },
	{ 50363, 97000 },
	{ 50117, 96000 },
	{ 49889, 95000 },
	{ 49680, 94000 },
	{ 49493, 93000 },
	{ 49302, 92000 },
	{ 48929, 91000 },
	{ 48416, 90000 },
	{ 48035, 89000 },
	{ 47593, 88000 },
	{ 47282, 87000 },
	{ 46953, 86000 },
	{ 46698, 85000 },
	{ 45617, 84000 },
	{ 44773, 83000 },
	{ 43845, 82000 },
	{ 43020, 81000 },
	{ 42010, 80000 },
	{ 0, 0 }
};

struct dc_calibration {
	u8 addr;
	u8 offset;
	u8 pga;
	u16 bb1;
	u8 i;
};

static const struct dc_calibration dc_table[] = {
	{ 0x6, 5, 1, 0x20d0, 1 },
	{ 0x7, 11, 1, 0x20d0, 0 },
	{ 0x6, 0, 0, 0x3dd0, 1 },
	{ 0x6, 10, 0, 0x3dd0, 0 },
	{ 0x0, 0, 0, 0x0, 0 }
};

static const struct dc_calibration dc_p1g_table[] = {
	{ 0x6, 5, 1, 0x2078, 1 },
	{ 0x7, 11, 1, 0x2078, 0 },
	{ 0x6, 0, 0, 0x3d78, 1 },
	{ 0x6, 10, 0, 0x3d78, 0 },
	{ 0x0, 0, 0, 0x0, 0 }
};

struct pll_entry {
	u32 max_freq;
	u8 vco_band;
	u8 hfdiv_code;
	u8 hfdiv;
	u8 topresc;
};

static const struct pll_entry dib0090_pll_table[] = {
	{ 56000, 0, 9, 48, 6 },
	{ 70000, 1, 9, 48, 6 },
	{ 87000, 0, 8, 32, 4 },
	{ 105000, 1, 8, 32, 4 },
	{ 115000, 0, 7, 24, 6 },
	{ 140000, 1, 7, 24, 6 },
	{ 170000, 0, 6, 16, 4 },
	{ 200000, 1, 6, 16, 4 },
	{ 230000, 0, 5, 12, 6 },
	{ 280000, 1, 5, 12, 6 },
	{ 340000, 0, 4, 8, 4 },
	{ 380000, 1, 4, 8, 4 },
	{ 450000, 0, 3, 6, 6 },
	{ 580000, 1, 3, 6, 6 },
	{ 700000, 0, 2, 4, 4 },
	{ 860000, 1, 2, 4, 4 }
};

static const struct pll_entry dib0090_p1g_pll_table[] = {
	{ 57000, 0, 11, 48, 6 },
	{ 70000, 1, 11, 48, 6 },
	{ 86000, 0, 10, 32, 4 },
	{ 105000, 1, 10, 32, 4 },
	{ 115000, 0, 9, 24, 6 },
	{ 140000, 1, 9, 24, 6 },
	{ 170000, 0, 8, 16, 4 },
	{ 200000, 1, 8, 16, 4 },
	{ 230000, 0, 7, 12, 6 },
	{ 280000, 1, 7, 12, 6 },
	{ 340000, 0, 6, 8, 4 },
	{ 380000, 1, 6, 8, 4 },
	{ 455000, 0, 5, 6, 6 },
	{ 580000, 1, 5, 6, 6 },
	{ 680000, 0, 4, 4, 4 },
	{ 860000, 1, 4, 4, 4 }
};

struct tuning_entry {
	u32 max_freq;
	u8 switch_trim;
	u8 lna_tune;
	u16 lna_bias;
	u16 v2i;
	u16 mix;
	u16 load;
	u16 tuner_enable;
};

/* 選局表の種類 (struct mb86_torne_fe の t_tune_table) */
#define TT_NORMAL 0
#define TT_P1G 1
#define TT_FM_VHF_ON_CBAND 2
#define TT_P1G_FM_VHF_ON_CBAND 3

static const struct tuning_entry dib0090_tuning_table_fm_vhf_on_cband[] = {
	{ 184000, 4, 1, 15, 0x280, 0x2912, 0xb94e, 0x88e9 },
	{ 227000, 4, 3, 15, 0x280, 0x2912, 0xb94e, 0x88e9 },
	{ 380000, 4, 7, 15, 0x280, 0x2912, 0xb94e, 0x88e9 },
	{ 520000, 2, 0, 15, 0x300, 0x1d12, 0xb9ce, 0x22e9 },
	{ 550000, 2, 2, 15, 0x300, 0x1d12, 0xb9ce, 0x22e9 },
	{ 650000, 2, 3, 15, 0x300, 0x1d12, 0xb9ce, 0x22e9 },
	{ 750000, 2, 5, 15, 0x300, 0x1d12, 0xb9ce, 0x22e9 },
	{ 850000, 2, 6, 15, 0x300, 0x1d12, 0xb9ce, 0x22e9 },
	{ 900000, 2, 7, 15, 0x300, 0x1d12, 0xb9ce, 0x22e9 }
};

static const struct tuning_entry dib0090_tuning_table[] = {
	{ 170000, 4, 1, 15, 0x280, 0x2912, 0xb94e, 0x88e9 },
	{ 184000, 1, 1, 15, 0x300, 0x4d12, 0xb94e, 0x44e9 },
	{ 227000, 1, 3, 15, 0x300, 0x4d12, 0xb94e, 0x44e9 },
	{ 380000, 1, 7, 15, 0x300, 0x4d12, 0xb94e, 0x44e9 },
	{ 520000, 2, 0, 15, 0x300, 0x1d12, 0xb9ce, 0x22e9 },
	{ 550000, 2, 2, 15, 0x300, 0x1d12, 0xb9ce, 0x22e9 },
	{ 650000, 2, 3, 15, 0x300, 0x1d12, 0xb9ce, 0x22e9 },
	{ 750000, 2, 5, 15, 0x300, 0x1d12, 0xb9ce, 0x22e9 },
	{ 850000, 2, 6, 15, 0x300, 0x1d12, 0xb9ce, 0x22e9 },
	{ 900000, 2, 7, 15, 0x300, 0x1d12, 0xb9ce, 0x22e9 }
};

static const struct tuning_entry dib0090_p1g_tuning_table[] = {
	{ 170000, 4, 1, 33295, 0x300, 0x2d22, 0x82cb, 0x88e9 },
	{ 184000, 1, 1, 15, 0x300, 0x4d12, 0xb94e, 0x44e9 },
	{ 227000, 1, 3, 15, 0x300, 0x4d12, 0xb94e, 0x44e9 },
	{ 380000, 1, 7, 15, 0x300, 0x4d12, 0xb94e, 0x44e9 },
	{ 510000, 2, 0, 15, 0x300, 0x1d12, 0xb9ce, 0x22e9 },
	{ 540000, 2, 1, 15, 0x300, 0x1d12, 0xb9ce, 0x22e9 },
	{ 600000, 2, 3, 15, 0x300, 0x1d12, 0xb9ce, 0x22e9 },
	{ 630000, 2, 4, 15, 0x300, 0x1d12, 0xb9ce, 0x22e9 },
	{ 680000, 2, 5, 15, 0x300, 0x1d12, 0xb9ce, 0x22e9 },
	{ 720000, 2, 6, 15, 0x300, 0x1d12, 0xb9ce, 0x22e9 },
	{ 900000, 2, 7, 15, 0x300, 0x1d12, 0xb9ce, 0x22e9 }
};

static const struct tuning_entry dib0090_p1g_tuning_table_fm_vhf_on_cband[] = {
	{ 184000, 4, 3, 16775, 0x2c0, 0x2d22, 0x81cb, 0x88e9 },
	{ 227000, 4, 3, 16775, 0x2c0, 0x2d22, 0x81cb, 0x88e9 },
	{ 380000, 4, 3, 16775, 0x2c0, 0x2d22, 0x81cb, 0x88e9 },
	{ 520000, 2, 0, 15, 0x300, 0x1d12, 0xb9ce, 0x22e9 },
	{ 550000, 2, 2, 15, 0x300, 0x1d12, 0xb9ce, 0x22e9 },
	{ 650000, 2, 3, 15, 0x300, 0x1d12, 0xb9ce, 0x22e9 },
	{ 750000, 2, 5, 15, 0x300, 0x1d12, 0xb9ce, 0x22e9 },
	{ 850000, 2, 6, 15, 0x300, 0x1d12, 0xb9ce, 0x22e9 },
	{ 900000, 2, 7, 15, 0x300, 0x1d12, 0xb9ce, 0x22e9 }
};

struct wbd_slope {
	u16 max_freq;
	u16 slope_cold;
	u16 offset_cold;
	u16 slope_hot;
	u16 offset_hot;
	u8 wbd_gain;
};

static const struct wbd_slope dib8090_wbd_table[] = {
	{ 120, 0, 500, 0, 500, 4 },
	{ 170, 0, 450, 0, 450, 4 },
	{ 380, 48, 373, 28, 259, 6 },
	{ 860, 34, 700, 36, 616, 6 },
	{ 65535, 34, 700, 36, 616, 6 }
};

/* ---- AGC 設定と PLL 設定 (torne_dib.go) ---- */

struct agc_split {
	u16 min, max, min_thres, max_thres;
};

struct agc_config {
	u8 band_caps;
	u16 setup;
	u16 inv_gain;
	u16 time_stabiliz;
	u8 alpha_level;
	u16 thlock;
	u8 wbd_inv;
	u16 wbd_ref;
	u8 wbd_sel;
	u8 wbd_alpha;
	u16 agc1_max, agc1_min;
	u16 agc2_max, agc2_min;
	u8 agc1_pt1, agc1_pt2, agc1_pt3;
	u8 agc1_slope1, agc1_slope2;
	u8 agc2_pt1, agc2_pt2;
	u8 agc2_slope1, agc2_slope2;
	u8 alpha_mant, alpha_exp;
	u8 beta_mant, beta_exp;
	u8 perform_agc_softsplit;
	struct agc_split split;
};

static const struct agc_config dib8090_agc_config[] = {
	{ 0xf, 10346, 787, 10, 0, 118,
	  0, 3530, 1, 5,
	  65535, 0, 65535, 0,
	  0, 32, 114, 143, 144,
	  114, 227, 116, 117,
	  28, 26, 31, 51, 0,
	  { 0, 0, 0, 0 } },
	{ 0x20, 10346, 787, 10, 0, 118,
	  0, 3530, 1, 5,
	  0, 0, 65535, 0,
	  0, 32, 114, 143, 144,
	  114, 227, 116, 117,
	  28, 26, 31, 51, 0,
	  { 0, 0, 0, 0 } }
};

struct bandwidth_config {
	u32 internal;
	u32 sampling;
	u8 pll_prediv;
	u8 pll_ratio;
	u8 pll_range;
	u8 pll_reset;
	u8 pll_bypass;
	u8 enable_refdiv;
	u8 bypclk_div;
	u8 io_clk_en_core;
	u8 adc_clk_src;
	u8 modulo;
	u16 sad_cfg;
	u32 ifreq;
	u32 timf;
	u32 xtal_hz;
};

static const struct bandwidth_config dib8090_pll_config_12mhz = {
	54000, 13500, 1, 18, 3,
	1, 0, 0, 0, 1,
	1, 2, 53847, 0, 20199727, 12000000
};

/* ---- 共通の小さな道具 ---- */

/* 最初のバスエラーだけを残す (原典の record) */
static void fe_record(struct mb86_torne_fe *fe, int ret)
{
	if (ret && !fe->err)
		fe->err = ret;
}

static void fe_msleep(struct mb86_bridge *b, unsigned int ms)
{
	b->ops->msleep(b->priv, ms);
}

/* 初期化からの相対時刻 (ミリ秒) */
static u64 fe_now_ms(struct mb86_bridge *b, struct mb86_torne_fe *fe)
{
	return b->ops->now_ms(b->priv) - fe->start_ms;
}

static u8 band_of_frequency(u32 khz)
{
	if (khz <= 170000)
		return BAND_CBAND;
	if (khz <= 250000)
		return BAND_VHF;
	if (khz <= 863000)
		return BAND_UHF;
	if (khz <= 2000000)
		return BAND_LBAND;
	return BAND_SBAND;
}

static u32 fls8(u8 v)
{
	u32 n = 0;

	while (v != 0) {
		n++;
		v >>= 1;
	}
	return n;
}

/* ---- 復調器のレジスターアクセス ---- */

static u16 dib_read_word(struct mb86_bridge *b, struct mb86_torne_fe *fe, u16 reg)
{
	u8 wbuf[2], rbuf[2];
	int ret;

	if (fe->err)
		return 0;
	wbuf[0] = (u8)(reg >> 8);
	wbuf[1] = (u8)reg;
	ret = mb86_i2c_transfer(b, DIB_I2C_ADDRESS, wbuf, sizeof(wbuf), rbuf, sizeof(rbuf));
	if (ret) {
		fe_record(fe, ret);
		return 0;
	}
	return (u16)rbuf[0] << 8 | rbuf[1];
}

static void dib_write_word(struct mb86_bridge *b, struct mb86_torne_fe *fe, u16 reg, u16 value)
{
	u8 wbuf[4];
	int ret;

	if (fe->err)
		return;
	wbuf[0] = (u8)(reg >> 8);
	wbuf[1] = (u8)reg;
	wbuf[2] = (u8)(value >> 8);
	wbuf[3] = (u8)value;
	ret = mb86_i2c_transfer(b, DIB_I2C_ADDRESS, wbuf, sizeof(wbuf), NULL, 0);
	if (ret)
		fe_record(fe, ret);
}

static void dib_modify_word(struct mb86_bridge *b, struct mb86_torne_fe *fe, u16 reg, u16 keep, u16 set)
{
	if (fe->err)
		return;
	dib_write_word(b, fe, reg, (dib_read_word(b, fe, reg) & keep) | set);
}

static u32 dib_read32(struct mb86_bridge *b, struct mb86_torne_fe *fe, u16 reg)
{
	u32 high = dib_read_word(b, fe, reg);
	u32 low = dib_read_word(b, fe, reg + 1);

	return high << 16 | low;
}

/* ---- I2C マスターゲート (dibx000) ---- */

static u16 gate_control(u8 address7, bool open)
{
	u16 value;

	if (open)
		value = (u16)address7 << 8;
	else
		value = 1 << 7;
	return value << 1;
}

static void master_initialize(struct mb86_bridge *b, struct mb86_torne_fe *fe)
{
	fe->master_base = 1024;
	dib_write_word(b, fe, fe->master_base + 1, gate_control(0, false));
	fe->master_gate = 0;
}

static void master_select_interface(struct mb86_bridge *b, struct mb86_torne_fe *fe, u16 intf)
{
	if (fe->master_selected != intf) {
		fe->master_selected = intf;
		dib_write_word(b, fe, fe->master_base + 4, intf);
	}
}

static void master_reset(struct mb86_bridge *b, struct mb86_torne_fe *fe)
{
	dib_write_word(b, fe, fe->master_base + 1, gate_control(0, false));
	fe->master_gate = 0;
	fe->master_selected = 0xff;
	master_select_interface(b, fe, INTERFACE_TUNER);
}

/*
 * チューナー宛の通信は、復調器がゲートを開いてからホストの
 * バスへ直接出す。
 */
static int tuner_gate(struct mb86_bridge *b, struct mb86_torne_fe *fe, u8 address)
{
	if (fe->master_gate != address) {
		master_select_interface(b, fe, INTERFACE_TUNER);
		dib_write_word(b, fe, fe->master_base + 1, gate_control(address >> 1, true));
		if (fe->err)
			return fe->err;
		fe->master_gate = address;
	}
	return 0;
}

/* ---- 復調器: 出力・電源・ADC・PLL・GPIO ---- */

static u16 fft_to_mode(struct mb86_torne_fe *fe)
{
	switch (fe->c.transmission_mode) {
	case TRANSMISSION_2K:
		return 1;
	case TRANSMISSION_4K:
		return 2;
	default:
		return 3;
	}
}

static void set_acquisition_mode(struct mb86_bridge *b, struct mb86_torne_fe *fe)
{
	u16 nud = dib_read_word(b, fe, 298);

	nud |= 1 << 3 | 1 << 0;
	dib_write_word(b, fe, 298, nud);
}

static int dib_set_output_mode(struct mb86_bridge *b, struct mb86_torne_fe *fe, int mode)
{
	u16 outreg = 0;
	u16 fifo_threshold = 1792;
	u16 sram = 0x0205;
	u16 smo_mode;

	fe->output_mode = mode;
	smo_mode = (dib_read_word(b, fe, 299) & 0x0050) | 1 << 1;

	switch (mode) {
	case OUTMODE_PARALLEL_GATED:
		outreg = 1 << 10;
		break;
	case OUTMODE_PARALLEL_CONT:
		outreg = 1 << 10 | 1 << 6;
		break;
	case OUTMODE_SERIAL:
		outreg = 1 << 10 | 2 << 6 | 0 << 1;
		break;
	case OUTMODE_DIVERSITY:
		if (CFG_HOSTBUS_DIVERSITY) {
			outreg = 1 << 10 | 4 << 6;
			sram &= ~0x0200;
		} else {
			sram |= 0x0c00;
		}
		break;
	case OUTMODE_FIFO:
		smo_mode |= 3 << 1;
		fifo_threshold = 512;
		outreg = 1 << 10 | 5 << 6;
		break;
	case OUTMODE_HIGH_Z:
		outreg = 0;
		break;
	case OUTMODE_ANALOG_ADC:
		outreg = 1 << 10 | 3 << 6;
		set_acquisition_mode(b, fe);
		break;
	default:
		return -EINVAL;
	}

	if (CFG_OUTPUT_MPEG2_IN_188_BYTES)
		smo_mode |= 1 << 5;
	dib_write_word(b, fe, 299, smo_mode);
	dib_write_word(b, fe, 300, fifo_threshold);
	dib_write_word(b, fe, 1286, outreg);
	dib_write_word(b, fe, 1291, sram);
	return fe->err;
}

static void set_diversity_in(struct mb86_bridge *b, struct mb86_torne_fe *fe, int onoff)
{
	u16 sync_wait = dib_read_word(b, fe, 273) & 0xfff0;

	if (fe->differential_constellation == 0) {
		dib_write_word(b, fe, 272, 1 << 9);
		dib_write_word(b, fe, 273, sync_wait | 1 << 2 | 2);
	} else {
		dib_write_word(b, fe, 272, 0);
		dib_write_word(b, fe, 273, sync_wait);
	}
	fe->diversity_onoff = onoff;
	switch (onoff) {
	case 0:
		dib_write_word(b, fe, 270, 1);
		dib_write_word(b, fe, 271, 0);
		break;
	case 1:
		dib_write_word(b, fe, 270, 6);
		dib_write_word(b, fe, 271, 6);
		break;
	case 2:
		dib_write_word(b, fe, 270, 0);
		dib_write_word(b, fe, 271, 1);
		break;
	}
	if (fe->revision == 0x8002) {
		u16 tmp = dib_read_word(b, fe, 903);

		dib_write_word(b, fe, 903, tmp & ~(1 << 3));
		fe_msleep(b, 30);
		dib_write_word(b, fe, 903, tmp | 1 << 3);
	}
}

static void set_power_mode(struct mb86_bridge *b, struct mb86_torne_fe *fe, int mode)
{
	u16 reg774 = 0x3fff;
	u16 reg775 = 0xffff;
	u16 reg776 = 0xffff;
	u16 reg900 = (dib_read_word(b, fe, 900) & 0xfffc) | 0x3;
	u16 reg1280 = (dib_read_word(b, fe, 1280) & 0x00ff) | 0xff00;

	switch (mode) {
	case POWER_ALL:
		reg774 = 0;
		reg775 = 0;
		reg776 = 0;
		reg900 &= ~0x3;
		reg1280 &= 0x00ff;
		break;
	case POWER_INTERFACE_ONLY:
		reg1280 &= 0x00ff;
		break;
	}
	dib_write_word(b, fe, 774, reg774);
	dib_write_word(b, fe, 775, reg775);
	dib_write_word(b, fe, 776, reg776);
	dib_write_word(b, fe, 900, reg900);
	dib_write_word(b, fe, 1280, reg1280);
}

static void set_adc_state(struct mb86_bridge *b, struct mb86_torne_fe *fe, int no)
{
	u16 reg907 = dib_read_word(b, fe, 907);
	u16 reg908 = dib_read_word(b, fe, 908);

	switch (no) {
	case ADC_SLOW_ON:
		reg908 |= 1 << 1 | 1 << 0;
		dib_write_word(b, fe, 908, reg908);
		reg908 &= ~(1 << 1);
		break;
	case ADC_SLOW_OFF:
		reg908 |= 1 << 1 | 1 << 0;
		break;
	case ADC_ON:
		reg907 &= 0x0fff;
		reg908 &= 0x0003;
		break;
	case ADC_OFF:
		reg907 = 1 << 13 | 1 << 12;
		reg908 = 1 << 6 | 1 << 5 | 1 << 4 | 1 << 3 | 1 << 1;
		break;
	case ADC_VBG_ENABLE:
		reg907 &= ~(1 << 15);
		break;
	case ADC_VBG_DISABLE:
		reg907 |= 1 << 15;
		break;
	}
	dib_write_word(b, fe, 907, reg907);
	dib_write_word(b, fe, 908, reg908);
}

/* ADC が見る電力。mode が立っていれば 1/256 dB 単位 */
static mb86_torne_s32 dib_get_adc_power(struct mb86_bridge *b, struct mb86_torne_fe *fe, u8 mode)
{
	mb86_torne_s32 val = (mb86_torne_s32)dib_read32(b, fe, 384);

	if (mode != 0) {
		u32 tmp = (u32)val;
		u32 exp = 0;
		u32 mant;
		int ix;

		for (tmp >>= 1; tmp != 0; tmp >>= 1)
			exp++;
		mant = (u32)(((long long)val * 1000) / (long long)(((unsigned long long)1 << exp)));
		ix = (int)(u8)((mant - 1000) / 100);
		if (ix >= (int)(sizeof(lut_1000ln_mant) / sizeof(lut_1000ln_mant[0])))
			ix = (int)(sizeof(lut_1000ln_mant) / sizeof(lut_1000ln_mant[0])) - 1;
		val = lut_1000ln_mant[ix] + 693 * ((mb86_torne_s32)exp - 20) - 6908;
		val = val * 256 / 1000;
	}
	return val;
}

static int set_agc_config(struct mb86_bridge *b, struct mb86_torne_fe *fe, u8 band);

static void pwm_agc_reset(struct mb86_bridge *b, struct mb86_torne_fe *fe)
{
	set_adc_state(b, fe, ADC_ON);
	fe_record(fe, set_agc_config(b, fe, band_of_frequency(fe->c.frequency / 1000)));
}

/* setBandwidth は帯域引数を使わない (原典どおり) */
static void set_bandwidth(struct mb86_bridge *b, struct mb86_torne_fe *fe)
{
	u32 timf = fe->timf;

	if (fe->timf == 0)
		timf = fe->timf_default;
	dib_write_word(b, fe, 29, (u16)((timf >> 16) & 0xffff));
	dib_write_word(b, fe, 30, (u16)(timf & 0xffff));
}

static void sad_calibrate(struct mb86_bridge *b, struct mb86_torne_fe *fe)
{
	dib_write_word(b, fe, 923, 0 << 1 | 0 << 0);
	dib_write_word(b, fe, 924, 776);
	dib_write_word(b, fe, 923, 1 << 0);
	dib_write_word(b, fe, 923, 0 << 0);
	fe_msleep(b, 1);
}

static void set_wbd_ref(struct mb86_bridge *b, struct mb86_torne_fe *fe, u16 value)
{
	if (value > 4095)
		value = 4095;
	fe->wbd_ref = value;
	dib_write_word(b, fe, 106, value);
}

static void reset_pll_common(struct mb86_bridge *b, struct mb86_torne_fe *fe, const struct bandwidth_config *bw)
{
	dib_write_word(b, fe, 23, (u16)(((bw->internal * 1000) >> 16) & 0xffff));
	dib_write_word(b, fe, 24, (u16)((bw->internal * 1000) & 0xffff));
	dib_write_word(b, fe, 27, (u16)((bw->ifreq >> 16) & 0x01ff));
	dib_write_word(b, fe, 28, (u16)(bw->ifreq & 0xffff));
	dib_write_word(b, fe, 26, (u16)((bw->ifreq >> 25) & 0x0003));
	dib_write_word(b, fe, 922, bw->sad_cfg);
}

static void reset_pll(struct mb86_bridge *b, struct mb86_torne_fe *fe)
{
	const struct bandwidth_config *pll = &dib8090_pll_config_12mhz;
	u16 clk_cfg1;

	dib_write_word(b, fe, 901, (u16)pll->pll_prediv << 8 | (u16)pll->pll_ratio << 0);
	clk_cfg1 = 1 << 10 | 0 << 9 | (u16)pll->io_clk_en_core << 8 | (u16)pll->bypclk_div << 5 |
		(u16)pll->enable_refdiv << 4 | 1 << 3 | (u16)pll->pll_range << 1 | (u16)pll->pll_reset << 0;
	dib_write_word(b, fe, 902, clk_cfg1);
	clk_cfg1 = (clk_cfg1 & 0xfff7) | (u16)pll->pll_bypass << 3;
	dib_write_word(b, fe, 902, clk_cfg1);
	if (pll->adc_clk_src == 0) {
		dib_write_word(b, fe, 904, 0 << 15 | 0 << 12 | 0 << 10 | (u16)pll->modulo << 8 | (u16)pll->adc_clk_src << 7 | 0 << 1);
	} else if (CFG_REFCLKSEL != 0) {
		dib_write_word(b, fe, 904, 0 << 15 | 1 << 12 | (u16)(CFG_REFCLKSEL & 0x3) << 10 | (u16)pll->modulo << 8 | (u16)pll->adc_clk_src << 7 | 0 << 1);
	} else {
		dib_write_word(b, fe, 904, 0 << 15 | 1 << 12 | 3 << 10 | (u16)pll->modulo << 8 | (u16)pll->adc_clk_src << 7 | 0 << 1);
	}
	reset_pll_common(b, fe, pll);
}

/* updatePll は比率の更新だけが届く (DiB8000 用。PLL 設定は常に 12 MHz のもの) */
static void update_pll(struct mb86_bridge *b, struct mb86_torne_fe *fe, u8 ratio)
{
	u16 reg1856 = dib_read_word(b, fe, 1856);
	u8 prediv = (u8)(reg1856 & 0x3f);
	u8 loopdiv = (u8)((reg1856 >> 6) & 0x3f);

	if (dib8090_pll_config_12mhz.pll_prediv == prediv && dib8090_pll_config_12mhz.pll_ratio == loopdiv)
		return;
	if (ratio != 0)
		dib_write_word(b, fe, 901, (u16)dib8090_pll_config_12mhz.pll_prediv << 8 | (u16)ratio << 0);
}

static void reset_gpio(struct mb86_bridge *b, struct mb86_torne_fe *fe)
{
	dib_write_word(b, fe, 1029, 0xffff);
	dib_write_word(b, fe, 1030, 0x0);
	dib_write_word(b, fe, 1032, CFG_GPIO_PWM_POS);
	dib_write_word(b, fe, 1037, CFG_PWM_FREQ_DIV);
}

/* dibSetGpio: dir 0 は出力 */
static void dib_set_gpio(struct mb86_bridge *b, struct mb86_torne_fe *fe, u8 num, u8 dir, u8 value)
{
	fe->cfg_gpio_dir = dib_read_word(b, fe, 1029);
	fe->cfg_gpio_dir &= ~(1 << num);
	fe->cfg_gpio_dir |= (u16)(dir & 0x1) << num;
	dib_write_word(b, fe, 1029, fe->cfg_gpio_dir);
	fe->cfg_gpio_val = dib_read_word(b, fe, 1030);
	fe->cfg_gpio_val &= ~(1 << num);
	fe->cfg_gpio_val |= (u16)(value & 0x01) << num;
	dib_write_word(b, fe, 1030, fe->cfg_gpio_val);
}

/*
 * ベンダーレジスターは電源投入直後の最初の読みが化けることが
 * あるため 2 回読む。
 */
static int dib_identify(struct mb86_bridge *b, struct mb86_torne_fe *fe, u16 *revision)
{
	u16 value;

	(void)dib_read_word(b, fe, 896);
	value = dib_read_word(b, fe, 896);
	if (value != 0x01b3) {
		if (fe->err)
			return fe->err;
		return -ENODEV;
	}
	value = dib_read_word(b, fe, 897);
	if (fe->err)
		return fe->err;
	switch (value) {
	case 0x8000:
	case 0x8001:
	case 0x8002:
	case 0x8090:
		*revision = value;
		return 0;
	}
	return -ENODEV;
}

static u32 read_unc_blocks(struct mb86_bridge *b, struct mb86_torne_fe *fe)
{
	return dib_read_word(b, fe, 565);
}

static int dib_reset(struct mb86_bridge *b, struct mb86_torne_fe *fe)
{
	u16 revision = 0;
	unsigned int p = 0;
	int ret = dib_identify(b, fe, &revision);

	if (ret)
		return ret;
	fe->revision = revision;
	if (fe->revision == 0x8090)
		return -ENODEV;	/* DiB8096P (デバイス ID 0x8090) は対象外 */
	dib_write_word(b, fe, 1287, 0x0003);
	master_reset(b, fe);
	set_power_mode(b, fe, POWER_ALL);
	set_adc_state(b, fe, ADC_OFF);
	dib_write_word(b, fe, 770, 0xffff);
	dib_write_word(b, fe, 771, 0xffff);
	dib_write_word(b, fe, 772, 0xfffc);
	dib_write_word(b, fe, 898, 0x000c);
	dib_write_word(b, fe, 1280, 0x004d);
	dib_write_word(b, fe, 1281, 0x000c);
	dib_write_word(b, fe, 770, 0x0000);
	dib_write_word(b, fe, 771, 0x0000);
	dib_write_word(b, fe, 772, 0x0000);
	dib_write_word(b, fe, 898, 0x0004);
	dib_write_word(b, fe, 1280, 0x0000);
	dib_write_word(b, fe, 1281, 0x0000);
	if (CFG_DRIVES != 0)
		dib_write_word(b, fe, 906, CFG_DRIVES);
	else
		dib_write_word(b, fe, 906, 0x2d98);
	reset_pll(b, fe);
	dib_write_word(b, fe, 898, 0x0004);
	reset_gpio(b, fe);
	ret = dib_set_output_mode(b, fe, OUTMODE_HIGH_Z);
	if (ret)
		return ret;
	fe->current_agc = -1;
	if (dib8090_pll_config_12mhz.ifreq == 0)
		dib_write_word(b, fe, 40, 0x0755);
	else
		dib_write_word(b, fe, 40, 0x1f55);
	for (;;) {
		u16 count = dib8000_defaults[p];
		u16 reg;

		if (count == 0)
			break;
		reg = dib8000_defaults[p + 1];
		p += 2;
		for (; count > 0; count--) {
			dib_write_word(b, fe, reg, dib8000_defaults[p]);
			p++;
			reg++;
		}
	}
	fe->isdbt_cfg_loaded = 0;
	if (fe->revision != 8090 && CFG_DIV_CFG != 0)
		dib_write_word(b, fe, 903, CFG_DIV_CFG);
	dib_modify_word(b, fe, 1285, (u16)~(1 << 1), 0);
	set_bandwidth(b, fe);
	set_adc_state(b, fe, ADC_SLOW_ON);
	sad_calibrate(b, fe);
	set_adc_state(b, fe, ADC_SLOW_OFF);
	dib_modify_word(b, fe, 285, (u16)~(0x60), 3 << 5);
	set_power_mode(b, fe, POWER_INTERFACE_ONLY);
	(void)read_unc_blocks(b, fe);
	return fe->err;
}

static void restart_agc(struct mb86_bridge *b, struct mb86_torne_fe *fe)
{
	dib_write_word(b, fe, 770, 0x0a00);
	dib_write_word(b, fe, 770, 0x0000);
}

static int set_agc_config(struct mb86_bridge *b, struct mb86_torne_fe *fe, u8 band)
{
	const struct agc_config *agc = NULL;
	unsigned int i;

	if (fe->current_band == band && fe->current_agc >= 0)
		return 0;
	fe->current_band = band;
	for (i = 0; i < sizeof(dib8090_agc_config) / sizeof(dib8090_agc_config[0]); ++i) {
		if (dib8090_agc_config[i].band_caps & band) {
			agc = &dib8090_agc_config[i];
			fe->current_agc = (int)i;
			break;
		}
	}
	if (!agc)
		return -ENODEV;
	dib_write_word(b, fe, 76, agc->setup);
	dib_write_word(b, fe, 77, agc->inv_gain);
	dib_write_word(b, fe, 78, agc->time_stabiliz);
	dib_write_word(b, fe, 101, (u16)agc->alpha_level << 12 | agc->thlock);
	dib_write_word(b, fe, 102, (u16)agc->alpha_mant << 5 | agc->alpha_exp);
	dib_write_word(b, fe, 103, (u16)agc->beta_mant << 6 | agc->beta_exp);
	if (fe->wbd_ref != 0)
		dib_write_word(b, fe, 106, fe->wbd_ref);
	else
		dib_write_word(b, fe, 106, agc->wbd_ref);
	dib_write_word(b, fe, 107, (u16)agc->wbd_alpha << 9 | (u16)agc->perform_agc_softsplit << 8);
	dib_write_word(b, fe, 108, agc->agc1_max);
	dib_write_word(b, fe, 109, agc->agc1_min);
	dib_write_word(b, fe, 110, agc->agc2_max);
	dib_write_word(b, fe, 111, agc->agc2_min);
	dib_write_word(b, fe, 112, (u16)agc->agc1_pt1 << 8 | agc->agc1_pt2);
	dib_write_word(b, fe, 113, (u16)agc->agc1_slope1 << 8 | agc->agc1_slope2);
	dib_write_word(b, fe, 114, (u16)agc->agc2_pt1 << 8 | agc->agc2_pt2);
	dib_write_word(b, fe, 115, (u16)agc->agc2_slope1 << 8 | agc->agc2_slope2);
	dib_write_word(b, fe, 75, agc->agc1_pt3);
	dib_modify_word(b, fe, 923, 0xffe3, (u16)agc->wbd_inv << 4 | (u16)agc->wbd_sel << 2);
	return 0;
}

static int agc_soft_split(struct mb86_bridge *b, struct mb86_torne_fe *fe)
{
	const struct agc_config *agc;
	u16 global;
	u16 split_offset;

	if (fe->current_agc < 0)
		return 0;
	agc = &dib8090_agc_config[fe->current_agc];
	if (agc->perform_agc_softsplit == 0 || agc->split.max == 0)
		return 0;
	global = dib_read_word(b, fe, 390);
	if (global > agc->split.min_thres) {
		split_offset = agc->split.min;
	} else if (global < agc->split.max_thres) {
		split_offset = agc->split.max;
	} else {
		split_offset = (u16)((int)agc->split.max * ((int)global - (int)agc->split.min_thres) /
			((int)agc->split.max_thres - (int)agc->split.min_thres));
	}
	dib_modify_word(b, fe, 107, 0xff00, split_offset);
	return 5000;
}

static void tun_dcc_freq(struct mb86_bridge *b, struct mb86_torne_fe *fe, u8 fast);
static void tun_set_dc_servo(struct mb86_bridge *b, struct mb86_torne_fe *fe, u8 dc_servo_cutoff);

/* agcStartup は次の段階までの待ち (0.1 ms 単位) を返す */
static int agc_startup(struct mb86_bridge *b, struct mb86_torne_fe *fe)
{
	int ret = 0;

	switch (fe->tune_state) {
	case AGC_START:
		set_adc_state(b, fe, ADC_ON);
		if (set_agc_config(b, fe, band_of_frequency(fe->c.frequency / 1000))) {
			fe_record(fe, -ENODEV);
			fe->tune_state = AGC_STOP;
			fe->status = STATUS_TUNE_FAILED;
			break;
		}
		ret = 70;
		fe->tune_state = AGC_STEP_0;
		break;
	case AGC_STEP_0:
		tun_dcc_freq(b, fe, 1);
		restart_agc(b, fe);
		ret = 50;
		fe->tune_state = AGC_STEP_1;
		break;
	case AGC_STEP_1:
		ret = 70;
		fe->tune_state = AGC_STEP_2;
		break;
	case AGC_STEP_2:
		(void)agc_soft_split(b, fe);
		tun_dcc_freq(b, fe, 0);
		tun_set_dc_servo(b, fe, 1);
		fe->tune_state = AGC_STOP;
		break;
	default:
		ret = agc_soft_split(b, fe);
		break;
	}
	return ret;
}

static void update_timf(struct mb86_bridge *b, struct mb86_torne_fe *fe)
{
	fe->timf = dib_read32(b, fe, 435);
	dib_write_word(b, fe, 29, (u16)(fe->timf >> 16));
	dib_write_word(b, fe, 30, (u16)(fe->timf & 0xffff));
}

static u32 ctrl_timf(struct mb86_bridge *b, struct mb86_torne_fe *fe, int op, u32 timf)
{
	switch (op) {
	case TIMF_SET:
		fe->timf = timf;
		break;
	case TIMF_UPDATE:
		update_timf(b, fe);
		break;
	case TIMF_GET:
		break;
	}
	set_bandwidth(b, fe);
	return fe->timf;
}

static void dib_wakeup(struct mb86_bridge *b, struct mb86_torne_fe *fe)
{
	set_power_mode(b, fe, POWER_ALL);
	set_adc_state(b, fe, ADC_ON);
	set_adc_state(b, fe, ADC_SLOW_ON);
}

static int dib_initialize(struct mb86_bridge *b, struct mb86_torne_fe *fe)
{
	u16 revision = 0;
	int ret;

	fe->timf_default = dib8090_pll_config_12mhz.timf;
	ret = dib_identify(b, fe, &revision);
	if (ret)
		return ret;
	master_initialize(b, fe);
	ret = dib_reset(b, fe);
	if (ret)
		return ret;
	dib_modify_word(b, fe, 285, (u16)~(0x60), 3 << 5);
	fe->current_demod_bw = 6000;
	return fe->err;
}

/* ---- ISDB-T チャンネル設定・自動探索・選局の状態機械 ---- */

static int set_layer(struct mb86_bridge *b, struct mb86_torne_fe *fe, u8 layer_index, int max_constellation)
{
	struct mb86_torne_layer *layer = &fe->c.layer[layer_index];
	u16 constellation;
	u16 cr;
	u16 time_intlv;

	switch (layer->modulation) {
	case MODULATION_DQPSK:
		constellation = 0;
		break;
	case MODULATION_QPSK:
		constellation = 1;
		break;
	case MODULATION_QAM16:
		constellation = 2;
		break;
	default:
		constellation = 3;
		break;
	}
	switch (layer->fec) {
	case FEC_1_2:
		cr = 1;
		break;
	case FEC_2_3:
		cr = 2;
		break;
	case FEC_3_4:
		cr = 3;
		break;
	case FEC_5_6:
		cr = 5;
		break;
	default:
		cr = 7;
		break;
	}
	time_intlv = (u16)fls8(layer->interleaving);
	if (time_intlv > 3 && !(time_intlv == 4 && fe->c.isdbt_sb_mode == 1))
		time_intlv = 0;
	dib_write_word(b, fe, 2 + layer_index,
		constellation << 10 | (u16)(layer->segment_count & 0xf) << 6 | cr << 3 | time_intlv);
	if (layer->segment_count > 0) {
		switch (max_constellation) {
		case MODULATION_DQPSK:
		case MODULATION_QPSK:
			if (layer->modulation == MODULATION_QAM16 || layer->modulation == MODULATION_QAM64)
				max_constellation = layer->modulation;
			break;
		case MODULATION_QAM16:
			if (layer->modulation == MODULATION_QAM64)
				max_constellation = layer->modulation;
			break;
		}
	}
	return max_constellation;
}

static u16 adp_fine_tune(struct mb86_bridge *b, struct mb86_torne_fe *fe, int max_constellation)
{
	u16 ana_gain;
	const u16 *adp;
	int i;

	switch (max_constellation) {
	case MODULATION_QAM64:
		ana_gain = 0x7;
		adp = adp_q64;
		break;
	case MODULATION_QAM16:
		ana_gain = 0x7;
		adp = adp_q16;
		break;
	default:
		ana_gain = 0;
		adp = adp_q_default;
		break;
	}
	for (i = 0; i < 4; i++)
		dib_write_word(b, fe, 215 + i, adp[i]);
	return ana_gain;
}

static void update_ana_gain(struct mb86_bridge *b, struct mb86_torne_fe *fe, u16 ana_gain)
{
	int i;

	dib_write_word(b, fe, 116, ana_gain);
	if (ana_gain != 0) {
		for (i = 0; i < 10; i++)
			dib_write_word(b, fe, 80 + i, adc_target_16db[i]);
	} else {
		for (i = 0; i < 10; i++)
			dib_write_word(b, fe, 80 + i, (u16)(adc_target_16db[i] - 355));
	}
}

static void load_ana_fe_coefs(struct mb86_bridge *b, struct mb86_torne_fe *fe, const mb86_torne_s16 *ana_fe)
{
	if (fe->isdbt_cfg_loaded == 0) {
		int mode;

		for (mode = 0; mode < 24; mode++)
			dib_write_word(b, fe, 117 + mode, (u16)ana_fe[mode]);
	}
}

static void set_13seg_channel(struct mb86_bridge *b, struct mb86_torne_fe *fe)
{
	u16 coff_pow = 0x2800;
	int i;

	fe->seg_mask = 0x1fff;
	if (fe->isdbt_cfg_loaded == 0) {
		dib_write_word(b, fe, 180, 16 << 6 | 9);
		dib_write_word(b, fe, 187, 4 << 12 | 8 << 5 | 0x2);
		coff_pow = 0x2800;
		for (i = 0; i < 6; i++)
			dib_write_word(b, fe, 181 + i, coff_pow);
		dib_write_word(b, fe, 338, 1 << 12 | 1 << 10 | 0 << 9 | 3 << 5 | 1);
		dib_write_word(b, fe, 340, 8 << 6 | 6 << 0);
		dib_write_word(b, fe, 341, 4 << 3 | 1 << 2 | 1 << 1 | 1 << 0);
		dib_write_word(b, fe, 228, 0);
		dib_write_word(b, fe, 265, 31);
		dib_write_word(b, fe, 205, 0x200f);
	}
	if (dib8090_pll_config_12mhz.ifreq == 0)
		dib_write_word(b, fe, 266, (u16)~fe->seg_mask | fe->seg_diff_mask | 0x40);
	load_ana_fe_coefs(b, fe, ana_fe_coeff_13seg);
}

static void set_subchannel_prbs(struct mb86_bridge *b, struct mb86_torne_fe *fe, u16 init_prbs)
{
	u16 reg1 = dib_read_word(b, fe, 1);

	dib_write_word(b, fe, 1, init_prbs << 2 | (reg1 & 0x3));
}

static void small_fine_tune(struct mb86_bridge *b, struct mb86_torne_fe *fe)
{
	dib_write_word(b, fe, 352, fe->seg_diff_mask);
	dib_write_word(b, fe, 353, fe->seg_mask);
	dib_write_word(b, fe, 351, (u16)fe->c.isdbt_sb_mode << 9 | (u16)fe->c.isdbt_sb_mode << 8 | 13 << 4 | 5);
}

static u16 bw16(bool v)
{
	return v ? 1 : 0;
}

static void set_isdbt_common_channel(struct mb86_bridge *b, struct mb86_torne_fe *fe, u8 seq, bool autosearching)
{
	u16 p_cfr_left_edge = 0, p_cfr_right_edge = 0;
	u16 tmcc_pow = 0, nbseg_diff = 0;
	int max_constellation = MODULATION_DQPSK;
	struct mb86_torne_channel *c = &fe->c;
	u16 tmp;
	u16 ana_gain;
	u16 init_prbs;
	int i;

	if (autosearching)
		c->isdbt_partial = 1;
	dib_write_word(b, fe, 10, (u16)seq << 4);
	fe->mode = fft_to_mode(fe);
	tmp = dib_read_word(b, fe, 1);
	dib_write_word(b, fe, 1, (tmp & 0xfffc) | (u16)(c->guard_interval & 0x3));
	dib_modify_word(b, fe, 274, 0xffcf, (u16)(c->isdbt_partial & 1) << 5 | (u16)(c->isdbt_sb_mode & 1) << 4);

	if (c->isdbt_partial != 0) {
		fe->seg_diff_mask = bw16(c->layer[0].modulation == MODULATION_DQPSK) << permu_seg[0];
		for (i = 1; i < 3; i++)
			nbseg_diff += bw16(c->layer[i].modulation == MODULATION_DQPSK) * c->layer[i].segment_count;
		for (i = 0; (u16)i < nbseg_diff && i + 1 < 13; i++)
			fe->seg_diff_mask |= 1 << permu_seg[i + 1];
	} else {
		/* 原典 (Linux) は前回の呼び出しで残ったマスクへ積算する */
		for (i = 0; i < 3; i++)
			nbseg_diff += bw16(c->layer[i].modulation == MODULATION_DQPSK) * c->layer[i].segment_count;
		for (i = 0; (u16)i < nbseg_diff && i < 13; i++)
			fe->seg_diff_mask |= 1 << permu_seg[i];
	}

	if (fe->seg_diff_mask != 0)
		dib_modify_word(b, fe, 268, 0xf9ff, 0x0200);
	else
		dib_write_word(b, fe, 268, 2 << 9 | 39);

	for (i = 0; i < 3; i++)
		max_constellation = set_layer(b, fe, (u8)i, max_constellation);
	if (!autosearching) {
		fe->layer_b_nb_seg = c->layer[1].segment_count;
		fe->layer_c_nb_seg = c->layer[2].segment_count;
	}

	dib_write_word(b, fe, 0, fe->mode << 13 | fe->seg_diff_mask);
	if (fe->seg_diff_mask != 0)
		fe->differential_constellation = 1;
	else
		fe->differential_constellation = 0;

	ana_gain = adp_fine_tune(b, fe, max_constellation);
	update_ana_gain(b, fe, ana_gain);

	if (c->isdbt_partial != 0)
		load_ana_fe_coefs(b, fe, ana_fe_coeff_3seg);
	else
		load_ana_fe_coefs(b, fe, ana_fe_coeff_1seg);

	set_13seg_channel(b, fe);
	init_prbs = 0xfff;
	small_fine_tune(b, fe);
	set_subchannel_prbs(b, fe, init_prbs);

	for (i = 0; i < 13; i++) {
		if (((u16)~fe->seg_diff_mask >> i) & 1) {
			u16 enabled = fe->seg_mask & (u16)~fe->seg_diff_mask;

			if (i == 0 || ((enabled >> (i - 1)) & 1) == 0)
				p_cfr_left_edge += 1 << i;
			if (i == 12 || ((enabled >> (i + 1)) & 1) == 0)
				p_cfr_right_edge += 1 << i;
		}
	}
	dib_write_word(b, fe, 222, p_cfr_left_edge);
	dib_write_word(b, fe, 223, p_cfr_right_edge);
	dib_write_word(b, fe, 189, (u16)~fe->seg_mask | fe->seg_diff_mask);
	dib_write_word(b, fe, 192, (u16)~fe->seg_mask | fe->seg_diff_mask);
	dib_write_word(b, fe, 225, (u16)~fe->seg_mask | fe->seg_diff_mask);

	if (!autosearching)
		dib_write_word(b, fe, 288, ((u16)~fe->seg_mask | fe->seg_diff_mask) & 0x1fff);
	else
		dib_write_word(b, fe, 288, 0x1fff);

	dib_write_word(b, fe, 211, fe->seg_mask & (u16)~fe->seg_diff_mask);
	dib_write_word(b, fe, 287, (u16)~fe->seg_mask | 0x1000);
	dib_write_word(b, fe, 178, 32);

	for (i = 0; i < 3; i++)
		tmcc_pow += (bw16(c->layer[i].modulation == MODULATION_DQPSK) * 4 + 1) * c->layer[i].segment_count;
	tmcc_pow = (u16)(tmcc_pow * (1 << (9 - 2)));
	dib_write_word(b, fe, 290, tmcc_pow);
	dib_write_word(b, fe, 291, tmcc_pow);
	dib_write_word(b, fe, 292, tmcc_pow);

	if (fe->isdbt_cfg_loaded == 0)
		dib_write_word(b, fe, 250, 3285);
	fe->isdbt_cfg_loaded = 0;
}

/*
 * waitLock は P_search_end0..2 を内部クロック単位で書き、
 * 最後に書いた値を返す。
 */
static u32 wait_lock(struct mb86_bridge *b, struct mb86_torne_fe *fe, u32 internal, u32 wait0_ms, u32 wait1_ms, u32 wait2_ms)
{
	u32 value = 0;
	u16 reg;

	for (reg = 11; reg < 16; reg += 2) {
		switch (reg) {
		case 11:
			value = internal * wait0_ms;
			break;
		case 13:
			value = internal * wait1_ms;
			break;
		case 15:
			value = internal * wait2_ms;
			break;
		}
		dib_write_word(b, fe, reg, (u16)((value >> 16) & 0xffff));
		dib_write_word(b, fe, reg + 1, (u16)(value & 0xffff));
	}
	return value;
}

static void autosearch_start(struct mb86_bridge *b, struct mb86_torne_fe *fe)
{
	struct mb86_torne_channel *c = &fe->c;
	u8 slist = 0;
	u32 internal = dib8090_pll_config_12mhz.internal;
	u32 value;

	if (fe->revision >= 0x8002 && fe->autosearch_state == AUTOSEARCH_SEARCHING_FFT) {
		dib_write_word(b, fe, 37, 0x0065);
		dib_write_word(b, fe, 116, 0x0000);
		dib_modify_word(b, fe, 0, 0x1fff, 0 << 13 | 1 << 15);
		dib_modify_word(b, fe, 1, 0xfffc, 0);
		dib_write_word(b, fe, 6, 0);
		dib_write_word(b, fe, 7, 0);
		dib_write_word(b, fe, 8, 0);
		dib_modify_word(b, fe, 10, 0x200, 16 << 4 | 0 << 0);
		value = wait_lock(b, fe, internal, 20, 20, 20);
		dib_write_word(b, fe, 17, 0);
		dib_write_word(b, fe, 18, 200);
		dib_write_word(b, fe, 19, 0);
		dib_write_word(b, fe, 20, 400);
		dib_write_word(b, fe, 21, (u16)((value >> 16) & 0xffff));
		dib_write_word(b, fe, 22, (u16)(value & 0xffff));
		dib_modify_word(b, fe, 32, 0xf0ff, 9 << 8);
		dib_write_word(b, fe, 355, 2);
		dib_write_word(b, fe, 356, 0);
		dib_write_word(b, fe, 357, 0x111);
		dib_modify_word(b, fe, 770, 0xdfff, 1 << 13);
		dib_modify_word(b, fe, 770, 0xdfff, 0 << 13);
		dib_modify_word(b, fe, 0, 0x7ff, 0 << 15 | 1 << 13);
	} else if (fe->revision >= 0x8002 && fe->autosearch_state == AUTOSEARCH_SEARCHING_GUARD) {
		c->transmission_mode = TRANSMISSION_8K;
		c->guard_interval = GUARD_1_8;
		c->inversion = 0;
		c->layer[0].modulation = MODULATION_QAM64;
		c->layer[0].fec = FEC_2_3;
		c->layer[0].interleaving = 0;
		c->layer[0].segment_count = 13;
		slist = 16;
		c->transmission_mode = fe->found_nfft;
		set_isdbt_common_channel(b, fe, slist, true);
		dib_write_word(b, fe, 6, 0x4);
		dib_write_word(b, fe, 7, 0x8);
		dib_write_word(b, fe, 8, 0x1000);
		(void)wait_lock(b, fe, internal, 50, 200, 1000);
		dib_write_word(b, fe, 355, 3);
		dib_write_word(b, fe, 356, 0);
		dib_write_word(b, fe, 357, 0xf);
		value = dib_read_word(b, fe, 0);
		dib_write_word(b, fe, 0, 1 << 15 | value);
		(void)dib_read_word(b, fe, 1284);
		dib_write_word(b, fe, 0, (u16)value);
	} else {
		c->inversion = 0;
		c->layer[0].modulation = MODULATION_QAM64;
		c->layer[0].fec = FEC_2_3;
		c->layer[0].interleaving = 0;
		c->layer[0].segment_count = 13;
		if (c->guard_interval == GUARD_AUTO) {
			if (c->transmission_mode == TRANSMISSION_AUTO) {
				c->transmission_mode = TRANSMISSION_8K;
				c->guard_interval = GUARD_1_8;
				slist = 7;
				dib_modify_word(b, fe, 0, 0x9fff, 1 << 13);
			} else {
				c->guard_interval = GUARD_1_8;
				slist = 3;
			}
		} else {
			if (c->transmission_mode == TRANSMISSION_AUTO) {
				c->transmission_mode = TRANSMISSION_8K;
				slist = 2;
				dib_modify_word(b, fe, 0, 0x9fff, 1 << 13);
			} else {
				slist = 0;
			}
		}
		set_isdbt_common_channel(b, fe, slist, true);
		dib_write_word(b, fe, 6, 0x4);
		dib_write_word(b, fe, 7, 0x8);
		dib_write_word(b, fe, 8, 0x1000);
		(void)wait_lock(b, fe, internal, 50, 100, 1000);
		value = dib_read_word(b, fe, 0);
		dib_write_word(b, fe, 0, 1 << 15 | value);
		(void)dib_read_word(b, fe, 1284);
		dib_write_word(b, fe, 0, (u16)value);
	}
}

/* autosearchIrq: 0 保留、1 失敗、2 成功、3 FFT 相関の通過 */
static int autosearch_irq(struct mb86_bridge *b, struct mb86_torne_fe *fe)
{
	u16 irq_pending = dib_read_word(b, fe, 1284);

	if (fe->revision >= 0x8002 && fe->autosearch_state == AUTOSEARCH_SEARCHING_FFT) {
		if (irq_pending & 0x1)
			return 3;
	} else {
		if (irq_pending & 0x1)
			return 1;
		if (irq_pending & 0x2)
			return 2;
	}
	return 0;
}

static void viterbi_state(struct mb86_bridge *b, struct mb86_torne_fe *fe, bool on)
{
	u16 tmp = dib_read_word(b, fe, 771);

	if (on)
		dib_write_word(b, fe, 771, tmp & 0xfffd);
	else
		dib_write_word(b, fe, 771, tmp | 1 << 1);
}

static void set_dds(struct mb86_bridge *b, struct mb86_torne_fe *fe, mb86_torne_s32 offset_khz)
{
	u32 abs_offset_khz = offset_khz < 0 ? (u32)(-offset_khz) : (u32)offset_khz;
	u32 dds = dib8090_pll_config_12mhz.ifreq & 0x1ffffff;
	u16 invert = 0;
	u32 ratio = 2;
	mb86_torne_s32 unit_khz_dds_val;
	u32 delta;

	if (dib8090_pll_config_12mhz.ifreq & (1 << 25))
		invert = 1;
	unit_khz_dds_val = (mb86_torne_s32)(67108864 / dib8090_pll_config_12mhz.internal);
	if (offset_khz < 0)
		unit_khz_dds_val *= -1;
	delta = abs_offset_khz * (u32)unit_khz_dds_val;
	if (invert != 0)
		dds -= delta;
	else
		dds += delta;
	if (abs_offset_khz <= dib8090_pll_config_12mhz.internal / ratio) {
		dib_write_word(b, fe, 26, invert);
		dib_write_word(b, fe, 27, (u16)(dds >> 16) & 0x1ff);
		dib_write_word(b, fe, 28, (u16)(dds & 0xffff));
	}
}

static void set_frequency_offset(struct mb86_bridge *b, struct mb86_torne_fe *fe)
{
	u32 current_rf = 1000 * fe->t_current_rf;
	mb86_torne_s32 total_dds_offset_khz;

	current_rf /= 1000;
	total_dds_offset_khz = (mb86_torne_s32)current_rf - (mb86_torne_s32)fe->c.frequency / 1000;
	set_dds(b, fe, total_dds_offset_khz);
}

static const u16 isdbt_symbol_duration[4] = { 26, 101, 63, 0 };

/*
 * getSymbolDuration: 100 µs 単位。6 MHz では割り算が 0 になり
 * どのモードでも 1。
 */
static u32 get_symbol_duration(struct mb86_torne_fe *fe)
{
	int i;

	switch (fe->c.transmission_mode) {
	case TRANSMISSION_2K:
		i = 0;
		break;
	case TRANSMISSION_4K:
		i = 2;
		break;
	default:
		i = 1;
		break;
	}
	return isdbt_symbol_duration[i] / (fe->c.bandwidth_hz / 1000) + 1;
}

static void set_isdbt_loop_params(struct mb86_bridge *b, struct mb86_torne_fe *fe, int loop_step)
{
	u16 reg32 = 0, reg37 = 0;

	switch (loop_step) {
	case LOOP_TUNE_1:
		reg32 = (u16)((9 - fe->mode) << 12 | 6 << 8 | 0x80);
		reg37 = (u16)(3 << 5 | 0 << 4 | (8 - fe->mode));
		break;
	case LOOP_TUNE_2:
		reg32 = (u16)((11 - fe->mode) << 12 | 6 << 8 | 0x80);
		reg37 = (u16)((5 + fe->mode) << 5 | (10 - fe->mode));
		break;
	}
	dib_write_word(b, fe, 32, reg32);
	dib_write_word(b, fe, 37, reg37);
}

static void demod_restart(struct mb86_bridge *b, struct mb86_torne_fe *fe)
{
	dib_write_word(b, fe, 770, 0x4000);
	dib_write_word(b, fe, 770, 0x0000);
}

static void set_sync_wait(struct mb86_bridge *b, struct mb86_torne_fe *fe)
{
	u16 sync_wait;

	switch (fe->c.transmission_mode) {
	case TRANSMISSION_8K:
		sync_wait = 256;
		break;
	case TRANSMISSION_4K:
		sync_wait = 128;
		break;
	default:
		sync_wait = 64;
		break;
	}
	if (CFG_DIVERSITY_DELAY == 0)
		sync_wait = (u16)((int)sync_wait * (1 << fe->c.guard_interval) * 3 / 2 + 48);
	else
		sync_wait = (u16)((int)sync_wait * (1 << fe->c.guard_interval) * 3 / 2 + CFG_DIVERSITY_DELAY);
	dib_modify_word(b, fe, 273, 0x000f, sync_wait << 4);
}

/*
 * getTimeout: delay は 100 µs 単位 (symbolDependent のときは
 * シンボル数)。期限はミリ秒へ切り上げる。
 */
static u64 get_timeout(struct mb86_bridge *b, struct mb86_torne_fe *fe, u32 delay, bool symbol_dependent)
{
	if (symbol_dependent)
		delay *= fe->symbol_duration;
	return fe_now_ms(b, fe) + ((u64)delay * 100 + 999) / 1000;
}

static u16 read_lock(struct mb86_bridge *b, struct mb86_torne_fe *fe)
{
	return dib_read_word(b, fe, 568);
}

static bool is_manual_mode(struct mb86_torne_channel *c)
{
	int n_segs = 0;
	int i;

	if (c->delivery_system != SYSTEM_ISDBT)
		return false;
	if (c->transmission_mode == TRANSMISSION_AUTO)
		return false;
	if (c->guard_interval == GUARD_AUTO)
		return false;
	if (c->isdbt_layer_enabled == 0)
		return false;
	for (i = 0; i < 3; i++) {
		if ((c->isdbt_layer_enabled & (1 << i)) == 0)
			continue;
		if (c->layer[i].segment_count > 13 || c->layer[i].segment_count == 0) {
			c->isdbt_layer_enabled &= ~(1 << i);
			continue;
		}
		n_segs += c->layer[i].segment_count;
		if (c->layer[i].modulation == MODULATION_QAM_AUTO || c->layer[i].fec == FEC_AUTO)
			return false;
	}
	if (n_segs == 0 || n_segs > 13)
		return false;
	return true;
}

/*
 * dibTune は復調器の状態機械を 1 段階進め、次の段階までの
 * 待ち (100 µs 単位) を返す。機械が止まれば 0。
 */
static int dib_tune(struct mb86_bridge *b, struct mb86_torne_fe *fe)
{
	struct mb86_torne_channel *c = &fe->c;
	u16 locks = 0;
	u16 deeper_interleaver = 0;
	int ret = 1;
	u64 now = fe_now_ms(b, fe);

	switch (fe->tune_state) {
	case DEMOD_START:
		(void)read_unc_blocks(b, fe);
		fe->status = STATUS_TUNE_PENDING;
		if (is_manual_mode(c))
			fe->channel_parameters_set = 1;
		else
			fe->channel_parameters_set = 0;
		viterbi_state(b, fe, false);
		dib_modify_word(b, fe, 285, 0x60, 0);
		set_frequency_offset(b, fe);
		set_bandwidth(b, fe);
		if (fe->channel_parameters_set == 0) {
			fe->autosearch_state = AUTOSEARCH_SEARCHING_FFT;
			fe->found_nfft = TRANSMISSION_AUTO;
			fe->found_guard = GUARD_AUTO;
			fe->tune_state = DEMOD_SEARCH_NEXT;
		} else {
			fe->autosearch_state = AUTOSEARCH_DONE;
			fe->tune_state = DEMOD_STEP_3;
		}
		fe->symbol_duration = (u8)get_symbol_duration(fe);
		break;

	case DEMOD_SEARCH_NEXT:
		autosearch_start(b, fe);
		ret = 15;
		fe->tune_state = DEMOD_STEP_1;
		break;

	case DEMOD_STEP_1:
		switch (autosearch_irq(b, fe)) {
		case 1:
			fe->status = STATUS_TUNE_FAILED;
			fe->autosearch_state = AUTOSEARCH_DONE;
			fe->tune_state = DEMOD_STOP;
			break;
		case 2:
			fe->status = STATUS_FFT_SUCCESS;
			fe->tune_state = DEMOD_STEP_3;
			if (fe->autosearch_state == AUTOSEARCH_SEARCHING_GUARD)
				fe->tune_state = DEMOD_STEP_2;
			else
				fe->autosearch_state = AUTOSEARCH_DONE;
			break;
		case 3:
			fe->tune_state = DEMOD_STEP_2;
			break;
		}
		break;

	case DEMOD_STEP_2:
		switch (fe->autosearch_state) {
		case AUTOSEARCH_SEARCHING_FFT: {
			u32 corm[4];
			int max_value = 0;
			int find_index;

			corm[2] = (u32)dib_read_word(b, fe, 594) << 16 | dib_read_word(b, fe, 595);
			corm[1] = (u32)dib_read_word(b, fe, 596) << 16 | dib_read_word(b, fe, 597);
			corm[0] = (u32)dib_read_word(b, fe, 598) << 16 | dib_read_word(b, fe, 599);
			for (find_index = 1; find_index < 3; find_index++) {
				if (corm[max_value] < corm[find_index])
					max_value = find_index;
			}
			switch (max_value) {
			case 0:
				fe->found_nfft = TRANSMISSION_2K;
				break;
			case 1:
				fe->found_nfft = TRANSMISSION_4K;
				break;
			default:
				fe->found_nfft = TRANSMISSION_8K;
				break;
			}
			fe->tune_state = DEMOD_SEARCH_NEXT;
			fe->autosearch_state = AUTOSEARCH_SEARCHING_GUARD;
			ret = 10;
			break;
		}
		case AUTOSEARCH_SEARCHING_GUARD:
			fe->found_guard = dib_read_word(b, fe, 570) & 0x3;
			fe->tune_state = DEMOD_STEP_3;
			break;
		default:
			fe->status = STATUS_TUNE_FAILED;
			fe->autosearch_state = AUTOSEARCH_DONE;
			fe->tune_state = DEMOD_STOP;
			break;
		}
		break;

	case DEMOD_STEP_3:
		set_isdbt_loop_params(b, fe, LOOP_TUNE_1);
		set_isdbt_common_channel(b, fe, 0, false);
		fe->tune_state = DEMOD_STEP_4;
		break;

	case DEMOD_STEP_4:
		demod_restart(b, fe);
		set_sync_wait(b, fe);
		set_diversity_in(b, fe, fe->diversity_onoff);
		locks = (dib_read_word(b, fe, 180) >> 6) & 0x3f;
		fe->timeout_ms = get_timeout(b, fe, 2 * locks, true);
		fe->tune_state = DEMOD_STEP_5;
		break;

	case DEMOD_STEP_5:
		locks = read_lock(b, fe);
		if (locks & (0x3 << 11)) {
			update_timf(b, fe);
			if (fe->differential_constellation == 0) {
				fe->timeout_ms = get_timeout(b, fe, 20 * ((dib_read_word(b, fe, 188) >> 5) & 0x1f), true);
				fe->tune_state = DEMOD_STEP_7;
			} else {
				fe->tune_state = DEMOD_STEP_8;
			}
		} else if (now > fe->timeout_ms) {
			fe->tune_state = DEMOD_STEP_6;
		}
		break;

	case DEMOD_STEP_6:
		viterbi_state(b, fe, true);
		set_isdbt_loop_params(b, fe, LOOP_TUNE_2);
		fe->tune_state = DEMOD_STOP;
		fe->status = STATUS_TUNE_FAILED;
		break;

	case DEMOD_STEP_7:
		locks = read_lock(b, fe);
		if (locks & (1 << 10)) {
			ret = 14;
			fe->tune_state = DEMOD_STEP_8;
		} else if (now > fe->timeout_ms) {
			fe->tune_state = DEMOD_STEP_6;
		}
		break;

	case DEMOD_STEP_8:
		viterbi_state(b, fe, true);
		set_isdbt_loop_params(b, fe, LOOP_TUNE_2);
		fe->tune_state = DEMOD_STEP_9;
		fe->status = STATUS_LOCKED;
		break;

	case DEMOD_STEP_9:
		if ((dib_read_word(b, fe, 1291) >> 9) & 0x1) {
			int i;

			for (i = 0; i < 3; i++) {
				if (c->layer[i].interleaving >= deeper_interleaver) {
					if (c->layer[i].segment_count > 0) {
						deeper_interleaver = c->layer[0].interleaving;
						fe->longest_intl_layer = (u8)i;
					}
				}
			}
			switch (deeper_interleaver) {
			case 0:
				locks = 2;
				break;
			case 3:
				locks = 8;
				break;
			default:
				locks = 2 * deeper_interleaver;
				break;
			}
			if (fe->diversity_onoff != 0)
				locks *= 2;
			fe->timeout_ms = now + 200 * (u64)locks;
			fe->tune_state = DEMOD_STEP_10;
		} else {
			fe->tune_state = DEMOD_STOP;
		}
		break;

	case DEMOD_STEP_10:
		locks = read_lock(b, fe);
		if (locks & (1 << (7 - fe->longest_intl_layer))) {
			fe->status = STATUS_DATA_LOCKED;
			fe->tune_state = DEMOD_STOP;
		} else if (now > fe->timeout_ms) {
			if (locks & (0x7 << 5))
				fe->status = STATUS_DATA_LOCKED;
			else
				fe->status = STATUS_TUNE_FAILED;
			fe->tune_state = DEMOD_STOP;
		}
		break;
	}

	if (fe->tune_state == DEMOD_STOP)
		ret = 0;
	if (ret > 0 && fe->tune_state > DEMOD_STEP_3)
		return ret * fe->symbol_duration;
	if (ret > 0 && ret < fe->symbol_duration)
		return fe->symbol_duration;
	return ret;
}

static int read_status_bits(struct mb86_bridge *b, struct mb86_torne_fe *fe)
{
	u16 lock = read_lock(b, fe);
	int stat = 0;

	if ((lock >> 13) & 1)
		stat |= FE_HAS_SIGNAL;
	if ((lock >> 8) & 1)
		stat |= FE_HAS_CARRIER;
	if (((lock >> 1) & 0xf) == 0xf)
		stat |= FE_HAS_SYNC;
	if ((lock >> 12) & 1 && (lock >> 5) & 7)
		stat |= FE_HAS_LOCK;
	if ((lock >> 12) & 1) {
		if (dib_read_word(b, fe, 554) & 0x01)
			stat |= FE_HAS_VITERBI;
		if (dib_read_word(b, fe, 555) & 0x01)
			stat |= FE_HAS_VITERBI;
		if (dib_read_word(b, fe, 556) & 0x01)
			stat |= FE_HAS_VITERBI;
	}
	return stat;
}

/*
 * getFrontend は自動探索が見つけたパラメーターをチャンネルへ
 * 読み戻す。
 */
static void get_frontend(struct mb86_bridge *b, struct mb86_torne_fe *fe)
{
	struct mb86_torne_channel *c = &fe->c;
	u16 val;
	int i;

	c->bandwidth_hz = 6000000;
	if ((read_status_bits(b, fe) & FE_HAS_SYNC) == 0)
		return;
	(void)dib_read_word(b, fe, 508);
	val = dib_read_word(b, fe, 570);
	c->inversion = (val & 0x40) >> 6;
	switch ((val & 0x30) >> 4) {
	case 1:
		c->transmission_mode = TRANSMISSION_2K;
		break;
	case 2:
		c->transmission_mode = TRANSMISSION_4K;
		break;
	default:
		c->transmission_mode = TRANSMISSION_8K;
		break;
	}
	switch (val & 0x3) {
	case 0:
		c->guard_interval = GUARD_1_32;
		break;
	case 1:
		c->guard_interval = GUARD_1_16;
		break;
	case 2:
		c->guard_interval = GUARD_1_8;
		break;
	case 3:
		c->guard_interval = GUARD_1_4;
		break;
	}
	val = dib_read_word(b, fe, 505);
	c->isdbt_partial = val & 1;
	for (i = 0; i < 3; i++) {
		val = dib_read_word(b, fe, 493 + i) & 0x0f;
		c->layer[i].segment_count = (u8)val;
		val = dib_read_word(b, fe, 499 + i) & 0x3;
		if (val == 3)
			val = 4;
		c->layer[i].interleaving = (u8)val;
		val = dib_read_word(b, fe, 481 + i);
		switch (val & 0x7) {
		case 1:
			c->layer[i].fec = FEC_1_2;
			break;
		case 2:
			c->layer[i].fec = FEC_2_3;
			break;
		case 3:
			c->layer[i].fec = FEC_3_4;
			break;
		case 5:
			c->layer[i].fec = FEC_5_6;
			break;
		default:
			c->layer[i].fec = FEC_7_8;
			break;
		}
		val = dib_read_word(b, fe, 487 + i);
		switch (val & 0x3) {
		case 0:
			c->layer[i].modulation = MODULATION_DQPSK;
			break;
		case 1:
			c->layer[i].modulation = MODULATION_QPSK;
			break;
		case 2:
			c->layer[i].modulation = MODULATION_QAM16;
			break;
		default:
			c->layer[i].modulation = MODULATION_QAM64;
			break;
		}
	}
}

/* ---- チューナー (DiB0090) ---- */

/* dib0090 レジスター 0x1B / 0x24 の有効ビット */
#define EN_IQADC 0x0040
#define EN_PLL 0x0020
#define EN_BB 0x0008
#define EN_LO 0x0004
#define EN_BIAS 0x0001
#define EN_DIG_CLK 0x0080
#define EN_CRYSTAL 0x0002
#define EN_UHF 0x22e9
#define EN_VHF 0x44e9
#define EN_CAB 0x88e9

/* 較正フラグ */
#define DC_CAL 0x1
#define WBD_CAL 0x2
#define TEMP_CAL 0x4
#define CAPTRIM_CAL 0x8

#define KROSUS_PLL_LOCKED 0x800
#define KROSUS 0x2
#define SOC_VERSION 0x02
#define P1AB 0x0
#define P1C 0x1
#define P1DEF 0x3
#define P1G 0x7
#define P1G21R2 0xf
#define MP001 0x1
#define MP005 0x4
#define MP008 0x6
#define MP009 0x7

#define ADC_TARGET (-220)
#define GAIN_ALPHA 5
#define WBD_ALPHA 6
#define INTERN_WAIT 10
#define CAP_VALUE_MIN 9
#define CAP_VALUE_MAX 40
#define HR_MIN 25
#define HR_MAX 40
#define POLY_MIN 0
#define POLY_MAX 8
#define WBD_MUX 0x781
#define LPF 100

static u16 tun_read_reg(struct mb86_bridge *b, struct mb86_torne_fe *fe, u8 reg)
{
	u8 rbuf[2];
	int ret;

	if (fe->err)
		return 0;
	if (tuner_gate(b, fe, DIB_TUNER_ADDR8))
		return 0;
	ret = mb86_i2c_transfer(b, DIB_TUNER_ADDR7, &reg, 1, rbuf, sizeof(rbuf));
	if (ret) {
		fe_record(fe, ret);
		return 0;
	}
	return (u16)rbuf[0] << 8 | rbuf[1];
}

static void tun_write_reg(struct mb86_bridge *b, struct mb86_torne_fe *fe, u8 reg, u16 value)
{
	u8 wbuf[3];
	int ret;

	if (fe->err)
		return;
	if (tuner_gate(b, fe, DIB_TUNER_ADDR8))
		return;
	wbuf[0] = reg;
	wbuf[1] = (u8)(value >> 8);
	wbuf[2] = (u8)value;
	ret = mb86_i2c_transfer(b, DIB_TUNER_ADDR7, wbuf, sizeof(wbuf), NULL, 0);
	if (ret)
		fe_record(fe, ret);
}

static void tun_write_regs(struct mb86_bridge *b, struct mb86_torne_fe *fe, u8 reg, const u16 *values, unsigned int count)
{
	unsigned int i;

	for (i = 0; i < count; i++) {
		tun_write_reg(b, fe, reg, values[i]);
		reg++;
	}
}

static void tun_set_default_config(struct mb86_bridge *b, struct mb86_torne_fe *fe, const u16 *n)
{
	unsigned int p = 0;

	for (;;) {
		u16 count = n[p];
		u8 reg;

		if (count == 0)
			return;
		reg = (u8)n[p + 1];
		p += 2;
		for (; count > 0; count--) {
			tun_write_reg(b, fe, reg, n[p]);
			p++;
			reg++;
		}
	}
}

static int tun_identify(struct mb86_bridge *b, struct mb86_torne_fe *fe)
{
	u16 v = tun_read_reg(b, fe, 0x1a);

	if (fe->err)
		return fe->err;
	fe->t_id_p1g = 0;
	fe->t_id_in_soc = 0;
	v &= ~KROSUS_PLL_LOCKED;
	fe->t_id_version = (u8)(v & 0xff);
	fe->t_id_product = (u8)((v >> 8) & 0xf);
	if (fe->t_id_product != KROSUS)
		return -ENODEV;
	if ((fe->t_id_version & 0x3) == SOC_VERSION)
		return -ENODEV;	/* SoC 版は DiB7090 / DiB8096P 用で対象外 */
	switch ((fe->t_id_version >> 5) & 0x7) {
	case MP001:
	case MP005:
	case MP008:
	case MP009:
		break;
	default:
		return -ENODEV;
	}
	switch (fe->t_id_version & 0x1f) {
	case P1G21R2:
	case P1G:
		fe->t_id_p1g = 1;
		break;
	case P1DEF:
	case P1C:
		break;
	case P1AB:
		return -ENODEV;	/* P1-A/B は無効化されている */
	default:
		return -ENODEV;
	}
	return 0;
}

/*
 * チューナーのリセットとスリープは復調器の GPIO5 (負論理) と
 * GPIO0 が担う。
 */
static void tun_reset_line(struct mb86_bridge *b, struct mb86_torne_fe *fe, int onoff)
{
	u8 v = 0;

	if (onoff == 0)
		v = 1;
	dib_set_gpio(b, fe, 5, 0, v);
}

static void tun_sleep_line(struct mb86_bridge *b, struct mb86_torne_fe *fe, int onoff)
{
	dib_set_gpio(b, fe, 0, 0, (u8)onoff);
}

static void tun_reset_digital(struct mb86_bridge *b, struct mb86_torne_fe *fe)
{
	u16 not_analog = 0;
	u16 pll_cfg;

	if (CFG_ANALOG_OUTPUT == 0)
		not_analog = 1;
	tun_sleep_line(b, fe, 0);
	fe_msleep(b, 10);
	tun_reset_line(b, fe, 1);
	fe_msleep(b, 10);
	tun_reset_line(b, fe, 0);
	fe_msleep(b, 10);

	tun_write_reg(b, fe, 0x24, EN_PLL | EN_CRYSTAL);
	tun_write_reg(b, fe, 0x1b, EN_DIG_CLK | EN_PLL | EN_CRYSTAL);
	tun_write_reg(b, fe, 0x20, (CFG_IO_ADC_CLOCK_RATIO - 1) << 11 | 0 << 10 | 1 << 9 | 1 << 8 | 0 << 4 | 0);
	if (CFG_CLKOUT_DRIVE != 0) {
		tun_write_reg(b, fe, 0x23, 0 << 15 | not_analog << 14 | 2 << 10 | 1 << 9 | 0 << 8 |
			CFG_CLKOUT_DRIVE << 5 | CFG_CLKOUT_TO_BAMSE << 4 | 0 << 2 | 0);
	} else {
		tun_write_reg(b, fe, 0x23, 0 << 15 | not_analog << 14 | 2 << 10 | 1 << 9 | 0 << 8 | 7 << 5 |
			CFG_CLKOUT_TO_BAMSE << 4 | 0 << 2 | 0);
	}
	pll_cfg = tun_read_reg(b, fe, 0x21);
	if (CFG_IO_PLL_BYPASS != 0) {
		pll_cfg |= CFG_IO_PLL_BYPASS << 15;
		tun_write_reg(b, fe, 0x21, pll_cfg);
	}
}

static void tun_wakeup(struct mb86_bridge *b, struct mb86_torne_fe *fe)
{
	tun_sleep_line(b, fe, 0);
	tun_write_reg(b, fe, 0x23, tun_read_reg(b, fe, 0x23) | 1 << 14);
}

static void tun_dcc_freq(struct mb86_bridge *b, struct mb86_torne_fe *fe, u8 fast)
{
	if (fast != 0)
		tun_write_reg(b, fe, 0x04, 0);
	else
		tun_write_reg(b, fe, 0x04, 1);
}

static void tun_set_boost(struct mb86_torne_fe *fe, u16 onoff)
{
	fe->t_bb1_def &= ~0x2000;
	fe->t_bb1_def |= onoff << 13;
}

static void tun_set_rf_ramp_pwm(struct mb86_bridge *b, struct mb86_torne_fe *fe, const u16 *cfg, unsigned int len)
{
	fe->t_rf_ramp = cfg;
	fe->t_rf_ramp_len = len;
	tun_write_reg(b, fe, 0x2a, 0xffff);
	tun_write_regs(b, fe, 0x2c, cfg + 3, 6);
	tun_write_regs(b, fe, 0x3e, cfg + 9, 2);
}

static void tun_set_bb_ramp_pwm(struct mb86_bridge *b, struct mb86_torne_fe *fe, const u16 *cfg, unsigned int len)
{
	u16 boost = 0;

	fe->t_bb_ramp = cfg;
	fe->t_bb_ramp_len = len;
	if (cfg[0] > 500)
		boost = 1;
	tun_set_boost(fe, boost);
	tun_write_reg(b, fe, 0x33, 0xffff);
	tun_write_regs(b, fe, 0x35, cfg + 3, 4);
}

static void tun_pwm_gain_reset(struct mb86_bridge *b, struct mb86_torne_fe *fe)
{
	const u16 *bb_ramp = bb_ramp_pwm_normal;
	const u16 *rf_ramp = NULL;
	unsigned int rf_ramp_len = 0;
	u16 en_pwm_rf_mux = 1;

	if (CFG_USE_PWM_AGC != 0) {
		switch (fe->t_current_band) {
		case BAND_CBAND:
			rf_ramp = rf_ramp_pwm_cband;
			rf_ramp_len = sizeof(rf_ramp_pwm_cband) / sizeof(rf_ramp_pwm_cband[0]);
			break;
		case BAND_VHF:
			rf_ramp = rf_ramp_pwm_vhf;
			rf_ramp_len = sizeof(rf_ramp_pwm_vhf) / sizeof(rf_ramp_pwm_vhf[0]);
			break;
		case BAND_UHF:
			rf_ramp = rf_ramp_pwm_uhf;
			rf_ramp_len = sizeof(rf_ramp_pwm_uhf) / sizeof(rf_ramp_pwm_uhf[0]);
			break;
		}
		if (rf_ramp != NULL)
			tun_set_rf_ramp_pwm(b, fe, rf_ramp, rf_ramp_len);
		tun_set_bb_ramp_pwm(b, fe, bb_ramp, sizeof(bb_ramp_pwm_normal) / sizeof(bb_ramp_pwm_normal[0]));
		if (rf_ramp != NULL && ((fe->t_rf_ramp != NULL && fe->t_rf_ramp[0] == 0) ||
			(fe->t_current_band == BAND_CBAND && (fe->t_id_version & 0x1f) <= P1DEF)))
			en_pwm_rf_mux = 0;
		tun_write_reg(b, fe, 0x32, en_pwm_rf_mux << 12 | en_pwm_rf_mux << 11);
		tun_write_reg(b, fe, 0x04, 1);
		tun_write_reg(b, fe, 0x39, 1 << 10);
	}
}

/* ---- ソフトウェア AGC ---- */

struct slope {
	mb86_torne_s16 range_value;
	mb86_torne_s16 slope;
};

static const struct slope dib0090_wbd_slopes[] = {
	{ 66, 120 },
	{ 600, 170 },
	{ 170, 250 }
};

static u16 slopes_to_scale(const struct slope *slopes, unsigned int count, mb86_torne_s16 val)
{
	u16 ret = 0;
	unsigned int i;

	for (i = 0; i < count; i++) {
		u16 rest;

		if (val > slopes[i].range_value)
			rest = (u16)slopes[i].range_value;
		else
			rest = (u16)val;
		ret += (u16)(((int)rest * slopes[i].slope) / slopes[i].range_value);
		val -= (mb86_torne_s16)rest;
	}
	return ret;
}

static mb86_torne_s16 tun_wbd_to_db(struct mb86_torne_fe *fe, u16 wbd)
{
	wbd &= 0x3ff;
	if (wbd < fe->t_wbd_offset)
		wbd = 0;
	else
		wbd -= fe->t_wbd_offset;
	return (mb86_torne_s16)(-640 + (mb86_torne_s16)slopes_to_scale(dib0090_wbd_slopes,
		sizeof(dib0090_wbd_slopes) / sizeof(dib0090_wbd_slopes[0]), (mb86_torne_s16)wbd));
}

static void tun_wbd_target_for(struct mb86_torne_fe *fe)
{
	u16 offset = 250;

	if (fe->t_current_band == BAND_VHF)
		offset = CFG_WBD_VHF_OFFSET;
	if (fe->t_current_band == BAND_CBAND)
		offset = CFG_WBD_CBAND_OFFSET;
	fe->t_wbd_target = tun_wbd_to_db(fe, fe->t_wbd_offset + offset);
}

/*
 * rampAt は表の範囲外では 0 を返す (原典は表の先を読む Linux
 * の挙動を 0 で置き換えている)。
 */
static u16 ramp_at(const u16 *ramp, unsigned int len, int index)
{
	if (index >= 0 && (unsigned int)index < len)
		return ramp[index];
	return 0;
}

static void tun_gain_apply(struct mb86_bridge *b, struct mb86_torne_fe *fe,
	mb86_torne_s16 gain_delta, mb86_torne_s16 top_delta, bool force)
{
	u16 gain_reg[4] = { 0, 0, 0, 0 };
	static const u8 regs[4] = { 0x08, 0x0a, 0x0f, 0x01 };
	u16 gain;
	u16 rf, bb;
	const u16 *ramp;
	unsigned int ramp_len;
	int at;
	u16 ref;
	int i;

	if (top_delta < -511)
		top_delta = -511;
	if (top_delta > 511)
		top_delta = 511;
	if (force) {
		top_delta = (mb86_torne_s16)((mb86_torne_s32)top_delta * (1 << WBD_ALPHA));
		gain_delta = (mb86_torne_s16)((mb86_torne_s32)gain_delta * (1 << GAIN_ALPHA));
	}

	if ((mb86_torne_s32)top_delta >= (mb86_torne_s32)(mb86_torne_s16)(u16)(fe->t_rf_ramp[0] << WBD_ALPHA) - fe->t_rf_gain_limit)
		fe->t_rf_gain_limit = (mb86_torne_s16)(u16)(fe->t_rf_ramp[0] << WBD_ALPHA);
	else
		fe->t_rf_gain_limit += top_delta;
	if (fe->t_rf_gain_limit < 0)
		fe->t_rf_gain_limit = 0;

	gain = (u16)(((u16)((u16)(fe->t_rf_gain_limit >> WBD_ALPHA) + fe->t_bb_ramp[0])) << GAIN_ALPHA);
	if ((mb86_torne_s32)gain_delta >= (mb86_torne_s32)(mb86_torne_s16)gain - fe->t_current_gain)
		fe->t_current_gain = (mb86_torne_s16)gain;
	else
		fe->t_current_gain += gain_delta;
	if (fe->t_current_gain < 0)
		fe->t_current_gain = 0;

	gain = (u16)(fe->t_current_gain >> GAIN_ALPHA);

	if (gain > (u16)(fe->t_rf_gain_limit >> WBD_ALPHA)) {
		rf = (u16)(fe->t_rf_gain_limit >> WBD_ALPHA);
		bb = gain - rf;
		if (bb > fe->t_bb_ramp[0])
			bb = fe->t_bb_ramp[0];
	} else {
		rf = gain;
		bb = 0;
	}
	fe->t_gain[0] = rf;
	fe->t_gain[1] = bb;

	ramp = fe->t_rf_ramp;
	ramp_len = fe->t_rf_ramp_len;
	at = 1;
	ref = rf;
	for (i = 0; i < 7; i++) {
		int g0 = ramp_at(ramp, ramp_len, at);
		int g1 = ramp_at(ramp, ramp_len, at + 1);
		int g2 = ramp_at(ramp, ramp_len, at + 2);
		u16 v;

		if (g0 == 0 || (int)ref < g1 - g0)
			v = 0;
		else if ((int)ref >= g1)
			v = (u16)g2;
		else
			v = (u16)(((int)ref - (g1 - g0)) * g2 / g0);
		switch (i) {
		case 0:
			gain_reg[0] = v;
			break;
		case 1:
			gain_reg[0] |= (u16)(v << 7);
			break;
		case 2:
			gain_reg[1] = v;
			break;
		case 3:
			gain_reg[1] |= (u16)(v << 7);
			break;
		case 4:
			gain_reg[2] = v | fe->t_rf_lt_def;
			break;
		case 5:
			gain_reg[3] = (u16)(v << 3);
			break;
		case 6:
			gain_reg[3] |= (u16)(v << 8);
			break;
		}
		at += 3;
		if (i == 4) {
			ramp = fe->t_bb_ramp;
			ramp_len = fe->t_bb_ramp_len;
			at = 1;
			ref = bb;
		}
	}
	gain_reg[3] |= fe->t_bb1_def;
	gain_reg[3] |= (u16)((bb % 10) * 100 / 125);

	for (i = 0; i < 4; i++) {
		u16 v = gain_reg[i];

		if (force || fe->t_gain_reg[i] != v) {
			fe->t_gain_reg[i] = v;
			tun_write_reg(b, fe, regs[i], v);
		}
	}
}

static void tun_set_rf_ramp(struct mb86_torne_fe *fe, const u16 *cfg, unsigned int len)
{
	fe->t_rf_ramp = cfg;
	fe->t_rf_ramp_len = len;
}

static void tun_set_bb_ramp(struct mb86_torne_fe *fe, const u16 *cfg, unsigned int len)
{
	u16 boost = 0;

	fe->t_bb_ramp = cfg;
	fe->t_bb_ramp_len = len;
	if (cfg[0] > 500)
		boost = 1;
	tun_set_boost(fe, boost);
}

static u32 tun_get_slow_adc_val(struct mb86_bridge *b, struct mb86_torne_fe *fe)
{
	return tun_read_reg(b, fe, 0x1d);
}

static mb86_torne_s16 iabs16(mb86_torne_s16 v)
{
	if (v < 0)
		return -v;
	return v;
}

/*
 * tunGainControl はソフトウェア AGC を 1 段階進め、待ち
 * (ms) を返す。
 */
static int tun_gain_control(struct mb86_bridge *b, struct mb86_torne_fe *fe)
{
	int ret = 10;
	bool apply_gain_immediately = true;
	mb86_torne_s16 wbd_error = 0, adc_error = 0;

	if (fe->t_tune_state == AGC_START) {
		fe->t_agc_freeze = 0;
		tun_write_reg(b, fe, 0x04, 0x0);
		if (fe->t_current_band == BAND_VHF && fe->t_id_p1g == 0) {
			tun_set_rf_ramp(fe, rf_ramp_pwm_vhf, sizeof(rf_ramp_pwm_vhf) / sizeof(rf_ramp_pwm_vhf[0]));
			tun_set_bb_ramp(fe, bb_ramp_pwm_normal, sizeof(bb_ramp_pwm_normal) / sizeof(bb_ramp_pwm_normal[0]));
		} else if (fe->t_current_band == BAND_CBAND && fe->t_id_p1g == 0) {
			tun_set_rf_ramp(fe, rf_ramp_pwm_cband, sizeof(rf_ramp_pwm_cband) / sizeof(rf_ramp_pwm_cband[0]));
			tun_set_bb_ramp(fe, bb_ramp_pwm_normal, sizeof(bb_ramp_pwm_normal) / sizeof(bb_ramp_pwm_normal[0]));
		} else if ((fe->t_current_band == BAND_CBAND || fe->t_current_band == BAND_VHF) && fe->t_id_p1g != 0) {
			tun_set_rf_ramp(fe, rf_ramp_pwm_cband_7090p, sizeof(rf_ramp_pwm_cband_7090p) / sizeof(rf_ramp_pwm_cband_7090p[0]));
			tun_set_bb_ramp(fe, bb_ramp_pwm_normal_socs, sizeof(bb_ramp_pwm_normal_socs) / sizeof(bb_ramp_pwm_normal_socs[0]));
		} else {
			tun_set_rf_ramp(fe, rf_ramp_pwm_uhf, sizeof(rf_ramp_pwm_uhf) / sizeof(rf_ramp_pwm_uhf[0]));
			tun_set_bb_ramp(fe, bb_ramp_pwm_normal, sizeof(bb_ramp_pwm_normal) / sizeof(bb_ramp_pwm_normal[0]));
		}
		tun_write_reg(b, fe, 0x32, 0);
		tun_write_reg(b, fe, 0x39, 0);
		tun_wbd_target_for(fe);
		fe->t_rf_gain_limit = (mb86_torne_s16)(u16)(fe->t_rf_ramp[0] << WBD_ALPHA);
		fe->t_current_gain = (mb86_torne_s16)(u16)((u16)((fe->t_rf_ramp[0] + fe->t_bb_ramp[0]) / 2) << GAIN_ALPHA);
		fe->t_tune_state = AGC_STEP_0;
	} else if (fe->t_agc_freeze == 0) {
		int cnt = 1;
		mb86_torne_s16 wbd = 0;
		int i;

		if (fe->t_tune_state == AGC_STEP_0)
			cnt = 5;
		for (i = 0; i < cnt; i++)
			wbd += tun_wbd_to_db(fe, (u16)tun_get_slow_adc_val(b, fe));
		wbd /= cnt;
		wbd_error = fe->t_wbd_target - wbd;

		if (fe->t_tune_state == AGC_STEP_0) {
			if (wbd_error < 0 && fe->t_rf_gain_limit > 0 && fe->t_id_p1g == 0) {
				u16 ltg2 = (fe->t_rf_lt_def >> 10) & 0x7;

				if (fe->t_current_band == BAND_CBAND && ltg2 != 0) {
					ltg2 >>= 1;
					fe->t_rf_lt_def &= ltg2 << 10;
				}
			} else {
				fe->t_agc_step = 0;
				fe->t_tune_state = AGC_STEP_1;
			}
		} else {
			mb86_torne_s32 adc = dib_get_adc_power(b, fe, 1);

			adc = (mb86_torne_s32)(((long long)adc * 355774 + (1 << 20)) >> 21);
			adc_error = (mb86_torne_s16)(ADC_TARGET - adc);
			if (fe->t_tune_state == AGC_STEP_1) {
				u8 step = fe->t_agc_step;

				fe->t_agc_step++;
				if (iabs16(adc_error) < 50 || step > 5) {
					tun_write_reg(b, fe, 0x02, 1 << 15 | 3 << 11 | 6 << 6 | 32);
					tun_write_reg(b, fe, 0x04, 0x01);
					fe->t_tune_state = AGC_STOP;
				}
			} else {
				ret = 100;
				apply_gain_immediately = false;
			}
		}
	}

	if (fe->t_agc_freeze == 0)
		tun_gain_apply(b, fe, adc_error, wbd_error, apply_gain_immediately);
	return ret;
}

static void tun_set_dc_servo(struct mb86_bridge *b, struct mb86_torne_fe *fe, u8 dc_servo_cutoff)
{
	if (dc_servo_cutoff < 4)
		tun_write_reg(b, fe, 0x04, dc_servo_cutoff);
}

static u16 tun_get_wbd_target(struct mb86_bridge *b, struct mb86_torne_fe *fe)
{
	u32 f_mhz = fe->c.frequency / 1000000;
	mb86_torne_s32 current_temp = fe->t_temperature;
	unsigned int index = 0;
	const struct wbd_slope *wbd;
	mb86_torne_s32 wbd_t_hot, wbd_t_cold;

	while (f_mhz > dib8090_wbd_table[index].max_freq)
		index++;
	wbd = &dib8090_wbd_table[index];
	if (current_temp < 0)
		current_temp = 0;
	if (current_temp > 128)
		current_temp = 128;
	fe->t_wbd_mux &= ~(7 << 13);
	if (wbd->wbd_gain != 0)
		fe->t_wbd_mux |= (u16)wbd->wbd_gain << 13;
	else
		fe->t_wbd_mux |= 4 << 13;
	tun_write_reg(b, fe, 0x10, fe->t_wbd_mux);
	wbd_t_hot = (mb86_torne_s32)((u32)wbd->offset_hot - (((u32)wbd->slope_hot * f_mhz) >> 6));
	wbd_t_cold = (mb86_torne_s32)((u32)wbd->offset_cold - (((u32)wbd->slope_cold * f_mhz) >> 6));
	wbd_t_cold += ((wbd_t_hot - wbd_t_cold) * current_temp) >> 7;
	fe->t_wbd_target = tun_wbd_to_db(fe, (u16)((mb86_torne_s32)fe->t_wbd_offset + wbd_t_cold));
	return (u16)((mb86_torne_s32)fe->t_wbd_offset + wbd_t_cold);
}

/*
 * tunSetEfuse は工場で焼かれたベースバンドの調整値を読み、
 * ヒューズが空白なら測定から求める。
 */
static void tun_set_efuse(struct mb86_bridge *b, struct mb86_torne_fe *fe)
{
	u16 e2 = tun_read_reg(b, fe, 0x26);
	u16 e4 = tun_read_reg(b, fe, 0x28);
	u8 n = 0;

	if ((int)fe->t_id_version == P1DEF || (int)fe->t_id_version == P1G || e2 == 0xffff) {
		u16 cal;

		tun_write_reg(b, fe, 0x22, 0x10);
		cal = (tun_read_reg(b, fe, 0x22) >> 6) & 0x3ff;
		if (cal < 670 || cal == 1023)
			cal = 850;
		n = (u8)(165 - (((int)cal * 10) >> 6));
		e2 = 3 << 12 | 34 << 6 | n;
		e4 = e2;
	}
	if (e2 != e4)
		e2 &= e4;
	if (e2 != 0xffff) {
		u8 c = (u8)(e2 & 0x3f);
		u8 h;

		n = (u8)((e2 >> 12) & 0xf);
		h = (u8)((e2 >> 6) & 0x3f);
		if (c >= CAP_VALUE_MAX || c <= CAP_VALUE_MIN)
			c = 32;
		else
			c += 14;
		if (h >= HR_MAX || h <= HR_MIN)
			h = 34;
		if (n >= POLY_MAX || n <= POLY_MIN)
			n = 3;
		tun_write_reg(b, fe, 0x13, (u16)h << 10);
		e2 = (u16)n << 11 | (u16)(h >> 2) << 6 | c;
		tun_write_reg(b, fe, 0x2, e2);
	}
}

static int tun_reset(struct mb86_bridge *b, struct mb86_torne_fe *fe)
{
	int ret;

	tun_reset_digital(b, fe);
	ret = tun_identify(b, fe);
	if (ret)
		return ret;
	if ((tun_read_reg(b, fe, 0x1a) >> 5) & 0x2)
		tun_write_reg(b, fe, 0x1b, EN_IQADC | EN_BB | EN_BIAS | EN_DIG_CLK | EN_PLL | EN_CRYSTAL);
	else
		tun_write_reg(b, fe, 0x1b, EN_DIG_CLK | EN_PLL | EN_CRYSTAL);
	tun_set_default_config(b, fe, dib0090_defaults);
	if (fe->t_id_p1g != 0)
		tun_set_default_config(b, fe, dib0090_p1g_additional_defaults);
	if ((fe->t_id_version & 0x1f) >= P1DEF)
		tun_set_efuse(b, fe);
	if (CFG_FORCE_CRYSTAL_MODE != 0)
		tun_write_reg(b, fe, 0x14, CFG_FORCE_CRYSTAL_MODE & 3);
	else if (CFG_IO_CLOCK_KHZ >= 24000)
		tun_write_reg(b, fe, 0x14, 1);
	else
		tun_write_reg(b, fe, 0x14, 2);
	fe->t_calibrate = DC_CAL | WBD_CAL | TEMP_CAL;
	return fe->err;
}

static int register_tuner(struct mb86_bridge *b, struct mb86_torne_fe *fe)
{
	/* WBD 表は dib8090_wbd_table 固定 (原典の registerTuner) */
	return tun_reset(b, fe);
}

static mb86_torne_s8 steps_(mb86_torne_s8 u)
{
	if (u > 15)
		return u - 16;
	return u;
}

static const struct dc_calibration *dc_entry(struct mb86_torne_fe *fe, int index)
{
	if (fe->t_dc_p1g)
		return &dc_p1g_table[index];
	return &dc_table[index];
}

static int tun_get_offset(struct mb86_bridge *b, struct mb86_torne_fe *fe)
{
	int ret = INTERN_WAIT * 10;

	switch (fe->t_tune_state) {
	case TUNER_STEP_2:
		tun_write_reg(b, fe, 0x1f, 0x7);
		fe->t_tune_state = TUNER_STEP_3;
		break;
	case TUNER_STEP_3:
		fe->t_adc_diff = (mb86_torne_s16)tun_read_reg(b, fe, 0x1d);
		tun_write_reg(b, fe, 0x1f, 0x4);
		fe->t_tune_state = TUNER_STEP_4;
		break;
	case TUNER_STEP_4:
		fe->t_adc_diff = (mb86_torne_s16)((mb86_torne_s32)fe->t_adc_diff - tun_read_reg(b, fe, 0x1d));
		fe->t_tune_state = TUNER_STEP_5;
		ret = 0;
		break;
	}
	return ret;
}

static void tun_set_trim(struct mb86_bridge *b, struct mb86_torne_fe *fe)
{
	const struct dc_calibration *dc = dc_entry(fe, fe->t_dc_next);
	u16 *val = &fe->t_bb6;

	if (dc->addr == 0x07)
		val = &fe->t_bb7;
	*val &= ~(0x1f << dc->offset);
	*val |= (u16)((u32)(mb86_torne_s32)fe->t_step << dc->offset);
	tun_write_reg(b, fe, dc->addr, *val);
}

static void tun_dc_step0(struct mb86_bridge *b, struct mb86_torne_fe *fe)
{
	const struct dc_calibration *dc = dc_entry(fe, fe->t_dc_next);

	tun_write_reg(b, fe, 0x01, dc->bb1);
	tun_write_reg(b, fe, 0x07, fe->t_bb7 | (u16)dc->i << 7);
	fe->t_step = 0;
	fe->t_min_adc_diff = 1023;
	fe->t_tune_state = TUNER_STEP_1;
}

static int tun_dc_offset_calibration(struct mb86_bridge *b, struct mb86_torne_fe *fe)
{
	int ret = 0;

	switch (fe->t_tune_state) {
	case TUNER_START: {
		u16 reg;

		fe->t_bb6 = 0;
		fe->t_bb7 = 0x040d;
		reg = tun_read_reg(b, fe, 0x24) & 0x0ffb;
		tun_write_reg(b, fe, 0x24, reg);
		fe->t_wbd_mux = tun_read_reg(b, fe, 0x10);
		tun_write_reg(b, fe, 0x10, (fe->t_wbd_mux & ~(0xff << 3)) | 0x7 << 3 | 0x3);
		tun_write_reg(b, fe, 0x23, tun_read_reg(b, fe, 0x23) & ~(1 << 14));
		fe->t_dc_p1g = fe->t_id_p1g != 0;
		fe->t_dc_next = 0;
		tun_dc_step0(b, fe);
		ret = 50;
		break;
	}
	case TUNER_STEP_0:
		tun_dc_step0(b, fe);
		ret = 50;
		break;
	case TUNER_STEP_1:
		tun_set_trim(b, fe);
		fe->t_tune_state = TUNER_STEP_2;
		break;
	case TUNER_STEP_2:
	case TUNER_STEP_3:
	case TUNER_STEP_4:
		ret = tun_get_offset(b, fe);
		break;
	case TUNER_STEP_5: {
		const struct dc_calibration *dc = dc_entry(fe, fe->t_dc_next);

		if (fe->t_step == 0 && fe->t_adc_diff < 0)
			fe->t_min_adc_diff = -1023;
		if (fe->t_step == 0) {
			if (dc->pga != 0 && fe->t_adc_diff < 0)
				fe->t_step = 0x10;
			if (dc->pga == 0 && fe->t_adc_diff > 0)
				fe->t_step = 0x10;
		}
		if (((u16)fe->t_adc_diff & 0x8000) == ((u16)fe->t_min_adc_diff & 0x8000) && steps_(fe->t_step) < 15) {
			fe->t_step++;
			fe->t_min_adc_diff = fe->t_adc_diff;
			fe->t_tune_state = TUNER_STEP_1;
		} else {
			if (iabs16(fe->t_adc_diff) > iabs16(fe->t_min_adc_diff))
				fe->t_step--;
			tun_set_trim(b, fe);
			fe->t_dc_next++;
			if (dc_entry(fe, fe->t_dc_next)->addr == 0)
				fe->t_tune_state = TUNER_STEP_6;
			else
				fe->t_tune_state = TUNER_STEP_0;
		}
		break;
	}
	case TUNER_STEP_6:
		tun_write_reg(b, fe, 0x07, fe->t_bb7 & ~0x0008);
		tun_write_reg(b, fe, 0x1f, 0x7);
		fe->t_tune_state = TUNER_START;
		fe->t_calibrate &= ~DC_CAL;
		break;
	}
	return ret;
}

static int tun_wbd_calibration(struct mb86_bridge *b, struct mb86_torne_fe *fe)
{
	switch (fe->t_tune_state) {
	case TUNER_START: {
		unsigned int index = 0;
		const struct wbd_slope *wbd;
		u8 wbd_gain;

		while (fe->t_current_rf / 1000 > dib8090_wbd_table[index].max_freq)
			index++;
		wbd = &dib8090_wbd_table[index];
		if (wbd->wbd_gain != 0)
			wbd_gain = wbd->wbd_gain;
		else
			wbd_gain = 4;
		if (wbd_gain == fe->t_wbd_calibration_gain) {
			fe->t_tune_state = TUNER_START;
			fe->t_calibrate &= ~WBD_CAL;
			return 0;
		}
		tun_write_reg(b, fe, 0x10, 0x1b81 | 1 << 10 | (u16)wbd_gain << 13 | 1 << 3);
		tun_write_reg(b, fe, 0x24, (EN_UHF & 0x0fff) | 1 << 1);
		fe->t_tune_state = TUNER_STEP_0;
		fe->t_wbd_calibration_gain = wbd_gain;
		return 90;
	}
	case TUNER_STEP_0:
		fe->t_wbd_offset = (u16)tun_get_slow_adc_val(b, fe);
		fe->t_tune_state = TUNER_START;
		fe->t_calibrate &= ~WBD_CAL;
		break;
	}
	return 0;
}

static void tun_set_bandwidth(struct mb86_bridge *b, struct mb86_torne_fe *fe)
{
	u16 tmp;
	u32 bandwidth_khz = fe->c.bandwidth_hz / 1000;

	if (bandwidth_khz <= 5000)
		tmp = 3 << 14;
	else if (bandwidth_khz <= 6000)
		tmp = 2 << 14;
	else if (bandwidth_khz <= 7000)
		tmp = 1 << 14;
	else
		tmp = 0 << 14;
	fe->t_bb1_def &= ~0xc000;
	fe->t_bb1_def |= tmp;
	tun_write_reg(b, fe, 0x01, fe->t_bb1_def);
	tun_write_reg(b, fe, 0x03, 0x6008);
	tun_write_reg(b, fe, 0x04, 0x1);
	tun_write_reg(b, fe, 0x02, 5 << 11 | 8 << 6 | (22 & 0x3f));
	tun_write_reg(b, fe, 0x05, 0xabcd);
}

/*
 * tunCaptrimSearch: P1G はハードウェア探索、それ以前は
 * コンデンサートリムを二分探索する。
 */
static int tun_captrim_search(struct mb86_bridge *b, struct mb86_torne_fe *fe)
{
	int ret = 0;
	const u16 lo4 = 0xe900;

	switch (fe->t_tune_state) {
	case TUNER_START:
		tun_write_reg(b, fe, 0x10, 0x2b1);
		tun_write_reg(b, fe, 0x1e, 0x0032);
		if (fe->t_tuner_is_tuned == 0) {
			if (fe->t_id_p1g == 0) {
				fe->t_step = 64;
				fe->t_captrim = 64;
				fe->t_fcaptrim = 64;
			}
			fe->t_current_rf = fe->t_rf_request;
		} else {
			if (fe->t_id_p1g == 0) {
				fe->t_step = 4;
				fe->t_captrim = (mb86_torne_s8)(tun_read_reg(b, fe, 0x18) & 0x7f);
				fe->t_fcaptrim = fe->t_captrim;
			}
		}
		fe->t_adc_diff = 3000;
		fe->t_tune_state = TUNER_STEP_0;
		break;
	case TUNER_STEP_0:
		if (fe->t_id_p1g != 0) {
			u16 ratio = 31;

			tun_write_reg(b, fe, 0x40, 3 << 7 | ratio << 2 | 1 << 1 | 1);
			(void)tun_read_reg(b, fe, 0x40);
			ret = 50;
		} else {
			fe->t_step /= 2;
			tun_write_reg(b, fe, 0x18, lo4 | (u16)(mb86_torne_s16)fe->t_captrim);
		}
		fe->t_tune_state = TUNER_STEP_1;
		break;
	case TUNER_STEP_1:
		if (fe->t_id_p1g != 0) {
			tun_write_reg(b, fe, 0x40, 0x18c | 0 << 1 | 0);
			(void)tun_read_reg(b, fe, 0x40);
			fe->t_fcaptrim = (mb86_torne_s8)(tun_read_reg(b, fe, 0x18) & 0x7f);
			fe->t_tune_state = TUNER_STEP_3;
		} else {
			u16 adc = (u16)tun_get_slow_adc_val(b, fe);
			mb86_torne_s16 adc_target_val;
			mb86_torne_s8 step_sign;

			if (fe->t_rest == 0)
				adc_target_val = 200;
			else
				adc_target_val = 400;
			if ((int)adc >= adc_target_val) {
				adc -= (u16)adc_target_val;
				step_sign = -1;
			} else {
				adc = (u16)adc_target_val - adc;
				step_sign = 1;
			}
			if ((int)adc < fe->t_adc_diff) {
				fe->t_adc_diff = (mb86_torne_s16)adc;
				fe->t_fcaptrim = fe->t_captrim;
			}
			fe->t_captrim = (mb86_torne_s8)(fe->t_captrim + step_sign * fe->t_step);
			if (fe->t_step >= 1)
				fe->t_tune_state = TUNER_STEP_0;
			else
				fe->t_tune_state = TUNER_STEP_2;
			ret = 25;
		}
		break;
	case TUNER_STEP_2:
		tun_write_reg(b, fe, 0x18, lo4 | (u16)(mb86_torne_s16)fe->t_fcaptrim);
		fe->t_tune_state = TUNER_STEP_3;
		break;
	case TUNER_STEP_3:
		fe->t_calibrate &= ~CAPTRIM_CAL;
		fe->t_tune_state = TUNER_STEP_0;
		break;
	}
	return ret;
}

static int tun_get_temperature(struct mb86_bridge *b, struct mb86_torne_fe *fe)
{
	int ret = 15;

	switch (fe->t_tune_state) {
	case TUNER_START:
		fe->t_wbd_mux = tun_read_reg(b, fe, 0x10);
		tun_write_reg(b, fe, 0x10, (fe->t_wbd_mux & ~(0xff << 3)) | 0x8 << 3);
		fe->t_bias = tun_read_reg(b, fe, 0x13);
		tun_write_reg(b, fe, 0x13, fe->t_bias | 0x3 << 8);
		fe->t_tune_state = TUNER_STEP_0;
		break;
	case TUNER_STEP_0:
		fe->t_adc_diff = (mb86_torne_s16)tun_get_slow_adc_val(b, fe);
		tun_write_reg(b, fe, 0x13, (fe->t_bias & ~(0x3 << 8)) | 0x2 << 8);
		fe->t_tune_state = TUNER_STEP_1;
		break;
	case TUNER_STEP_1: {
		mb86_torne_s16 val = (mb86_torne_s16)tun_get_slow_adc_val(b, fe);

		fe->t_temperature = (mb86_torne_s16)((((mb86_torne_s32)val - fe->t_adc_diff) * 180) >> 8) + 55;
		fe->t_tune_state = TUNER_STEP_2;
		break;
	}
	case TUNER_STEP_2:
		tun_write_reg(b, fe, 0x13, fe->t_bias);
		tun_write_reg(b, fe, 0x10, fe->t_wbd_mux);
		fe->t_tune_state = TUNER_START;
		fe->t_calibrate &= ~TEMP_CAL;
		if (CFG_ANALOG_OUTPUT == 0)
			tun_write_reg(b, fe, 0x23, tun_read_reg(b, fe, 0x23) | 1 << 14);
		break;
	default:
		ret = 0;
		break;
	}
	return ret;
}

static const struct tuning_entry *tuning_table_base(int kind, unsigned int *len)
{
	switch (kind) {
	case TT_P1G:
		*len = sizeof(dib0090_p1g_tuning_table) / sizeof(dib0090_p1g_tuning_table[0]);
		return dib0090_p1g_tuning_table;
	case TT_FM_VHF_ON_CBAND:
		*len = sizeof(dib0090_tuning_table_fm_vhf_on_cband) / sizeof(dib0090_tuning_table_fm_vhf_on_cband[0]);
		return dib0090_tuning_table_fm_vhf_on_cband;
	case TT_P1G_FM_VHF_ON_CBAND:
		*len = sizeof(dib0090_p1g_tuning_table_fm_vhf_on_cband) / sizeof(dib0090_p1g_tuning_table_fm_vhf_on_cband[0]);
		return dib0090_p1g_tuning_table_fm_vhf_on_cband;
	default:
		*len = sizeof(dib0090_tuning_table) / sizeof(dib0090_tuning_table[0]);
		return dib0090_tuning_table;
	}
}

static const struct pll_entry *pll_table_base(int kind, unsigned int *len)
{
	if (kind != 0) {
		*len = sizeof(dib0090_p1g_pll_table) / sizeof(dib0090_p1g_pll_table[0]);
		return dib0090_p1g_pll_table;
	}
	*len = sizeof(dib0090_pll_table) / sizeof(dib0090_pll_table[0]);
	return dib0090_pll_table;
}

static const struct tuning_entry *cur_tune_entry(struct mb86_torne_fe *fe)
{
	unsigned int len;
	const struct tuning_entry *base = tuning_table_base(fe->t_tune_table, &len);

	if (fe->t_tune_index < 0 || (unsigned int)fe->t_tune_index >= len)
		return NULL;
	return &base[fe->t_tune_index];
}

static const struct pll_entry *cur_pll_entry(struct mb86_torne_fe *fe)
{
	unsigned int len;
	const struct pll_entry *base = pll_table_base(fe->t_pll_table, &len);

	if (fe->t_pll_index < 0 || (unsigned int)fe->t_pll_index >= len)
		return NULL;
	return &base[fe->t_pll_index];
}

/*
 * tunTune はチューナーの状態機械を 1 段階進め、待ち
 * (0.1 ms 単位) を返す。
 */
static u32 tun_tune(struct mb86_bridge *b, struct mb86_torne_fe *fe)
{
	const struct tuning_entry *tune = cur_tune_entry(fe);
	const struct pll_entry *pll = cur_pll_entry(fe);
	struct mb86_torne_channel *c = &fe->c;
	u32 ret = 10;

	if (fe->t_tune_state == TUNER_START) {
		if (fe->t_calibrate & (DC_CAL | TEMP_CAL | WBD_CAL))
			tun_write_reg(b, fe, 0x23, tun_read_reg(b, fe, 0x23) & ~(1 << 14));
		else if (CFG_ANALOG_OUTPUT == 0)
			tun_write_reg(b, fe, 0x23, tun_read_reg(b, fe, 0x23) | 1 << 14);
	}

	if (fe->t_calibrate & DC_CAL)
		return (u32)tun_dc_offset_calibration(b, fe);
	if (fe->t_calibrate & WBD_CAL) {
		if (fe->t_current_rf == 0)
			fe->t_current_rf = c->frequency / 1000;
		return (u32)tun_wbd_calibration(b, fe);
	}
	if (fe->t_calibrate & TEMP_CAL)
		return (u32)tun_get_temperature(b, fe);
	if (fe->t_calibrate & CAPTRIM_CAL)
		return (u32)tun_captrim_search(b, fe);

	switch (fe->t_tune_state) {
	case TUNER_START: {
		mb86_torne_s32 offset = CFG_FREQ_OFFSET_KHZ_VHF;
		int tune_kind;
		unsigned int tune_len, pll_len;
		const struct tuning_entry *tune_table;
		const struct pll_entry *pll_table;
		int tune_index = 0, pll_index = 0;
		u8 tmp;
		u32 vco_f_khz, f_ref, fb_div, rest;
		u16 lo5, lo6, den, use_pwm;

		fe->t_current_band = band_of_frequency(c->frequency / 1000);
		if (fe->t_current_band == BAND_UHF)
			offset = CFG_FREQ_OFFSET_KHZ_UHF;
		fe->t_rf_request = c->frequency / 1000 + (u32)offset;

		if (fe->t_current_rf != fe->t_rf_request || (int)fe->t_current_standard != c->delivery_system) {
			fe->t_tuner_is_tuned = 0;
			fe->t_current_rf = 0;
			fe->t_current_standard = 0;

			if (fe->t_id_p1g != 0)
				tune_kind = TT_P1G;
			else
				tune_kind = TT_NORMAL;

			tmp = (fe->t_id_version >> 5) & 0x7;
			if (tmp == MP005 || tmp == MP009) {
				if (fe->t_current_band == BAND_FM || fe->t_current_band == BAND_CBAND || fe->t_current_band == BAND_VHF) {
					fe->t_current_band = BAND_CBAND;
					if (fe->t_id_p1g != 0)
						tune_kind = TT_P1G_FM_VHF_ON_CBAND;
					else
						tune_kind = TT_FM_VHF_ON_CBAND;
				}
			}
			fe->t_tune_table = tune_kind;
			fe->t_pll_table = fe->t_id_p1g != 0 ? 1 : 0;

			tune_table = tuning_table_base(tune_kind, &tune_len);
			pll_table = pll_table_base(fe->t_pll_table, &pll_len);
			while (fe->t_rf_request > tune_table[tune_index].max_freq && tune_index < (int)tune_len - 1)
				tune_index++;
			while (fe->t_rf_request > pll_table[pll_index].max_freq && pll_index < (int)pll_len - 1)
				pll_index++;
			fe->t_tune_index = tune_index;
			fe->t_pll_index = pll_index;
			tune = &tune_table[tune_index];
			pll = &pll_table[pll_index];

			tun_write_reg(b, fe, 0x0b, 0xb800 | (u16)tune->switch_trim);

			vco_f_khz = (u32)pll->hfdiv * fe->t_rf_request * 2;
			f_ref = CFG_IO_CLOCK_KHZ;
			if (CFG_FREF_CLOCK_RATIO != 0)
				f_ref /= CFG_FREF_CLOCK_RATIO;
			fb_div = vco_f_khz / pll->topresc / f_ref;
			rest = vco_f_khz / pll->topresc - fb_div * f_ref;
			if (rest < LPF)
				rest = 0;
			else if (rest < 2 * LPF)
				rest = 2 * LPF;
			else if (rest > f_ref - LPF) {
				rest = 0;
				fb_div++;
			} else if (rest > f_ref - 2 * LPF) {
				rest = f_ref - 2 * LPF;
			}
			rest = (rest * 6528) / (f_ref / 10);
			fe->t_rest = rest;

			if (rest == 0) {
				if (pll->vco_band != 0)
					lo5 = 0x049f;
				else
					lo5 = 0x041f;
			} else {
				if (pll->vco_band != 0)
					lo5 = 0x049e;
				else if (CFG_ANALOG_OUTPUT != 0)
					lo5 = 0x041d;
				else
					lo5 = 0x041c;
			}
			if (fe->t_id_p1g != 0)
				lo5 = 0x42c;
			lo5 |= (u16)pll->hfdiv_code << 11 | (u16)pll->vco_band << 7;

			if (CFG_IO_PLL_INT_LOOP_FILT == 0) {
				if (fe->t_id_p1g != 0 || rest == 0)
					lo6 = 0xfff8;
				else
					lo6 = 0xff28;
			} else {
				lo6 = CFG_IO_PLL_INT_LOOP_FILT << 3;
			}

			den = 1;
			if (rest > 0) {
				lo6 |= 1 << 2 | 2;
				den = 255;
			}
			tun_write_reg(b, fe, 0x15, (u16)fb_div);
			if (CFG_FREF_CLOCK_RATIO != 0)
				tun_write_reg(b, fe, 0x16, den << 8 | CFG_FREF_CLOCK_RATIO);
			else
				tun_write_reg(b, fe, 0x16, den << 8 | 1);
			tun_write_reg(b, fe, 0x17, (u16)rest);
			tun_write_reg(b, fe, 0x19, lo5);
			tun_write_reg(b, fe, 0x1c, lo6);

			lo6 = tune->tuner_enable;
			if (CFG_ANALOG_OUTPUT != 0)
				lo6 = (lo6 & 0xff9f) | 0x2;
			use_pwm = 0;
			if (CFG_USE_PWM_AGC != 0)
				use_pwm = 1;
			tun_write_reg(b, fe, 0x24, lo6 | EN_LO | use_pwm * EN_CRYSTAL);
		}

		fe->t_current_rf = fe->t_rf_request;
		fe->t_current_standard = (u8)c->delivery_system;
		ret = 20;
		fe->t_calibrate = CAPTRIM_CAL;
		break;
	}

	case TUNER_STEP_0: {
		unsigned int index = 0;
		const struct wbd_slope *wbd;
		u16 gain = 4;

		while (fe->t_current_rf / 1000 > dib8090_wbd_table[index].max_freq)
			index++;
		wbd = &dib8090_wbd_table[index];
		tun_write_reg(b, fe, 0x1e, 0x07ff);
		if (wbd->wbd_gain != 0)
			gain = wbd->wbd_gain;
		fe->t_wbd_mux = gain << 13 | 3 << 11 | (WBD_MUX | (u16)CFG_USE_PWM_AGC << 1);
		tun_write_reg(b, fe, 0x10, fe->t_wbd_mux);
		if (tune->tuner_enable == EN_CAB && fe->t_id_p1g != 0) {
			tun_write_reg(b, fe, 0x09, tune->lna_bias);
			tun_write_reg(b, fe, 0x0b, 0xb800 | (u16)tune->lna_tune << 6 | (u16)tune->switch_trim);
		} else {
			tun_write_reg(b, fe, 0x09, (u16)tune->lna_tune << 5 | tune->lna_bias);
		}
		tun_write_reg(b, fe, 0x0c, tune->v2i);
		tun_write_reg(b, fe, 0x0d, tune->mix);
		tun_write_reg(b, fe, 0x0e, tune->load);
		fe->t_tune_state = TUNER_STEP_1;
		break;
	}

	case TUNER_STEP_1:
		fe->t_rf_lt_def = 0x7c00;
		tun_set_bandwidth(b, fe);
		fe->t_tuner_is_tuned = 1;
		fe->t_calibrate |= WBD_CAL;
		fe->t_calibrate |= TEMP_CAL;
		fe->t_tune_state = TUNER_STOP;
		break;

	default:
		ret = CALLBACK_TIME_NEVER;
		break;
	}
	return ret;
}

/* tunSetParams はチューナーの状態機械を最後まで回す */
static int tun_set_params(struct mb86_bridge *b, struct mb86_torne_fe *fe)
{
	fe->t_tune_state = TUNER_START;
	for (;;) {
		u32 ret = tun_tune(b, fe);

		if (ret == CALLBACK_TIME_NEVER || fe->err)
			break;
		ret = 10 * (ret + 99) / 100;
		fe_msleep(b, (unsigned int)ret);
		if (fe->t_tune_state == TUNER_STOP)
			break;
	}
	return fe->err;
}

/*
 * dib8090ComputePllParameters: PLL 比 17–20 のうち、ADC
 * クロックの高調波がチャンネルから最も遠いものを選ぶ。
 */
static u8 dib8090_compute_pll_parameters(u32 frequency_hz)
{
	u8 optimal_pll_ratio = 20;
	u32 max = 0;
	u8 pll_ratio;

	for (pll_ratio = 17; pll_ratio <= 20; pll_ratio++) {
		u32 freq_adc = 12 * (u32)pll_ratio * (1 << 8) / 16;
		u32 ratio = ((frequency_hz / 1000) * (1 << 8) / 1000) / freq_adc;
		u32 rest = ((frequency_hz / 1000) * (1 << 8) / 1000) - ratio * freq_adc;

		if (rest > freq_adc / 2)
			rest = freq_adc - rest;
		if (rest > max && rest > 717) {
			optimal_pll_ratio = pll_ratio;
			max = rest;
		}
	}
	return optimal_pll_ratio;
}

/* setParamOverride はチューナーの set_params (基板接着) */
static int set_param_override(struct mb86_bridge *b, struct mb86_torne_fe *fe)
{
	struct mb86_torne_channel *c = &fe->c;
	u8 band = band_of_frequency(c->frequency / 1000);
	u8 pll_ratio;
	u32 timf;
	int ret;

	if (band == BAND_UHF)
		dib_set_gpio(b, fe, 3, 0, 0);
	else
		dib_set_gpio(b, fe, 3, 0, 1);

	ret = tun_set_params(b, fe);
	if (ret)
		return ret;
	if (c->bandwidth_hz != 6000000)
		return -EINVAL;

	update_pll(b, fe, 0);
	pll_ratio = dib8090_compute_pll_parameters(c->frequency);
	switch (pll_ratio) {
	case 17:
		timf = 21387946;
		break;
	case 18:
		timf = 20199727;
		break;
	case 19:
		timf = 19136583;
		break;
	default:
		timf = 18179756;
		break;
	}
	update_pll(b, fe, pll_ratio);
	(void)ctrl_timf(b, fe, TIMF_SET, timf);

	if (band != BAND_CBAND) {
		u16 target = (u16)(((int)tun_get_wbd_target(b, fe) * 8 * 18 / 33 + 1) / 2);

		set_wbd_ref(b, fe, target);
	}

	if (band == BAND_CBAND) {
		fe->t_tune_state = AGC_START;
		for (;;) {
			int wait = tun_gain_control(b, fe);

			fe_msleep(b, (unsigned int)wait);
			if (fe->err)
				return fe->err;
			switch (fe->t_tune_state) {
			case AGC_STEP_0:
				dib_set_gpio(b, fe, 6, 0, 1);
				break;
			case AGC_STEP_1:
				if ((u16)fe->t_rf_gain_limit < 2000)
					dib_set_gpio(b, fe, 6, 0, 0);
				break;
			}
			if (fe->t_tune_state >= AGC_STOP)
				break;
		}
		tun_pwm_gain_reset(b, fe);
		pwm_agc_reset(b, fe);
		fe->tune_state = DEMOD_START;
	} else {
		tun_pwm_gain_reset(b, fe);
	}
	return fe->err;
}

/*
 * dibSetFrontend は単一フロントエンドの選局: チューナーを
 * 合わせ、AGC を立ち上げ、復調器の状態機械を最後まで回す。
 */
static int dib_set_frontend(struct mb86_bridge *b, struct mb86_torne_fe *fe)
{
	struct mb86_torne_channel *c = &fe->c;
	u64 give_up;
	bool active;
	int ret;

	if (c->frequency == 0)
		return -EINVAL;
	if (c->bandwidth_hz == 0)
		c->bandwidth_hz = 6000000;
	c->delivery_system = SYSTEM_ISDBT;

	set_diversity_in(b, fe, 1);
	ret = dib_set_output_mode(b, fe, OUTMODE_HIGH_Z);
	if (ret)
		return ret;
	ret = set_param_override(b, fe);
	if (ret)
		return ret;

	fe->tune_state = AGC_START;
	set_diversity_in(b, fe, 0);
	for (;;) {
		int wait = agc_startup(b, fe);

		if (wait == 0 || fe->err)
			break;
		wait = 10 * (wait + 99) / 100;
		fe_msleep(b, (unsigned int)wait);
		if (fe->tune_state == AGC_STOP)
			break;
	}
	if (fe->err)
		return fe->err;

	fe->tune_state = DEMOD_START;
	give_up = fe_now_ms(b, fe) + 5000;
	active = true;
	while (active) {
		u64 callback_ms = 0;
		bool have_callback = false;
		int delay = dib_tune(b, fe);

		if (delay != 0) {
			callback_ms = fe_now_ms(b, fe) + ((u64)delay * 100 + 999) / 1000;
			have_callback = true;
		}
		if (fe->channel_parameters_set == 0) {
			if (fe->status == STATUS_DEMOD_SUCCESS || fe->status == STATUS_FFT_SUCCESS) {
				get_frontend(b, fe);
				fe->channel_parameters_set = 1;
			}
		}
		if (fe->status == STATUS_TUNE_FAILED || fe->status == STATUS_LOCKED || fe->status == STATUS_DATA_LOCKED)
			active = fe->tune_state != DEMOD_STOP;
		if (active && !have_callback)
			active = false;
		if (active) {
			u64 now = fe_now_ms(b, fe);
			u64 wait = 0;

			if (callback_ms > now)
				wait = callback_ms - now;
			if (wait < 10)
				wait = 10;
			fe_msleep(b, (unsigned int)wait);
		}
		if (fe->err)
			return fe->err;
		if (active && fe_now_ms(b, fe) > give_up)
			return -ETIMEDOUT;
	}

	return dib_set_output_mode(b, fe, fe->cfg_output_mode);
}

/* ---- 状態読み出し ---- */

static u32 interpolate_value(u32 value, const struct linear_segment *segments, unsigned int count)
{
	unsigned int i;
	mb86_torne_s32 dy;
	u32 dx;
	unsigned long long tmp;

	if (value >= segments[0].x)
		return (u32)segments[0].y;
	if (value < segments[count - 1].x)
		return (u32)segments[count - 1].y;
	i = 1;
	for (; i < count - 1; i++) {
		if (value == segments[i].x)
			return (u32)segments[i].y;
		if (value > segments[i].x)
			break;
	}
	dy = segments[i - 1].y - segments[i].y;
	dx = segments[i - 1].x - segments[i].x;
	tmp = (unsigned long long)(value - segments[i].x);
	tmp *= (unsigned long long)(long long)dy;
	tmp /= dx;
	return (u32)(segments[i].y + (mb86_torne_s32)tmp);
}

static u32 shl32(u32 value, u32 count)
{
	return value << (count & 31);
}

static u32 get_snr(struct mb86_bridge *b, struct mb86_torne_fe *fe)
{
	u16 val;
	u32 n, s, exp;

	val = dib_read_word(b, fe, 542);
	n = (val >> 6) & 0xff;
	exp = val & 0x3f;
	if (exp & 0x20)
		exp -= 0x40;
	n = shl32(n, exp + 16);
	val = dib_read_word(b, fe, 543);
	s = (val >> 6) & 0xff;
	exp = val & 0x3f;
	if (exp & 0x20)
		exp -= 0x40;
	s = shl32(s, exp + 16);
	if (n > 0) {
		u32 t = (s / n) << 16;

		return t + ((s << 16) - n * t) / n;
	}
	return 0xffffffff;
}

/* dbX100 は 10*log10(x) を 0.01 dB 単位で返す (x >= 1) */
static int db_x100(u32 x)
{
	u32 int_part = 0;
	u32 mant;
	unsigned long long v;
	unsigned long long frac = 0;
	unsigned long long log2_fp;
	int k;

	if (x == 0)
		return 0;
	while ((x >> int_part) > 1)
		int_part++;
	if (int_part >= 31)
		mant = x >> (int_part - 31);
	else
		mant = x << (31 - int_part);
	v = mant;
	for (k = 0; k < 16; k++) {
		v = (v * v) >> 31;
		frac <<= 1;
		if (v >= ((unsigned long long)1 << 32)) {
			frac |= 1;
			v >>= 1;
		}
	}
	log2_fp = ((unsigned long long)int_part << 16) | frac;
	return (int)((log2_fp * 30103 / 100) >> 16);
}

/* ---- 公開 API ---- */

int mb86_torne_fe_init(struct mb86_bridge *b, struct mb86_torne_fe *fe)
{
	static const u8 enumerate[4] = { 0x05, 0x07, 0x00, 0x03 };
	int ret;

	memset(fe, 0, sizeof(*fe));
	fe->start_ms = b->ops->now_ms(b->priv);
	fe->cfg_gpio_dir = 0xffff;
	fe->cfg_gpio_val = 0x0;
	fe->cfg_output_mode = CFG_OUTPUT_MODE;
	fe->current_agc = -1;
	fe->t_tune_index = -1;
	fe->t_pll_index = -1;

	/* 列挙: アドレスの確定と高速インタフェースの据え置き */
	ret = mb86_i2c_transfer(b, DIB_I2C_ADDRESS, enumerate, sizeof(enumerate), NULL, 0);
	if (ret)
		return ret;
	ret = dib_initialize(b, fe);
	if (ret)
		return ret;
	ret = register_tuner(b, fe);
	if (ret)
		return ret;
	dib_wakeup(b, fe);
	tun_wakeup(b, fe);
	fe->asleep = false;
	ret = dib_set_output_mode(b, fe, fe->cfg_output_mode);
	if (ret)
		return ret;
	return fe->err;
}

int mb86_torne_fe_tune(struct mb86_bridge *b, struct mb86_torne_fe *fe, unsigned int channel)
{
	if (channel < 13 || channel > 62)
		return -EINVAL;
	return mb86_torne_fe_tune_freq(b, fe, 473143u + (channel - 13) * 6000u);
}

int mb86_torne_fe_tune_freq(struct mb86_bridge *b, struct mb86_torne_fe *fe, u32 freq_khz)
{
	int i;
	int ret;

	if (freq_khz < 470000u || freq_khz > 770000u)
		return -EINVAL;
	fe->err = 0;
	if (fe->asleep) {
		dib_wakeup(b, fe);
		tun_wakeup(b, fe);
		fe->asleep = false;
	}
	memset(&fe->c, 0, sizeof(fe->c));
	fe->c.delivery_system = SYSTEM_ISDBT;
	fe->c.transmission_mode = TRANSMISSION_AUTO;
	fe->c.guard_interval = GUARD_AUTO;
	fe->c.inversion = INVERSION_AUTO;
	fe->c.isdbt_layer_enabled = 7;
	for (i = 0; i < 3; i++) {
		fe->c.layer[i].fec = FEC_AUTO;
		fe->c.layer[i].modulation = MODULATION_QAM_AUTO;
	}
	fe->c.frequency = freq_khz * 1000;
	ret = dib_set_frontend(b, fe);
	if (ret)
		return ret;
	return fe->err;
}

int mb86_torne_fe_status(struct mb86_bridge *b, struct mb86_torne_fe *fe, bool *locked, int *cnr_x100, int *strength_dbm_x1000)
{
	int stat;
	u16 strength;

	fe->err = 0;
	stat = read_status_bits(b, fe);
	strength = (u16)(65535 - dib_read_word(b, fe, 390));
	if (strength_dbm_x1000)
		*strength_dbm_x1000 = (int)interpolate_value(strength, strength_to_db_table,
			sizeof(strength_to_db_table) / sizeof(strength_to_db_table[0])) - 131000;
	if (locked)
		*locked = (stat & FE_HAS_LOCK) != 0;
	if (cnr_x100) {
		*cnr_x100 = 0;
		if (stat & FE_HAS_LOCK) {
			u32 snr = get_snr(b, fe) >> 16;

			if (snr != 0)
				*cnr_x100 = db_x100(snr);
		}
	}
	return fe->err;
}
