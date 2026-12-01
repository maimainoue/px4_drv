/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * r828d.h - Rafael Micro R828D (Astrometa T2hybrid、DVB-C / ISDB-C 受信) の共通層
 *
 * OS に依存しない。I2C、待機、時刻は struct r828d_ops のコールバックで受けるため、
 * Linux のカーネル、WinUSB、macOS (libusb) のホストと自動試験 (模擬機材) が同じコードを使う。
 *
 * 選局の手順は、公式 Windows ドライバー (AMDVBT2Hybrid) の USB 通信の採取 (usbmon) に合わせる。
 * 採取した 26 回の選局のうち、シャドウレジスタの初期状態が分かる 25 回で、48 回の書き込みの順序と値が
 * このモデルと一致した (周波数 93、129、369、441、479、587、635、731、749 MHz)。
 * 手順の構造 (シャドウレジスタとマスク書き込み、周波数帯の表、PLL の計算) は、Linux カーネルの
 * drivers/media/tuners/r820t.c (GPL-2.0、Copyright (C) 2013 Mauro Carvalho Chehab) と同じで、表の値と
 * PLL の計算はそこから取った。公式ドライバーの内部コードは解析していない。
 * 値の出どころと確認できた範囲は docs/20261129_t2hybrid_design.md の「選局手順」を参照。
 *
 * この層が扱うのは、初期化と校正 (r828d_init) と、選局 (周波数帯の設定、PLL、入力の選択) で、
 * 受信強度の読み出しは扱わない。
 *
 * 初期化と校正は、公式のスキャン開始時の列 (53 回の書き込みと 89 回の読み出し) を、そのまま再生する。
 * 5 本の採取で、書き込みと読み出しの並びが同じで、違いは IMR の 2 レジスタだけだった。読み出した値は、
 * 書き込みの列を変えなかったため、使わない (PLL のロック確認だけは、ロックしていなければ失敗にする)。
 * 読み出した値で分岐する処理があっても、5 本の採取の範囲では現れなかったため、その動作は未確認。
 * 初期化済みのチップの状態を、すでに持っている場合は、r828d_import_state で与えられる。
 */
#ifndef R828D_H
#define R828D_H

/*
 * 選局で書くレジスタ 0x0a の値。公式は 0xc9 を固定で書くが、低位 4 ビットが 9 は、ロックの閾値 (9 未満は
 * ロックせず、0xa 以上は常にロック) の真上にあり、周波数と他の設定で外れることがある。
 * 実機 (共通層の選局、93、369、441、749 MHz を各 30 回) で、0xc9 は 115/120、0xca は 120/120 だった。
 * 公式の採取との差は、この 1 バイトだけ。
 */
#define R828D_TUNE_REG0A 0xca

#ifdef __KERNEL__
#include <linux/types.h>
#include <linux/string.h>
#include <linux/errno.h>
#else
#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>
#include <string.h>
#include <errno.h>
#ifndef T2HYBRID_USERLAND_TYPES
#define T2HYBRID_USERLAND_TYPES
typedef uint8_t u8;
typedef uint16_t u16;
typedef uint32_t u32;
typedef int32_t s32;
typedef uint64_t u64;
typedef int64_t s64;
#endif
#endif

/* シャドウレジスタは、レジスタ 0x05〜0x1f を保持する (0x00〜0x04 は読み出し専用の領域)。 */
#define R828D_SHADOW_START 0x05
#define R828D_NUM_REGS 27

/* 水晶の周波数と、復調器へ渡す IF。公式の採取の PLL の値と一致する (16 MHz、5.07 MHz)。 */
#define R828D_XTAL_KHZ 16000
#define R828D_IF_KHZ 5070

/*
 * 周波数による場合分け。採取で確認できた周波数は 93、129、369 MHz 以上だけで、境界は未確認のため、
 * 確認できた 2 点の間に置いた暫定値である (外挿)。採取が増えたら、実測の境界へ置き換える。
 *   - 低い帯 (r10 のビット 3 と、reg 0 への 5 バイト書き込みの先頭のビット 7): 93 MHz で立ち、129 MHz 以上で立たない。
 *   - Cable1 入力 (r05 のビット 6:5): 93 MHz と 129 MHz で Cable1、369 MHz 以上で Air。
 * 値は RF の中心周波数 (kHz)。
 */
#define R828D_LOW_BAND_BELOW_KHZ 100000
#define R828D_CABLE1_BELOW_KHZ 320000

/* I2C の読み出しの種類。公式は、種類ごとに I2C 要求のフラグが異なる。フラグの決定はホスト側が行う。 */
enum r828d_read_kind {
	R828D_READ_VCO_PROBE_4, /* PLL 設定の前、レジスタ 0 から 4 バイト。値は使わない。 */
	R828D_READ_VCO_PROBE_1, /* 続けて 1 バイト。値は使わない。 */
	R828D_READ_LOCK, /* PLL のロック確認、レジスタ 0 から 3 バイト。 */
	R828D_READ_CAL, /* 校正の各段階の読み出し、レジスタ 0 から 2 バイト。値は使わない。 */
};

struct r828d_ops {
	/* レジスタ reg から len バイトを書く。戻り値は 0 か -errno。 */
	int (*write)(void *priv, u8 reg, const u8 *data, u16 len);
	/*
	 * レジスタ 0 から len バイトを読む。戻り値は 0 か -errno。
	 * 値はチップが返したまま (ビットの並びが逆) で受け取り、この層が反転する。
	 */
	int (*read)(void *priv, enum r828d_read_kind kind, u8 *data, u16 len);
	/* ミリ秒の待機。待機中に、TS 配信やデバイス一覧のロックを保持してはならない。 */
	void (*msleep)(void *priv, unsigned int ms);
	/* 単調増加の時刻 (ミリ秒)。NULL のときは、操作全体の期限を使わない。 */
	u64 (*now_ms)(void *priv);
	void (*log)(void *priv, int level, const char *fmt, ...);
};

#define R828D_LOG_ERR 0
#define R828D_LOG_INFO 1
#define R828D_LOG_DEBUG 2

struct r828d {
	const struct r828d_ops *ops;
	void *priv;
	/* 操作全体の絶対期限 (now_ms と同じ時計)。~0 は期限なし。 */
	u64 deadline_ms;
	bool available;
	/* r828d_init が成功したか、r828d_import_state で状態を与えたとき true。それまでの選局は -ENXIO で断る。 */
	bool state_valid;
	u8 shadow[R828D_SHADOW_START + R828D_NUM_REGS];
	/*
	 * 次の選局で書く IMR の保存値 (レジスタ 0x08 と 0x09 の下位 6 ビット)。公式の採取では、周波数帯ごとに
	 * 値が違い、実行ごとにも変わった (最初の選局は 5 本とも 0x23 と 0x21 だったが、同じ 369 MHz でも、別の選局では 0x22 と 0x21 のことがあった)。
	 * 周波数帯と値の対応は確認できていないため、呼び出し側が、選局の前に r828d_set_imr で与える。
	 */
	u8 imr_gain;
	u8 imr_phase;
	/* 最後の選局が、PLL のロックを含めて、最後まで成功したか。失敗した選局の後は false。 */
	bool has_lock;
};

/* 周波数に依存する選局の値 (試験と診断のため公開する)。 */
struct r828d_plan {
	u32 lo_khz;
	/* freq_ranges 表の添字と、その値 */
	unsigned int range_index;
	u8 open_d;
	u8 rf_mux_ploy;
	u8 tf_c;
	u8 xtal_cap;
	/* PLL */
	u8 div_num;
	u8 reg14;
	u16 sdm;
	bool sdm_off; /* 小数分がなく、SDM を止める */
	/* 周波数による場合分け */
	bool low_band;
	bool cable1;
};

#ifdef __cplusplus
extern "C" {
#endif

void r828d_init_struct(struct r828d *dev, const struct r828d_ops *ops, void *priv);

/* false にすると、記録した状態をすべて捨てる。以後の要求は転送せずに -ENODEV で断る。 */
void r828d_set_available(struct r828d *dev, bool available);

void r828d_set_deadline(struct r828d *dev, u64 deadline_ms);

/*
 * 初期化済みのシャドウレジスタ (レジスタ 0x05〜0x1f の 27 バイト) と IMR の保存値を与える。
 * r828d_init の代わりに、すでに初期化と校正が済んだチップを引き継ぐ経路。この層は初期化と校正を行わず、
 * 与えられた状態を選局の前提にする。
 */
int r828d_import_state(struct r828d *dev, const u8 shadow[R828D_NUM_REGS], u8 imr_gain,
		       u8 imr_phase);

/* 選局で書く IMR の保存値 (下位 6 ビット) を与える。 */
int r828d_set_imr(struct r828d *dev, u8 imr_gain, u8 imr_phase);

/*
 * 初期化と校正。公式のスキャン開始時の列を再生し、終わると、選局できる状態になる (約 0.25 秒かかる)。
 * init_imr_gain と init_imr_phase は、初期化の途中で書く IMR の値 (下位 6 ビット)。公式の採取では、実行ごとに
 * 違う値だった (0x22/0x00、0x23/0x21、0x22/0x20、0x22/0x00、0x21/0x00)。
 * 初期化の途中の PLL がロックしないときは -ENOLCK。状態は、成功するまで与えられない (失敗後の選局は -ENXIO)。
 */
int r828d_init(struct r828d *dev, u8 init_imr_gain, u8 init_imr_phase);

/* freq_khz (RF の中心周波数) に対する、周波数に依存する値を求める。範囲外は -ERANGE。 */
int r828d_plan(u32 freq_khz, struct r828d_plan *plan);

/*
 * 選局する。公式の手順どおり、選局の約 0.25 秒後にレジスタを書き直すまでを含み、約 0.3 秒かかる。
 * PLL がロックしないときは -ENOLCK を返す (has_lock は false)。操作全体の期限を過ぎたときの
 * -ETIMEDOUT とは別の値にして、呼び出し側が区別できるようにする。
 * 状態を与える前は -ENXIO、機器が使えないときは -ENODEV。
 */
int r828d_tune(struct r828d *dev, u32 freq_khz);

#ifdef __cplusplus
}
#endif

#endif
