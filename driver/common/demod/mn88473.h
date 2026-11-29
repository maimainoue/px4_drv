/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * mn88473.h - Panasonic MN88473 (Astrometa T2hybrid、DVB-C / ISDB-C 受信) の共通層
 *
 * OS に依存しない。I2C は struct mn88473_ops のコールバックで受けるため、
 * Linux のカーネル、WinUSB、macOS (libusb) のホストと自動試験 (模擬機材) が同じコードを使う。
 *
 * DVB-C の設定は、公式 Windows ドライバー (AMDVBT2Hybrid) の USB 通信の採取 (usbmon) に合わせる。
 * 採取した 26 回の選局の復調器の書き込みは、全周波数で同一だった。
 * ファームウェアの読み込み、ロックの判定、C/N の計算は、Linux カーネルの
 * drivers/media/dvb-frontends/mn88473.c (GPL-2.0-or-later、Copyright (C) 2014 Antti Palosaari) による。
 * 公式ドライバーの内部コードは解析していない。
 * 値の出どころと確認できた範囲は docs/20261129_t2hybrid_design.md の「選局手順」を参照。
 *
 * レジスタは 3 つの bank (I2C アドレス 0x18、0x1a、0x1c) に分かれ、Linux の mn88473.c の regmap の
 * 番号に合わせて、bank 0 = 0x18、bank 1 = 0x1a、bank 2 = 0x1c と呼ぶ。
 * 設定の書き込みは、公式と同じく 1 レジスタずつ行う (複数バイトの一括書き込みは、ブリッジの I2C で
 * EPIPE になった実績があるため)。ファームウェアの転送だけは、チップの仕様で、レジスタ 0xf6 へ連続して書く。
 */
#ifndef MN88473_H
#define MN88473_H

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
typedef uint8_t u8;
typedef uint16_t u16;
typedef uint32_t u32;
typedef int32_t s32;
typedef uint64_t u64;
typedef int64_t s64;
#endif

#define MN88473_BANK_0 0 /* I2C アドレス 0x18 */
#define MN88473_BANK_1 1 /* 0x1a */
#define MN88473_BANK_2 2 /* 0x1c */
#define MN88473_NUM_BANKS 3

#define MN88473_FIRMWARE_NAME "dvb-demod-mn88473-01.fw"

/*
 * 復調器へ渡す IF レジスタ (bank 2 のレジスタ 0x10〜0x12)。
 * IF = 5.07 MHz、クロック 25 MHz から、round(5070000 × 2^24 / 25000000) = 0x33eab3。公式の採取と一致する。
 */
#define MN88473_IF_REG_VALUE 0x33eab3

/* ファームウェアの 1 回の書き込みの既定の長さ。ブリッジの I2C の最大長 (16 バイト) からレジスタ番号の 1 バイトを引いた値。 */
#define MN88473_DEFAULT_FW_CHUNK 15

/*
 * 公式の採取だけに現れる書き込み (Linux の mn88473.c にない)。ロックの安定性への影響が、
 * 実機で確認できるまで、付けるか外すかを切り替えられるようにする。
 *   BANK2_13_19: bank 2 のレジスタ 0x13〜0x19 (af 00 00 11 ec 11 ec)。Linux の DVB-T 8 MHz の値と同じ。
 *                GPIO の修正後、各 15 回の測定で、ロック率が偶然と区別できない差だった。
 *   BANK1_C6   : bank 1 のレジスタ 0xc6 (0x22)。93 MHz のロックを失わせた記録がある。
 */
#define MN88473_CFG_OFFICIAL_BANK2_13_19 0x01
#define MN88473_CFG_OFFICIAL_BANK1_C6 0x02

struct mn88473_ops {
	/* bank のレジスタ reg から len バイトを書く。戻り値は 0 か -errno。 */
	int (*write)(void *priv, u8 bank, u8 reg, const u8 *data, u16 len);
	/* bank のレジスタ reg から len バイトを読む。戻り値は 0 か -errno。 */
	int (*read)(void *priv, u8 bank, u8 reg, u8 *data, u16 len);
	void (*log)(void *priv, int level, const char *fmt, ...);
};

#define MN88473_LOG_ERR 0
#define MN88473_LOG_INFO 1
#define MN88473_LOG_DEBUG 2

struct mn88473 {
	const struct mn88473_ops *ops;
	void *priv;
	/* ファームウェアの 1 回の書き込みの長さ (バイト) */
	u16 fw_chunk;
	bool available;
	/* ファームウェアが動作している状態か (mn88473_init の成功後)。 */
	bool active;
};

#ifdef __cplusplus
extern "C" {
#endif

void mn88473_init_struct(struct mn88473 *dev, const struct mn88473_ops *ops, void *priv);

/* false にすると、状態をすべて捨てる。以後の要求は転送せずに -ENODEV で断る。 */
void mn88473_set_available(struct mn88473 *dev, bool available);

/*
 * ファームウェアを読み込んで、動作させる。すでに動作している (warm) ときは、転送しない。
 *   firmware が NULL のとき、転送が必要なら -ENOENT。
 *   パリティ検査に失敗したときは -EBADMSG (動作させない)。
 */
int mn88473_init(struct mn88473 *dev, const u8 *firmware, size_t size);

/* 選局の前の準備 (bank 2 のレジスタ 0x05 = 0x00)。公式は、チューナーを設定する前に書く。 */
int mn88473_prepare_tune(struct mn88473 *dev);

/*
 * DVB-C (ISDB-C) の設定。チューナーを設定した後に呼ぶ。flags は MN88473_CFG_*。
 * 公式の採取と同じ順序で、1 レジスタずつ書き、最後に FSM をリセットする。
 */
int mn88473_set_dvbc(struct mn88473 *dev, unsigned int flags);

/* ロックしているか。bank 1 のレジスタ 0x85 のビット 6 が 0 で、0x89 のビット 0 が 1 のときロック (Linux と同じ)。 */
int mn88473_read_lock(struct mn88473 *dev, bool *locked);

/* DVB-C の C/N (0.001 dB 単位)。10 × log10(8 × signal / noise)。signal か noise が 0 のときは 0 を返す。 */
int mn88473_read_cnr(struct mn88473 *dev, s32 *cnr_mdb);

/* AGC の値 (bank 2 のレジスタ 0x86 と 0x87)。ロックの収束の診断に使う。 */
int mn88473_read_agc(struct mn88473 *dev, u8 *reg86, u8 *reg87);

/* signal と noise から C/N を求める (試験と診断のため公開する)。 */
s32 mn88473_cnr_mdb(u16 signal, u16 noise);

#ifdef __cplusplus
}
#endif

#endif
