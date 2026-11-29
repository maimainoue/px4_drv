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

/*
 * 定期処理 (ポーリング) の周期。公式は、選局の後、約 0.93 秒ごとに、復調器へ 1 周期分の操作を行う
 * (採取 6 本、283 周期の中央値)。周期の管理 (タイマー) は、ホスト側の役目で、この層は 1 周期分の操作だけを行う。
 */
#define MN88473_POLL_PERIOD_MS 930

/* 定期処理の結果 */
struct mn88473_poll {
	/* ロックしているか。周期の最後の 0x85 と 0x89 による (Linux の mn88473_read_lock と同じ判定)。 */
	bool locked;
	/* 周期の最後に読んだ bank 1 のレジスタ 0x83 (ロック中は 0x80 か 0x81) */
	u8 status83;
	/* C/N (0.001 dB 単位)。signal か noise が 0 のときは 0。 */
	s32 cnr_mdb;
	/* AGC (bank 2 のレジスタ 0x86 と 0x87) */
	u8 agc86, agc87;
	/* bank 0 のレジスタ 0x92〜0x96 (BER の計数。単位は未確認) */
	u8 ber[5];
};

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

/*
 * 定期処理の 1 周期分。公式の採取と同じ順序で、次を行う (読み出し 18 回、書き込み 3 回)。
 *   bank 1 の 0x85、0x89 を読む / bank 2 の 0x7b へ 0x01 を書く / bank 2 の 0x86、0x87 を読む /
 *   bank 1 の 0xa1〜0xa4 を読む / bank 0 の 0x5b と 0x60 を、それぞれ読んで、読んだ値をそのまま書き戻す /
 *   bank 0 の 0x92〜0x96 を読む / bank 1 の 0x83、0x85、0x89 を読む。
 * 公式の再現の実験 (調査メモ) で、ポーリングを外してもロックの成立は変わらなかったため、この処理は、
 * ロックの成立には必須でなく、状態 (ロック、C/N、AGC) の取得用。ロックの維持に効くかは未確認。
 * 復調器のポートが選ばれている状態 (選局の後) で呼ぶ。選局の途中では呼ばない。
 */
int mn88473_poll(struct mn88473 *dev, struct mn88473_poll *out);

/* signal と noise から C/N を求める (試験と診断のため公開する)。 */
s32 mn88473_cnr_mdb(u16 signal, u16 noise);

#ifdef __cplusplus
}
#endif

#endif
