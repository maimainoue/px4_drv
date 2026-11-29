/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * cx23102.h - Conexant CX23102 (Astrometa T2hybrid、USB 15f4:0135) のブリッジ共通層
 *
 * OS に依存しない。USB の制御転送と時刻は struct cx23102_ops のコールバックで受けるため、
 * Linux のカーネル、WinUSB、macOS (libusb) のホストと自動試験 (模擬機材) が同じコードを使う。
 *
 * 要求の形と手順は、公式 Windows ドライバー (AMDVBT2Hybrid) の USB 通信の採取 (usbmon) の観察による。
 * 値の出どころと、確認できた範囲は docs/20261129_t2hybrid_design.md の「選局手順」を参照。
 * 公式ドライバーの内部コードは解析していない。
 *
 * この層が扱うのは制御転送 (レジスタ、GPIO、I2C) と、デジタル受信のための電源と GPIO の順序だけで、
 * 復調器 (MN88473)、チューナー (R828D)、TS の isochronous 受信は扱わない (TS の転送の定数だけを持つ)。
 */
#ifndef CX23102_H
#define CX23102_H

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

#define CX23102_USB_VENDOR 0x15f4
#define CX23102_USB_PRODUCT_T2HYBRID 0x0135

#define CX23102_REQ_OUT 0x40 /* vendor、ホストから機器へ */
#define CX23102_REQ_IN 0xc0 /* vendor、機器からホストへ */

/* bRequest */
#define CX23102_REQ_I2C_WRITE_BASE 0x00 /* + マスター番号 (0〜2) */
#define CX23102_REQ_I2C_READ_BASE 0x04 /* + マスター番号 (0〜2) */
#define CX23102_REQ_GPIO_WRITE 0x08
#define CX23102_REQ_GPIO_READ 0x09
#define CX23102_REQ_REG_WRITE 0x0c
#define CX23102_REQ_REG_READ 0x0d

/* レジスタ要求の wValue。公式と Linux 標準の双方が 0x000f を使う。 */
#define CX23102_REG_VALUE 0x000f
#define CX23102_REG_PWR_CTL_EN 0x74

/*
 * PWR_CTL_EN の値。採取では、0x15e の間に復調器 (I2C アドレス 0x18、0x1a、0x1c)、0x15f の間に
 * チューナー (0x3a) へのアクセスが行われた。ビットの意味は確認していないため、値の再現だけを扱う。
 */
#define CX23102_PWR_DEMOD_PORT 0x15e
#define CX23102_PWR_TUNER_PORT 0x15f
/* スキャン開始時 (冷えた状態からの最初の通電) だけに現れる値 */
#define CX23102_PWR_COLD_STEP1 0x16d
#define CX23102_PWR_COLD_STEP2 0x15d

/* GPIO。方向と値は同時に書く。 */
#define CX23102_GPIO_DIR_DIGITAL 0x0a
#define CX23102_GPIO_VAL_DIGITAL 0x0a
/* スキャン開始時だけに現れる値 */
#define CX23102_GPIO_VAL_COLD 0x08

/*
 * TS の転送。インターフェース 2 の isochronous エンドポイント 0x81 から、188 バイトの TS が届く
 * (公式と Linux 標準の採取による。docs/20261129_t2hybrid_design.md の「TS の転送」を参照)。
 * 代替設定 4 は 1 マイクロフレームに最大 712 バイト、5 は 712 バイトを 2 回まで。公式は 4、Linux 標準は 5 を使う。
 * 1 回の転送は 32 パケット (4 ミリ秒)。同時に出す転送の数は、採取では 4 本だった。
 */
#define CX23102_TS_INTERFACE 2
#define CX23102_TS_ENDPOINT 0x81
#define CX23102_TS_ALT_OFFICIAL 4
#define CX23102_TS_ALT_LINUX 5
#define CX23102_TS_ISO_PACKET_SIZE 712
#define CX23102_TS_ISO_PACKETS_PER_URB 32
#define CX23102_TS_ISO_URB_SIZE (CX23102_TS_ISO_PACKET_SIZE * CX23102_TS_ISO_PACKETS_PER_URB)
#define CX23102_TS_URBS_IN_FLIGHT 4

#define CX23102_I2C_MASTER_MAX 2
/* 採取で確認した最大は、書き込みが 16 バイト、読み出しが 4 バイト。 */
#define CX23102_I2C_MAX_LEN 16
#define CX23102_I2C_SUBADDR_MAX_LEN 2
/*
 * wValue の bit 8:4。I2C の周期の指定と見られる (調査メモの実験で、2 が 100 kHz、1 が 400 kHz として扱われた)。
 * 公式は 1、Linux 標準の cx231xx は 2 を使う。ロック率への効果は確定していないため、公式の値を既定にする。
 */
#define CX23102_I2C_SPEED_OFFICIAL 1
#define CX23102_I2C_SPEED_MAX 0x1f

/* I2C マスター 0 上の補助機器。役割は未確認。 */
#define CX23102_AUX_ADDR_30 0x30
#define CX23102_AUX_ADDR_4C 0x4c

#define CX23102_DEFAULT_TIMEOUT_MS 2000U

#define CX23102_LOG_ERR 0
#define CX23102_LOG_INFO 1
#define CX23102_LOG_DEBUG 2

struct cx23102_ops {
	/*
	 * 制御転送。戻り値は転送した長さ、または -errno。buf はスタック上のことがあるため、
	 * DMA が必要な OS では、実装側でヒープへ写す。timeout_ms は 0 でない。
	 * 機器の切断は -ENODEV で返す (この層は以後の要求を、転送せずに -ENODEV で断る)。
	 */
	int (*control)(void *priv, u8 request_type, u8 request, u16 value, u16 index,
		       void *buf, u16 len, u32 timeout_ms);
	/* 単調増加の時刻 (ミリ秒)。NULL のときは、操作全体の期限を使わない。 */
	u64 (*now_ms)(void *priv);
	void (*log)(void *priv, int level, const char *fmt, ...);
};

struct cx23102 {
	const struct cx23102_ops *ops;
	void *priv;
	u32 timeout_ms;
	/* 操作全体の絶対期限 (now_ms と同じ時計)。~0 は期限なし。 */
	u64 deadline_ms;

	/* 機器が使えるか。-ENODEV を受けたとき、または呼び出し側の指示で false になる。 */
	bool available;

	/*
	 * 最後に書いた値の記録。再接続後や途中で失敗した後へ、古い値を引き継がないように、
	 * 無効化では全部を捨てる。値を省略して書き込みを飛ばすためには使わない
	 * (公式は同じ値を繰り返し書くため、その順序を再現する)。
	 */
	bool pwr_ctl_valid;
	u32 pwr_ctl;
	bool gpio_valid;
	u32 gpio_dir;
	u32 gpio_val;
	/* デジタル受信のための電源と GPIO の準備が、最後まで成功しているか。 */
	bool digital_ready;
};

#ifdef __cplusplus
extern "C" {
#endif

void cx23102_init(struct cx23102 *dev, const struct cx23102_ops *ops, void *priv,
		  u32 timeout_ms);

/* false にすると、記録した状態をすべて捨てる。以後の要求は転送せずに -ENODEV で断る。 */
void cx23102_set_available(struct cx23102 *dev, bool available);

/* 操作全体の絶対期限を設定する。~0 で解除。ops->now_ms が NULL のときは無視する。 */
void cx23102_set_deadline(struct cx23102 *dev, u64 deadline_ms);

int cx23102_reg_read(struct cx23102 *dev, u16 reg, u32 *value);
int cx23102_reg_write(struct cx23102 *dev, u16 reg, u32 value);
int cx23102_gpio_write(struct cx23102 *dev, u32 dir, u32 value);
int cx23102_gpio_read(struct cx23102 *dev, u16 index, u32 *value);

/*
 * I2C。master は 0〜2。addr は 7 ビット。
 * sub_len が 0 のとき、data の先頭がレジスタ番号 (呼び出し側が組み立てる)。
 * sub_len が 1 か 2 のとき、sub がサブアドレスとして wIndex に入る。
 * speed は wValue の bit 8:4 (公式は CX23102_I2C_SPEED_OFFICIAL)。nostop は wValue の bit 1。
 */
int cx23102_i2c_write(struct cx23102 *dev, u8 master, u8 addr, u8 sub_len, u16 sub,
		      u8 speed, bool nostop, const u8 *data, u16 len);
int cx23102_i2c_read(struct cx23102 *dev, u8 master, u8 addr, u8 sub_len, u16 sub,
		     u8 speed, bool nostop, u8 *data, u16 len);

/*
 * デジタル受信のための電源と GPIO の準備。公式の選局 1 回ごとの手順に従う。
 *   cold = true  : スキャン開始時の手順 (GPIO 値 0x08 と、PWR_CTL_EN 0x16d、0x15d、0x15f、0x15f)。
 *   cold = false : 2 回目以降の選局の手順 (GPIO 値 0x0a と、PWR_CTL_EN 0x15f を 3 回)。
 * 続けて I2C マスター 0 上の補助機器 (0x30 と 0x4c) を設定し、GPIO を確定して、
 * PWR_CTL_EN を復調器のポート (0x15e) にして終わる。
 * 途中で失敗したときは、その時点で中断して負の errno を返し、準備が完了していない状態に戻す。
 */
int cx23102_digital_prepare(struct cx23102 *dev, bool cold);

/*
 * TS のストリーム開始のレジスタ設定 (公式の採取 4 本で同一): 0x04 = 0x00000101、0x08 = 0x00000010、
 * 0x0c = 0x00bc00bc を書き、0x18 を読んでビット 0 を立てて書く。
 * 呼び出し側は、この関数の前に、インターフェース 2 の代替設定を CX23102_TS_ALT_OFFICIAL にする
 * (OS の API で行う。制御転送で直接 SET_INTERFACE を送ると、OS が持つ代替設定の記録と食い違う)。
 * 停止は、代替設定を 0 へ戻す (Linux 標準の cx231xx と同じ。公式の停止の列は採取が無く、未確認)。
 * 実機で、代替設定の切り替えだけでも TS は届いたが (カーネルが機器を準備した後)、
 * 冷えた状態では確認していないため、公式の設定を省かない。
 */
#define CX23102_REG_TS_CTRL0 0x04
#define CX23102_REG_TS_CTRL1 0x08
#define CX23102_REG_TS_CTRL2 0x0c
#define CX23102_REG_TS_ENABLE 0x18
#define CX23102_TS_ENABLE_BIT 0x00000001
int cx23102_ts_start(struct cx23102 *dev);

/* 復調器 (0x18、0x1a、0x1c) のアクセスへ切り替える。PWR_CTL_EN を 0x15e にする。 */
int cx23102_select_demod_port(struct cx23102 *dev);

/* チューナー (0x3a) のアクセスへ切り替える。PWR_CTL_EN を 0x15f にし、GPIO を 0x0a/0x0a にする。 */
int cx23102_select_tuner_port(struct cx23102 *dev);

#ifdef __cplusplus
}
#endif

#endif
