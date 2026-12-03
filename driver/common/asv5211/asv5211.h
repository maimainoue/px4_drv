/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * asv5211.h - ASICEN ASV5211 (USB ブリッジ) の共通層
 *
 * GV-MVP/HZ2W と QRS-UT100B が共有する。ブリッジの要求 (firmware の送信、レジスタ、GPIO、周期処理) と、
 * OS に依存しない入出力の境界 (struct asv5211_ops) だけを持つ。基板ごとの起動の手順、カード、
 * 復調器、チューナーは、この層の上の層 (hz2w_core、ut100b_core) が持つ。
 * USB の制御転送と時刻は struct asv5211_ops のコールバックで受けるため、ホストの実装と
 * 自動試験 (模擬機材) が同じコードを使う。
 * 要求の形と手順は docs/devices/hz2w_records.md の実機の確認 (ベンダーのドライバーの通信記録の再現) に従う。
 *
 * 手順の由来の一部は Till0196/coax の asv5211 パッケージ (Apache-2.0 OR GPL-2.0-or-later) と、
 * waya0125/recfriio (MIT) の資料による (ガード表と firmware の鍵は docs/devices/hz2w_records.md を参照)。
 */
#ifndef ASV5211_H
#define ASV5211_H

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
typedef uint64_t u64;
#endif

#define ASV5211_USB_VENDOR_COLD 0x1738
#define ASV5211_USB_PRODUCT_COLD 0x5211

#define ASV5211_REQ_OUT 0x40 /* vendor、ホストから機器へ */
#define ASV5211_REQ_IN 0xc0 /* vendor、機器からホストへ */

#define ASV5211_FIRMWARE_SIZE 0x4000
/* ローダーが firmware の中で持つ起動アドレス。版で決まる。 (主の版 SHA-256 39428b36…) */
#define ASV5211_BOOT_INDEX_MAIN 0x5583

#define ASV5211_LOG_ERR 0
#define ASV5211_LOG_INFO 1
#define ASV5211_LOG_DEBUG 2

struct asv5211_ops {
	/* 戻り値は転送した長さ、または -errno。buf はスタック上のことがある。 */
	int (*control)(void *priv, u8 request_type, u8 request, u16 value, u16 index, void *buf, u16 len);
	void (*msleep)(void *priv, unsigned int ms);
	/* 単調増加の時刻 (ミリ秒) */
	u64 (*now_ms)(void *priv);
	void (*log)(void *priv, int level, const char *fmt, ...);
};

struct asv5211_bridge {
	const struct asv5211_ops *ops;
	void *priv;
};

#ifdef __cplusplus
extern "C" {
#endif

void asv5211_bridge_init(struct asv5211_bridge *bridge, const struct asv5211_ops *ops, void *priv);

/*
 * cold (1738:5211) へ firmware を送る。送信が成功すると機器は再列挙して warm になり、
 * 以降の制御転送は -ENODEV になる。size は ASV5211_FIRMWARE_SIZE でなければならない。
 * 全ての転送が成功したときは 0、最後の転送の直後に機器が切り離されたとき (-ENODEV、-EIO) は
 * ASV5211_FW_REENUMERATING を返す。途中の転送の失敗は、その負のエラーをそのまま返す。
 */
#define ASV5211_FW_REENUMERATING 1
int asv5211_fw_load(struct asv5211_bridge *bridge, const u8 *fw, size_t size, u16 boot_index);

/* 周期処理のうちブリッジの要求 (0x22) の分。6.25 s ごとに呼ぶ。止まると約 20 秒で機器が USB から消える。 */
#define ASV5211_KEEPALIVE_WATCHDOG_PERIOD_US 6250000
int asv5211_keepalive_watchdog(struct asv5211_bridge *bridge);

#ifdef __cplusplus
}
#endif

#endif /* ASV5211_H */
