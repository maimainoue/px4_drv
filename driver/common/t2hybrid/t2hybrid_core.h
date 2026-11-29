/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * t2hybrid_core.h - Astrometa T2hybrid (CX23102、MN88473、R828D) の接続層
 *
 * ブリッジ (cx23102)、チューナー (r828d)、復調器 (mn88473) の共通層をつなぎ、公式 Windows ドライバーの
 * 選局の順序で、USB の制御転送へ変換する。OS に依存せず、USB の制御転送と待機と時刻は、
 * struct t2hybrid_ops のコールバックで受ける。
 *
 * 選局 1 回の順序 (公式の採取と一致する。ts は TS の転送を含まない):
 *   1. ブリッジの電源と GPIO の準備 (cx23102_digital_prepare)
 *   2. 復調器の準備 (bank 2 のレジスタ 0x05 = 0x00)
 *   3. チューナーのポートへ切り替え (PWR_CTL_EN = 0x15f、GPIO)
 *   4. チューナーの選局 (初期化から始める場合は、初期化と校正の後に選局)
 *   5. 復調器のポートへ切り替え (PWR_CTL_EN = 0x15e)
 *   6. 復調器の DVB-C 設定
 *
 * I2C 要求のフラグ (wValue の bit 8:4 と bit 1) は、公式の採取に合わせる。R828D は、要求の種類ごとに違う。
 *   書き込み 2 バイトと 6 バイト: 周期 1、nostop なし
 *   初期値の 16 バイト (レジスタ 0x05 から 15 バイト): 周期 1、nostop あり
 *   続きの 12 バイト (レジスタ番号なし): 周期 5、nostop なし
 *   読み出し 4 バイト: 周期 1、nostop あり / 1 バイト: 周期 5 / 2 バイトと 3 バイト: 周期 1
 * 復調器は、すべて周期 1、nostop なし。復調器のレジスタの読み出しは、レジスタ番号を書いてから読む 2 回の転送。
 * 周期の意味は、調査メモの実験で、1 が 400 kHz、2 が 100 kHz と扱われている。
 */
#ifndef T2HYBRID_CORE_H
#define T2HYBRID_CORE_H

#include "cx23102.h"
#include "r828d.h"
#include "mn88473.h"

/* I2C マスター 1 (チューナーと復調器) と、wValue のアドレス欄の値 */
#define T2HYBRID_I2C_MASTER 1
#define T2HYBRID_ADDR_R828D 0x3a
#define T2HYBRID_ADDR_MN88473_BASE 0x18 /* bank 0 = 0x18、bank 1 = 0x1a、bank 2 = 0x1c */

/* 選局で復調器へ付ける、公式だけの書き込み (MN88473_CFG_*)。既定は、公式の列と同じ両方。 */
#define T2HYBRID_DEFAULT_DEMOD_FLAGS (MN88473_CFG_OFFICIAL_BANK2_13_19 | MN88473_CFG_OFFICIAL_BANK1_C6)

struct t2hybrid_ops {
	/* USB の制御転送。cx23102_ops の control と同じ。戻り値は転送した長さ、または -errno。 */
	int (*control)(void *priv, u8 request_type, u8 request, u16 value, u16 index, void *buf, u16 len,
		       u32 timeout_ms);
	void (*msleep)(void *priv, unsigned int ms);
	/* 単調増加の時刻 (ミリ秒)。NULL のときは、操作全体の期限を使わない。 */
	u64 (*now_ms)(void *priv);
	void (*log)(void *priv, int level, const char *fmt, ...);
};

struct t2hybrid {
	const struct t2hybrid_ops *ops;
	void *priv;
	struct cx23102 bridge;
	struct r828d tuner;
	struct mn88473 demod;
	unsigned int demod_flags;
	/* チューナーの初期値の書き込みが 2 回に分かれる (nostop 付きの 16 バイトと、その続きの 12 バイト) ための状態 */
	bool tuner_block_pending;
	u8 tuner_block_next;
};

#ifdef __cplusplus
extern "C" {
#endif

void t2hybrid_init(struct t2hybrid *dev, const struct t2hybrid_ops *ops, void *priv, u32 timeout_ms);

/* false にすると、3 つの層の状態をすべて捨てる。以後の要求は転送せずに -ENODEV で断る。 */
void t2hybrid_set_available(struct t2hybrid *dev, bool available);

/* 操作全体の絶対期限を、ブリッジとチューナーへ設定する。~0 で解除。 */
void t2hybrid_set_deadline(struct t2hybrid *dev, u64 deadline_ms);

/*
 * 復調器のファームウェアを読み込んで、動作させる。冷えた状態の準備 (cold) の後に、復調器のポートで転送する。
 * この手順は、採取がファームウェアの動作中 (warm) のものだけで、確認できていない。
 */
int t2hybrid_load_demod_firmware(struct t2hybrid *dev, const u8 *firmware, size_t size);

/*
 * スキャン開始と同じ冷えた状態から、チューナーを初期化し、最初の選局までを行う。
 * 復調器が動作中であること (mn88473_init の成功後) が前提。
 * init_imr_* は初期化の途中で書く IMR、tune_imr_* は最初の選局で書く IMR (下位 6 ビット)。
 */
int t2hybrid_start(struct t2hybrid *dev, u32 freq_khz, u8 init_imr_gain, u8 init_imr_phase, u8 tune_imr_gain,
		   u8 tune_imr_phase);

/* 初期化済みの状態での選局。選局の前に、IMR を r828d_set_imr で与えておく。 */
int t2hybrid_tune(struct t2hybrid *dev, u32 freq_khz);

int t2hybrid_read_lock(struct t2hybrid *dev, bool *locked);
int t2hybrid_read_cnr(struct t2hybrid *dev, s32 *cnr_mdb);

/*
 * 復調器の定期処理を 1 周期分行う (周期は MN88473_POLL_PERIOD_MS。周期の管理はホスト側)。
 * 復調器のポートが選ばれている状態 (選局の後) でだけ行い、選局の途中や、ポートが違うときは -EAGAIN で断る。
 */
int t2hybrid_poll(struct t2hybrid *dev, struct mn88473_poll *out);

#ifdef __cplusplus
}
#endif

#endif
